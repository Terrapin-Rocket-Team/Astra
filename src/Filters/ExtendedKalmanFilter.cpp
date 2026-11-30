//Created by Divyansh Srivastava on 11/11/2026
#include "ExtendedKalmanFilter.h"

#include <cmath>

namespace astra {

struct NavigationLinearization {
    Eigen::Matrix3d rotation;
    Eigen::Vector3d dragAcceleration = Eigen::Vector3d::Zero();
    Eigen::Matrix3d dragVelocity = Eigen::Matrix3d::Zero();
    Eigen::Vector3d dragAltitude = Eigen::Vector3d::Zero();
    Eigen::Vector3d dragCorrection = Eigen::Vector3d::Zero();
    double thrustAcceleration = 0;
};

// Returns the matrix representing the cross product with the supplied vector.
static Eigen::Matrix3d skew(const Eigen::Vector3d &value)
{
    Eigen::Matrix3d result;
    result << 0, -value.z(), value.y(),
              value.z(), 0, -value.x(),
              -value.y(), value.x(), 0;
    return result;
}

// Evaluates the shared prederived drag and rotation terms at a valid navigation state.
//evaluates drag and stuff using lookup table values and current state. NEED TO CHECK 
//needed for our A matrix and state propogation 
static bool linearizeNavigation(const Eigen::VectorXd &state,
                                const ExtendedKalmanFilter::NavigationModelInputs &inputs,
                                NavigationLinearization &result)
{
    if (state.size() != 11 || !state.allFinite() || !inputs.windENU.allFinite() ||
        !inputs.bodyRates.allFinite()) {
        return false;
    }
    const double values[] = {
        inputs.mass, inputs.thrust, inputs.density, inputs.densityGradient,
        inputs.soundSpeed, inputs.soundSpeedGradient, inputs.bodyDragCoefficient,
        inputs.bodyDragCoefficientMachSlope, inputs.referenceArea,
        inputs.airbrakeDragArea, inputs.airbrakeDragAreaMachSlope
    };
    for (double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    if (inputs.mass <= 0 || inputs.soundSpeed <= 0 || inputs.density < 0 ||
        inputs.referenceArea < 0 || inputs.bodyDragCoefficient < 0 ||
        inputs.airbrakeDragArea < 0) {
        return false;
    }
    const Eigen::Vector4d q = state.segment<4>(6);
    const double normSquared = q.squaredNorm();
    if (!std::isfinite(normSquared) || std::abs(normSquared - 1.0) > 1e-6) {
        return false;
    }
    const Eigen::Vector3d qv = q.tail<3>();
    result.rotation = Eigen::Matrix3d::Identity()
        + 2 * q(0) * skew(qv) + 2 * skew(qv) * skew(qv);
    result.thrustAcceleration = inputs.thrust / inputs.mass;
    const double halfInverseMass = 0.5 / inputs.mass;
    if (!result.rotation.allFinite() || !std::isfinite(result.thrustAcceleration) ||
        !std::isfinite(halfInverseMass)) {
        return false;
    }
    const Eigen::Vector3d relativeVelocity = state.segment<3>(3) - inputs.windENU;
    if (!relativeVelocity.allFinite()) {
        return false;
    }
    const double speed = relativeVelocity.stableNorm();
    if (!std::isfinite(speed)) {
        return false;
    }
    if (speed == 0) {
        return true;
    }

    const double bodyDragArea = inputs.bodyDragCoefficient * inputs.referenceArea;
    const double bodyDragAreaSlope = inputs.bodyDragCoefficientMachSlope * inputs.referenceArea;
    const double dragArea = state(10) * bodyDragArea + inputs.airbrakeDragArea;
    const double dragAreaMachSlope = state(10) * bodyDragAreaSlope
        + inputs.airbrakeDragAreaMachSlope;
    const double mach = speed / inputs.soundSpeed;
    const double soundGradientRatio = inputs.soundSpeedGradient / inputs.soundSpeed;
    const double machAltitudeGradient = -mach * soundGradientRatio;
    const double dragAreaAltitudeGradient = dragAreaMachSlope * machAltitudeGradient;
    const double dragAreaSpeedGradient = dragAreaMachSlope / inputs.soundSpeed;
    const double densityScale = inputs.density * halfInverseMass;
    const double densityGradientScale = inputs.densityGradient * halfInverseMass;
    const double altitudeScale = densityGradientScale * dragArea
        + densityScale * dragAreaAltitudeGradient;
    const double dragScale = densityScale * dragArea * speed;
    const double correctionScale = densityScale * bodyDragArea * speed;
    const double coefficients[] = {
        bodyDragArea, bodyDragAreaSlope, dragArea, dragAreaMachSlope, mach,
        soundGradientRatio, machAltitudeGradient, dragAreaAltitudeGradient,
        dragAreaSpeedGradient, densityScale, densityGradientScale, altitudeScale,
        dragScale, correctionScale
    };
    for (double value : coefficients) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    const Eigen::Matrix3d velocityOuter = relativeVelocity * relativeVelocity.transpose();
    const Eigen::Matrix3d speedDerivative = speed * Eigen::Matrix3d::Identity()
        + velocityOuter / speed;
    const Eigen::Matrix3d frozenDragDerivative = dragArea * speedDerivative;
    const Eigen::Matrix3d machDragDerivative = dragAreaSpeedGradient * velocityOuter;
    if (!velocityOuter.allFinite() || !speedDerivative.allFinite() ||
        !frozenDragDerivative.allFinite() || !machDragDerivative.allFinite()) {
        return false;
    }
    result.dragAcceleration = -dragScale * relativeVelocity;
    result.dragVelocity = -densityScale * (frozenDragDerivative + machDragDerivative);
    result.dragAltitude = -(speed * altitudeScale) * relativeVelocity;
    result.dragCorrection = -correctionScale * relativeVelocity;
    return result.dragAcceleration.allFinite() && result.dragVelocity.allFinite()
        && result.dragAltitude.allFinite() && result.dragCorrection.allFinite();
}

// Stores the dimensions used by the state and its A/H Jacobians.
ExtendedKalmanFilter::ExtendedKalmanFilter(int measurementSize, int controlSize, int stateSize)
    : measurementSize(measurementSize), controlSize(controlSize), stateSize(stateSize)
{
}

// Stores the supplied numerical continuous error-dynamics Jacobian A.
//stored jacobian 
numx_status_t ExtendedKalmanFilter::SetDynamicsJacobian(const Eigen::MatrixXd &value)
{
    if (stateSize <= 0 || value.rows() <= 0 || value.rows() != value.cols() ||
        !value.allFinite() || (H.size() > 0 && H.cols() != value.cols())) {
        return NUMX_ERR_INVALID_ARG;
    }

    A = value;
    return NUMX_OK;
}

// Stores the supplied numerical measurement Jacobian H in error coordinates.
//stored jacobian
numx_status_t ExtendedKalmanFilter::SetMeasurementJacobian(const Eigen::MatrixXd &value)
{
    if (stateSize <= 0 || measurementSize <= 0 || value.rows() != measurementSize ||
        value.cols() <= 0 || !value.allFinite() ||
        (A.size() > 0 && A.cols() != value.cols())) {
        return NUMX_ERR_INVALID_ARG;
    }

    H = value;
    return NUMX_OK;
}

// Evaluates the prederived right-local navigation dynamics Jacobian and saves A.
//evaluating jacobian
numx_status_t ExtendedKalmanFilter::EvaluateDynamicsJacobian(
    const Eigen::VectorXd &nominalState, const NavigationModelInputs &inputs)
{
    if (stateSize != 11 || (H.size() > 0 && H.cols() != 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    NavigationLinearization model;
    if (!linearizeNavigation(nominalState, inputs, model)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::Matrix<double, 10, 10> candidate = Eigen::Matrix<double, 10, 10>::Zero();
    candidate.block<3, 3>(0, 3).setIdentity();
    candidate.block<3, 1>(3, 2) = model.dragAltitude;
    candidate.block<3, 3>(3, 3) = model.dragVelocity;
    candidate.block<3, 3>(3, 6) = -model.thrustAcceleration * model.rotation
        * skew(Eigen::Vector3d::UnitZ());
    candidate.block<3, 1>(3, 9) = model.dragCorrection;
    candidate.block<3, 3>(6, 6) = -skew(inputs.bodyRates);
    if (!candidate.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    A = candidate;
    return NUMX_OK;
}

// Evaluates the prederived specific-force measurement Jacobian and saves H.
//evaluating jacobian
numx_status_t ExtendedKalmanFilter::EvaluateAccelerometerJacobian(
    const Eigen::VectorXd &nominalState, const NavigationModelInputs &inputs)
{
    if (stateSize != 11 || measurementSize != 3 ||
        (A.size() > 0 && A.cols() != 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    NavigationLinearization model;
    if (!linearizeNavigation(nominalState, inputs, model)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::Matrix<double, 3, 10> candidate = Eigen::Matrix<double, 3, 10>::Zero();
    candidate.col(2) = model.rotation.transpose() * model.dragAltitude;
    candidate.block<3, 3>(0, 3) = model.rotation.transpose() * model.dragVelocity;
    candidate.block<3, 3>(0, 6) = skew(model.rotation.transpose() * model.dragAcceleration);
    candidate.col(9) = model.rotation.transpose() * model.dragCorrection;
    if (!candidate.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    H = candidate;
    return NUMX_OK;
}

// Evaluates the fixed relative-altitude Jacobian and saves H.
//evaluating jacobian
numx_status_t ExtendedKalmanFilter::EvaluateBarometerJacobian()
{
    if (stateSize != 11 || measurementSize != 1 ||
        (A.size() > 0 && A.cols() != 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    H = BarometerJacobian();
    return NUMX_OK;
}

// Evaluates the fixed East/North position Jacobian and saves H.
//evaluating jacobian
numx_status_t ExtendedKalmanFilter::EvaluateGPSHorizontalJacobian()
{
    if (stateSize != 11 || measurementSize != 2 ||
        (A.size() > 0 && A.cols() != 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    H = GPSHorizontalJacobian();
    return NUMX_OK;
}

// Returns the barometer measurement Jacobian H_baro that selects the Up position error.
//maping jacobian
Eigen::Matrix<double, 1, 10> ExtendedKalmanFilter::BarometerJacobian()
{
    // Columns: [dp_E dp_N dp_U dv_E dv_N dv_U dth_x dth_y dth_z dc].
    // H_baro = [ 0    0    1    0    0    0    0     0     0    0 ].
    // One row: relative barometric altitude (Up).
    Eigen::Matrix<double, 1, 10> jacobian = Eigen::Matrix<double, 1, 10>::Zero();
    jacobian(0, 2) = 1;
    return jacobian;
}

// Returns the GPS measurement Jacobian H_gps that selects East and North position errors.
//mapping jacobian
Eigen::Matrix<double, 2, 10> ExtendedKalmanFilter::GPSHorizontalJacobian()
{
    // Columns: [dp_E dp_N dp_U dv_E dv_N dv_U dth_x dth_y dth_z dc].
    // H_gps = [ 1    0    0    0    0    0    0     0     0    0 ]  East
    //         [ 0    1    0    0    0    0    0     0     0    0 ]  North.
    Eigen::Matrix<double, 2, 10> jacobian = Eigen::Matrix<double, 2, 10>::Zero();
    jacobian(0, 0) = 1;
    jacobian(1, 1) = 1;
    return jacobian;
}

// Converts a supplied nominal sensor Jacobian J into the right-local measurement Jacobian H.
//Mapping jacobian 
numx_status_t ExtendedKalmanFilter::ConvertNavigationMeasurementJacobian(
    const Eigen::MatrixXd &nominalJacobian, const Eigen::VectorXd &nominalState,
    Eigen::MatrixXd &measurementJacobian)
{
    // Rows are sensor outputs; columns are [dp_ENU(3), dv_ENU(3), dtheta_body(3), dc].
    // H (m x 10) = [ H_p(m x 3)  H_v(m x 3)  H_theta(m x 3)  H_c(m x 1) ].
    // Each block contains dh/d(error component); values depend on the sensor model.
    // H = J_nominal(m x 11) * stateLift(11 x 10).
    if (nominalState.size() != 11 || nominalJacobian.rows() <= 0 ||
        nominalJacobian.cols() != 11 || !nominalState.allFinite() ||
        !nominalJacobian.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::Vector4d q = nominalState.segment<4>(6);
    const double normSquared = q.squaredNorm();
    if (!std::isfinite(normSquared) || std::abs(normSquared - 1.0) > 1e-6) {
        return NUMX_ERR_INVALID_ARG;
    }
    // Derivative of [p, v, q_est * Exp(dtheta_body), c] at zero error.
    // stateLift columns:       dp(3)  dv(3)  dtheta_body(3)             dc(1)
    // stateLift (11 x 10) = [   I3     0       0                         0  ] p(3)
    //                      [    0    I3       0                         0  ] v(3)
    //                      [    0     0      -0.5*qv^T                  0  ] qw(1)
    //                      [    0     0       0.5*(qw*I3 + [qv]_x)      0  ] qv(3)
    //                      [    0     0       0                         1  ] c(1)
    // qv = [qx, qy, qz]^T and [qv]_x is the cross-product matrix.
    Eigen::Matrix<double, 11, 10> stateLift = Eigen::Matrix<double, 11, 10>::Zero();
    stateLift.block<6, 6>(0, 0).setIdentity();
    stateLift.block<1, 3>(6, 6) = -0.5 * q.tail<3>().transpose();
    Eigen::Matrix3d cross;
    cross << 0, -q(3), q(2), q(3), 0, -q(1), -q(2), q(1), 0;
    stateLift.block<3, 3>(7, 6) = 0.5 * (q(0) * Eigen::Matrix3d::Identity() + cross);
    stateLift(10, 9) = 1;

    const Eigen::MatrixXd errorMeasurementJacobian = nominalJacobian * stateLift;
    if (!errorMeasurementJacobian.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    measurementJacobian = errorMeasurementJacobian;
    return NUMX_OK;
}

} // namespace astra
