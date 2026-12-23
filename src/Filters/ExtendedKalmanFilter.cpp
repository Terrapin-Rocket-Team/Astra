//Created by Divyansh Srivastava on 11/11/2026
#include "ExtendedKalmanFilter.h"

#include <algorithm>
#include <cmath>

namespace astra {

struct NavigationForces {
    Eigen::Matrix3d rotation;
    Eigen::Vector3d dragAcceleration = Eigen::Vector3d::Zero();
    double thrustAcceleration = 0;
    Eigen::Vector3d relativeVelocity;
    double speed = 0;
    double dragArea = 0;
};

struct NavigationLinearization : NavigationForces {
    Eigen::Matrix3d dragVelocity = Eigen::Matrix3d::Zero();
    Eigen::Vector3d dragAltitude = Eigen::Vector3d::Zero();
    Eigen::Vector3d dragCorrection = Eigen::Vector3d::Zero();
};

// Steps 1, 3, and 5 validate finite symmetric positive-semidefinite covariances so the saved uncertainty remains meaningful.
static bool isValidCovariance(const Eigen::MatrixXd &value, Eigen::Index size)
{
    if (size <= 0 || value.rows() != size || value.cols() != size || !value.allFinite()) {
        return false;
    }
    const double scale = std::max(1.0, value.cwiseAbs().maxCoeff());
    if ((value - value.transpose()).cwiseAbs().maxCoeff() > 1e-10 * scale) {
        return false;
    }
    Eigen::MatrixXd symmetric = 0.5 * value + 0.5 * value.transpose();
    symmetric.diagonal().array() += 1e-12 * scale;
    const Eigen::LLT<Eigen::MatrixXd> decomposition(symmetric);
    return decomposition.info() == Eigen::Success;
}

// Steps 1, 2, and 5 normalize the nominal quaternion so propagation and correction keep a valid body-to-ENU rotation.
static bool normalizeNavigationState(Eigen::VectorXd &state)
{
    if (state.size() != 11 || !state.allFinite()) {
        return false;
    }
    const double norm = state.segment<4>(6).stableNorm();
    if (!std::isfinite(norm) || norm <= 0) {
        return false;
    }
    state.segment<4>(6) /= norm;
    return state.allFinite();
}

// Returns the matrix representing the cross product with the supplied vector.
static Eigen::Matrix3d skew(const Eigen::Vector3d &value)
{
    Eigen::Matrix3d result;
    result << 0, -value.z(), value.y(),
              value.z(), 0, -value.x(),
              -value.y(), value.x(), 0;
    return result;
}

// Step 2 computes the forces once so the nominal dynamics and their optional linearization use the same acceleration.
static bool evaluateNavigationForces(const Eigen::VectorXd &state,
                                     const ExtendedKalmanFilter::NavigationModelInputs &inputs,
                                     NavigationForces &result)
{
    if (state.size() != 11 || !state.allFinite() || !inputs.windENU.allFinite() ||
        !inputs.bodyRates.allFinite()) {
        return false;
    }
    const double values[] = {
        inputs.mass, inputs.thrust, inputs.density, inputs.bodyDragCoefficient,
        inputs.referenceArea, inputs.airbrakeDragArea
    };
    for (double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    if (inputs.mass <= 0 || inputs.density < 0 || inputs.referenceArea < 0 ||
        inputs.bodyDragCoefficient < 0 || inputs.airbrakeDragArea < 0) {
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
    result.relativeVelocity = state.segment<3>(3) - inputs.windENU;
    if (!result.relativeVelocity.allFinite()) {
        return false;
    }
    result.speed = result.relativeVelocity.stableNorm();
    if (!std::isfinite(result.speed)) {
        return false;
    }
    if (result.speed == 0) {
        result.dragAcceleration.setZero();
        return true;
    }
    const double bodyDragArea = inputs.bodyDragCoefficient * inputs.referenceArea;
    result.dragArea = state(10) * bodyDragArea + inputs.airbrakeDragArea;
    const double dragScale = inputs.density * halfInverseMass * result.dragArea * result.speed;
    result.dragAcceleration = -dragScale * result.relativeVelocity;
    return result.dragAcceleration.allFinite();
}

// Step 2 evaluates f(x, u) so each RK4 stage can integrate the rocket's nonlinear equations of motion.
static Eigen::VectorXd navigationDynamics(const Eigen::VectorXd &state,
                                          const Eigen::Vector3d &bodyRates,
                                          const NavigationForces &forces)
{
    const Eigen::Vector3d velocity = state.segment<3>(3);
    const Eigen::Vector3d gravity(0, 0, -9.81);
    const Eigen::Vector3d thrustAcceleration = forces.thrustAcceleration * forces.rotation.col(2);
    const Eigen::Vector3d acceleration = thrustAcceleration + forces.dragAcceleration + gravity;

    const double qw = state(6);
    const Eigen::Vector3d qv = state.segment<3>(7);
    Eigen::Vector4d qDot;
    qDot(0) = -0.5 * qv.dot(bodyRates);
    qDot.tail<3>() = 0.5 * (qw * bodyRates + qv.cross(bodyRates));

    Eigen::VectorXd xDot(11);
    xDot << velocity, acceleration, qDot, 0.0; // The nominal drag correction c stays constant.
    return xDot;
}

// Dynamics of the system
Eigen::VectorXd ExtendedKalmanFilter::Dynamics(const Eigen::VectorXd &state,
                                               const NavigationModelInputs &inputs)
{
    NavigationForces forces;
    if (!evaluateNavigationForces(state, inputs, forces)) {
        return {};
    }
    Eigen::VectorXd xDot = navigationDynamics(state, inputs.bodyRates, forces);
    if (!xDot.allFinite()) {
        return {};
    }
    return xDot;
}

// Evaluates the drag derivatives needed for the dynamics and accelerometer Jacobians.
//evaluates drag and stuff using lookup table values and current state. NEED TO CHECK
//needed for our A matrix and state propogation
static bool linearizeNavigation(const Eigen::VectorXd &state,
                                const ExtendedKalmanFilter::NavigationModelInputs &inputs,
                                NavigationLinearization &result)
{
    if (!evaluateNavigationForces(state, inputs, result) ||
        !std::isfinite(inputs.soundSpeed) || inputs.soundSpeed <= 0 ||
        !std::isfinite(inputs.densityGradient) || !std::isfinite(inputs.soundSpeedGradient) ||
        !std::isfinite(inputs.bodyDragCoefficientMachSlope) ||
        !std::isfinite(inputs.airbrakeDragAreaMachSlope)) {
        return false;
    }
    const double speed = result.speed;
    if (speed == 0) {
        return true;
    }

    const Eigen::Vector3d &relativeVelocity = result.relativeVelocity;
    const double halfInverseMass = 0.5 / inputs.mass;
    const double bodyDragArea = inputs.bodyDragCoefficient * inputs.referenceArea;
    const double bodyDragAreaSlope = inputs.bodyDragCoefficientMachSlope * inputs.referenceArea;
    const double dragArea = result.dragArea;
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
    const double correctionScale = densityScale * bodyDragArea * speed;
    const double coefficients[] = {
        bodyDragArea, bodyDragAreaSlope, dragArea, dragAreaMachSlope, mach,
        soundGradientRatio, machAltitudeGradient, dragAreaAltitudeGradient,
        dragAreaSpeedGradient, densityScale, densityGradientScale, altitudeScale,
        correctionScale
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
    result.dragVelocity = -densityScale * (frozenDragDerivative + machDragDerivative);
    result.dragAltitude = -(speed * altitudeScale) * relativeVelocity;
    result.dragCorrection = -correctionScale * relativeVelocity;
    return result.dragAcceleration.allFinite() && result.dragVelocity.allFinite()
        && result.dragAltitude.allFinite() && result.dragCorrection.allFinite();
}

// Returns dyanmics Jacobian A. Takes in the placeholds and evaluates them in that timestep
static Eigen::Matrix<double, 10, 10> navigationDynamicsJacobian(
    const NavigationLinearization &model,
    const ExtendedKalmanFilter::NavigationModelInputs &inputs)
{
    Eigen::Matrix<double, 10, 10> result = Eigen::Matrix<double, 10, 10>::Zero();
    result.block<3, 3>(0, 3).setIdentity();
    result.block<3, 1>(3, 2) = model.dragAltitude;
    result.block<3, 3>(3, 3) = model.dragVelocity;
    result.block<3, 3>(3, 6) = -model.thrustAcceleration * model.rotation
        * skew(Eigen::Vector3d::UnitZ());
    result.block<3, 1>(3, 9) = model.dragCorrection;
    result.block<3, 3>(6, 6) = -skew(inputs.bodyRates);
    return result;
}

// Step 4 shares the first three rows of H so GPS and barometer readings can be used without a drag model.
static Eigen::Matrix<double, 3, 10> positionMeasurementJacobian()
{
    return Eigen::Matrix<double, 3, 10>::Identity();
}

// Step 4 evaluates H and h together so all six rows use the same nominal state and body rotation.
numx_status_t ExtendedKalmanFilter::MeasurementJacobian(
    const Eigen::VectorXd &state, const NavigationModelInputs &inputs,
    NavigationMeasurementModel &result)
{
    NavigationLinearization model;
    if (!linearizeNavigation(state, inputs, model)) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::Matrix3d enuToBody = model.rotation.transpose();
    const Eigen::Vector3d bodyDrag = enuToBody * model.dragAcceleration;
    NavigationMeasurementModel candidate;
    candidate.prediction.head<3>() = state.head<3>();
    candidate.prediction.tail<3>() = bodyDrag;
    candidate.prediction(5) += model.thrustAcceleration;

    auto &jacobian = candidate.jacobian;
    jacobian.topRows<3>() = positionMeasurementJacobian();
    jacobian.block<3, 2>(3, 0).setZero();
    jacobian.block<3, 1>(3, 2) = enuToBody * model.dragAltitude;
    jacobian.block<3, 3>(3, 3) = enuToBody * model.dragVelocity;
    jacobian.block<3, 3>(3, 6) = skew(bodyDrag);
    jacobian.block<3, 1>(3, 9) = enuToBody * model.dragCorrection;
    if (!jacobian.allFinite() || !candidate.prediction.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    result = candidate;
    return NUMX_OK;
}

// Step 2 uses supplied altitude gradients and Mach slopes to update local physics values consistently along the RK4 reference trajectory.
static bool navigationInputsAtState(
    const Eigen::VectorXd &referenceState,
    const ExtendedKalmanFilter::NavigationModelInputs &referenceInputs,
    const Eigen::VectorXd &state,
    ExtendedKalmanFilter::NavigationModelInputs &inputs)
{
    if (referenceState.size() != 11 || state.size() != 11 ||
        !referenceState.allFinite() || !state.allFinite() ||
        !std::isfinite(referenceInputs.soundSpeed) || referenceInputs.soundSpeed <= 0) {
        return false;
    }
    inputs = referenceInputs;
    const double altitudeChange = state(2) - referenceState(2);
    inputs.density += inputs.densityGradient * altitudeChange;
    inputs.soundSpeed += inputs.soundSpeedGradient * altitudeChange;
    if (!std::isfinite(inputs.soundSpeed) || inputs.soundSpeed <= 0) {
        return false;
    }
    const Eigen::Vector3d referenceVelocity = referenceState.segment<3>(3) - inputs.windENU;
    const Eigen::Vector3d velocity = state.segment<3>(3) - inputs.windENU;
    const double referenceMach = referenceVelocity.stableNorm() / referenceInputs.soundSpeed;
    const double mach = velocity.stableNorm() / inputs.soundSpeed;
    const double machChange = mach - referenceMach;
    inputs.bodyDragCoefficient += inputs.bodyDragCoefficientMachSlope * machChange;
    inputs.airbrakeDragArea += inputs.airbrakeDragAreaMachSlope * machChange;
    return std::isfinite(referenceMach) && std::isfinite(mach);
}

struct NavigationPredictionDerivative {
    Eigen::VectorXd state;
    Eigen::Matrix<double, 10, 10> transition;
    Eigen::Matrix<double, 10, 10> processCovariance;
};

// Steps 2 and 3 evaluate nonlinear state, STM, and process-noise rates so RK4 advances the mean and uncertainty over the same interval.
static bool navigationPredictionDerivative(
    const Eigen::VectorXd &referenceState,
    const ExtendedKalmanFilter::NavigationModelInputs &referenceInputs,
    const Eigen::VectorXd &state,
    const Eigen::Matrix<double, 10, 10> &transition,
    const Eigen::Matrix<double, 10, 10> &processCovariance,
    const Eigen::MatrixXd &continuousErrorNoise,
    NavigationPredictionDerivative &derivative)
{
    Eigen::VectorXd normalizedState = state;
    ExtendedKalmanFilter::NavigationModelInputs inputs;
    NavigationLinearization model;
    if (!normalizeNavigationState(normalizedState) ||
        !navigationInputsAtState(referenceState, referenceInputs, normalizedState, inputs) ||
        !linearizeNavigation(normalizedState, inputs, model)) {
        return false;
    }
    const Eigen::Matrix<double, 10, 10> dynamics = navigationDynamicsJacobian(model, inputs);
    derivative.state = navigationDynamics(normalizedState, inputs.bodyRates, model);
    derivative.transition = dynamics * transition;
    derivative.processCovariance = dynamics * processCovariance
        + processCovariance * dynamics.transpose() + continuousErrorNoise;
    return dynamics.allFinite() && derivative.state.allFinite()
        && derivative.transition.allFinite() && derivative.processCovariance.allFinite();
}

// Stores the dimensions used by the state and its A/H Jacobians.
ExtendedKalmanFilter::ExtendedKalmanFilter(int measurementSize, int controlSize, int stateSize)
    : measurementSize(measurementSize), controlSize(controlSize), stateSize(stateSize)
{
}

// Step 1 initializes the nominal state and Gaussian error covariance while keeping continuous noise separate from interval Q_d.
numx_status_t ExtendedKalmanFilter::Init(
    const Eigen::VectorXd &x_in, const Eigen::MatrixXd &P_in,
    const Eigen::MatrixXd &continuousErrorNoise)
{
    if (stateSize != 11 || measurementSize < 0 || controlSize < 0 ||
        !isValidCovariance(P_in, 10) || !isValidCovariance(continuousErrorNoise, 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::VectorXd initialState = x_in;
    if (!normalizeNavigationState(initialState)) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::MatrixXd initialCovariance = 0.5 * P_in + 0.5 * P_in.transpose();
    const Eigen::MatrixXd initialNoise = 0.5 * continuousErrorNoise
        + 0.5 * continuousErrorNoise.transpose();
    X = initialState;
    P = initialCovariance;
    Q = initialNoise;
    A.resize(0, 0);
    H.resize(0, 0);
    R.resize(0, 0);
    K.resize(0, 0);
    F = Eigen::MatrixXd::Identity(10, 10);
    Qd = Eigen::MatrixXd::Zero(10, 10);
    initialized = true;
    return NUMX_OK;
}

// Step 1 preserves the original matrix-based initialization interface while validating its nominal and error-coordinate dimensions.
numx_status_t ExtendedKalmanFilter::Init(
    const Eigen::VectorXd &x_in, const Eigen::MatrixXd &P_in,
    const Eigen::MatrixXd &A_in, const Eigen::MatrixXd &H_in,
    const Eigen::MatrixXd &R_in, const Eigen::MatrixXd &Q_in)
{
    if (A_in.rows() != 10 || A_in.cols() != 10 || !A_in.allFinite() ||
        H_in.rows() <= 0 || H_in.cols() != 10 || !H_in.allFinite() ||
        !isValidCovariance(R_in, H_in.rows())) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::MatrixXd initialDynamics = A_in;
    const Eigen::MatrixXd initialMeasurement = H_in;
    const Eigen::MatrixXd initialMeasurementNoise = 0.5 * R_in + 0.5 * R_in.transpose();
    const numx_status_t status = Init(x_in, P_in, Q_in);
    if (status != NUMX_OK) {
        return status;
    }
    A = initialDynamics;
    H = initialMeasurement;
    R = initialMeasurementNoise;
    measurementSize = static_cast<int>(H.rows());
    return NUMX_OK;
}

// Steps 2 and 3 construct the nonlinear discrete prediction and its STM before applying P_minus = F P_plus F_transpose + Q_d.
numx_status_t ExtendedKalmanFilter::Predict(double dt, const NavigationModelInputs &inputs)
{
    if (!initialized || stateSize != 11 || !std::isfinite(dt) || dt <= 0 ||
        X.size() != 11 || !isValidCovariance(P, 10) || !isValidCovariance(Q, 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::Matrix<double, 10, 10> identity = Eigen::Matrix<double, 10, 10>::Identity();
    const Eigen::Matrix<double, 10, 10> zero = Eigen::Matrix<double, 10, 10>::Zero();
    NavigationPredictionDerivative k1, k2, k3, k4;
    if (!navigationPredictionDerivative(X, inputs, X, identity, zero, Q, k1) ||
        !navigationPredictionDerivative(X, inputs, X + (0.5 * dt) * k1.state,
            identity + (0.5 * dt) * k1.transition,
            (0.5 * dt) * k1.processCovariance, Q, k2) ||
        !navigationPredictionDerivative(X, inputs, X + (0.5 * dt) * k2.state,
            identity + (0.5 * dt) * k2.transition,
            (0.5 * dt) * k2.processCovariance, Q, k3) ||
        !navigationPredictionDerivative(X, inputs, X + dt * k3.state,
            identity + dt * k3.transition, dt * k3.processCovariance, Q, k4)) {
        return NUMX_ERR_INVALID_ARG;
    }

    Eigen::VectorXd predictedState = X + (dt / 6.0)
        * (k1.state + 2 * k2.state + 2 * k3.state + k4.state);
    Eigen::MatrixXd transition = identity + (dt / 6.0)
        * (k1.transition + 2 * k2.transition + 2 * k3.transition + k4.transition);
    Eigen::MatrixXd processCovariance = (dt / 6.0)
        * (k1.processCovariance + 2 * k2.processCovariance
            + 2 * k3.processCovariance + k4.processCovariance);
    processCovariance = (0.5 * processCovariance + 0.5 * processCovariance.transpose()).eval();
    if (!normalizeNavigationState(predictedState) || !transition.allFinite() ||
        !isValidCovariance(processCovariance, 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::MatrixXd predictedCovariance = transition * P * transition.transpose()
        + processCovariance;
    predictedCovariance = (0.5 * predictedCovariance
        + 0.5 * predictedCovariance.transpose()).eval();
    NavigationModelInputs endpointInputs;
    NavigationLinearization endpointModel;
    if (!isValidCovariance(predictedCovariance, 10) ||
        !navigationInputsAtState(X, inputs, predictedState, endpointInputs) ||
        !linearizeNavigation(predictedState, endpointInputs, endpointModel)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::MatrixXd endpointDynamics = navigationDynamicsJacobian(endpointModel, endpointInputs);
    if (!endpointDynamics.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    X.swap(predictedState);
    P.swap(predictedCovariance);
    F.swap(transition);
    Qd.swap(processCovariance);
    A.swap(endpointDynamics);
    return NUMX_OK;
}

// Stores the supplied numerical continuous error-dynamics Jacobian A.
//stored jacobian 
numx_status_t ExtendedKalmanFilter::SetDynamicsJacobian(const Eigen::MatrixXd &value)
{
    if (stateSize <= 0 || value.rows() <= 0 || value.rows() != value.cols() ||
        !value.allFinite() || (initialized && value.rows() != 10) ||
        (H.size() > 0 && H.cols() != value.cols())) {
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
        value.cols() <= 0 || !value.allFinite() || (initialized && value.cols() != 10) ||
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
    const Eigen::Matrix<double, 10, 10> candidate = navigationDynamicsJacobian(model, inputs);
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
    NavigationMeasurementModel model;
    if (MeasurementJacobian(nominalState, inputs, model) != NUMX_OK) {
        return NUMX_ERR_INVALID_ARG;
    }
    H = model.jacobian.bottomRows<3>();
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
    return positionMeasurementJacobian().bottomRows<1>();
}

// Returns the GPS measurement Jacobian H_gps that selects East and North position errors.
//mapping jacobian
Eigen::Matrix<double, 2, 10> ExtendedKalmanFilter::GPSHorizontalJacobian()
{
    // Columns: [dp_E dp_N dp_U dv_E dv_N dv_U dth_x dth_y dth_z dc].
    // H_gps = [ 1    0    0    0    0    0    0     0     0    0 ]  East
    //         [ 0    1    0    0    0    0    0     0     0    0 ]  North.
    return positionMeasurementJacobian().topRows<2>();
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

// Step 5 injects the right-local attitude correction and computes its covariance-reset Jacobian to keep P consistent with the corrected quaternion.
static bool injectMeasurementCorrection(Eigen::VectorXd &state,
                                        const Eigen::Matrix<double, 10, 1> &error,
                                        Eigen::Matrix3d &attitudeReset)
{
    if (state.size() != 11 || !state.allFinite() || !error.allFinite()) {
        return false;
    }
    const Eigen::Vector3d angle = error.segment<3>(6);
    const double magnitude = angle.stableNorm();
    if (!std::isfinite(magnitude)) {
        return false;
    }
    Eigen::Vector4d deltaQuaternion;
    if (magnitude < 1e-4) {
        const double squared = magnitude * magnitude;
        const double fourth = squared * squared;
        const double quaternionScale = 0.5 - squared / 48.0 + fourth / 3840.0;
        deltaQuaternion(0) = 1.0 - squared / 8.0 + fourth / 384.0;
        deltaQuaternion.tail<3>() = quaternionScale * angle;
        const Eigen::Matrix3d cross = skew(angle);
        attitudeReset = Eigen::Matrix3d::Identity()
            - (0.5 - squared / 24.0 + fourth / 720.0) * cross
            + (1.0 / 6.0 - squared / 120.0 + fourth / 5040.0) * cross * cross;
    } else {
        const Eigen::Vector3d axis = angle / magnitude;
        deltaQuaternion(0) = std::cos(0.5 * magnitude);
        deltaQuaternion.tail<3>() = std::sin(0.5 * magnitude) * axis;
        const Eigen::Matrix3d axisCross = skew(axis);
        attitudeReset = Eigen::Matrix3d::Identity()
            - ((1.0 - std::cos(magnitude)) / magnitude) * axisCross
            + (1.0 - std::sin(magnitude) / magnitude) * axisCross * axisCross;
    }
    const Eigen::Vector4d quaternion = state.segment<4>(6);
    Eigen::Vector4d correctedQuaternion;
    correctedQuaternion(0) = quaternion(0) * deltaQuaternion(0)
        - quaternion.tail<3>().dot(deltaQuaternion.tail<3>());
    correctedQuaternion.tail<3>() = quaternion(0) * deltaQuaternion.tail<3>()
        + deltaQuaternion(0) * quaternion.tail<3>()
        + skew(quaternion.tail<3>()) * deltaQuaternion.tail<3>();
    state.head<6>() += error.head<6>();
    state.segment<4>(6) = correctedQuaternion;
    state(10) += error(9);
    return attitudeReset.allFinite() && normalizeNavigationState(state);
}

// Steps 4 and 5 use the predicted measurement and its error Jacobian to correct the nominal state and covariance with a discrete sensor reading.
numx_status_t ExtendedKalmanFilter::UpdateEKF(
    const Eigen::VectorXd &z, const Eigen::VectorXd &predictedMeasurement,
    const Eigen::MatrixXd &measurementJacobian,
    const Eigen::MatrixXd &measurementCovariance)
{
    const Eigen::Index count = z.size();
    if (!initialized || stateSize != 11 || X.size() != 11 || !X.allFinite() ||
        count <= 0 || predictedMeasurement.size() != count ||
        measurementJacobian.rows() != count || measurementJacobian.cols() != 10 ||
        !z.allFinite() || !predictedMeasurement.allFinite() ||
        !measurementJacobian.allFinite() || !isValidCovariance(P, 10) ||
        !isValidCovariance(measurementCovariance, count)) {
        return NUMX_ERR_INVALID_ARG;
    }
    const double quaternionNormSquared = X.segment<4>(6).squaredNorm();
    if (!std::isfinite(quaternionNormSquared) ||
        std::abs(quaternionNormSquared - 1.0) > 1e-6) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::MatrixXd priorCovariance = 0.5 * P + 0.5 * P.transpose();
    Eigen::MatrixXd nextH = measurementJacobian;
    Eigen::MatrixXd nextR = 0.5 * measurementCovariance
        + 0.5 * measurementCovariance.transpose();
    const Eigen::VectorXd residual = z - predictedMeasurement;
    const Eigen::MatrixXd projectedCovariance = nextH * priorCovariance;
    Eigen::MatrixXd innovationCovariance = projectedCovariance * nextH.transpose() + nextR;
    if (!residual.allFinite() || !projectedCovariance.allFinite() ||
        !innovationCovariance.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    innovationCovariance = (0.5 * innovationCovariance
        + 0.5 * innovationCovariance.transpose()).eval();
    const Eigen::LDLT<Eigen::MatrixXd> innovationSolve(innovationCovariance);
    if (innovationSolve.info() != Eigen::Success ||
        !innovationSolve.vectorD().allFinite() ||
        (innovationSolve.vectorD().array() <= 0).any()) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::MatrixXd nextK = innovationSolve.solve(projectedCovariance).transpose();
    if (innovationSolve.info() != Eigen::Success || !nextK.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::Matrix<double, 10, 1> error = nextK * residual;
    const Eigen::Matrix<double, 10, 10> joseph =
        Eigen::Matrix<double, 10, 10>::Identity() - nextK * nextH;
    Eigen::MatrixXd nextP = joseph * priorCovariance * joseph.transpose()
        + nextK * nextR * nextK.transpose();
    Eigen::VectorXd nextState = X;
    Eigen::Matrix3d attitudeReset;
    if (!error.allFinite() || !joseph.allFinite() || !nextP.allFinite() ||
        !injectMeasurementCorrection(nextState, error, attitudeReset)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::Matrix<double, 10, 10> reset = Eigen::Matrix<double, 10, 10>::Identity();
    reset.block<3, 3>(6, 6) = attitudeReset;
    nextP = (reset * nextP * reset.transpose()).eval();
    nextP = (0.5 * nextP + 0.5 * nextP.transpose()).eval();
    if (!isValidCovariance(nextP, 10)) {
        return NUMX_ERR_INVALID_ARG;
    }
    X.swap(nextState);
    P.swap(nextP);
    H.swap(nextH);
    R.swap(nextR);
    K.swap(nextK);
    measurementSize = static_cast<int>(count);
    return NUMX_OK;
}

// Step 4 predicts a linear nominal measurement and maps its Jacobian into right-local error coordinates before correction.
numx_status_t ExtendedKalmanFilter::Update(
    const Eigen::VectorXd &z, const Eigen::MatrixXd &nominalObservationMatrix,
    const Eigen::MatrixXd &measurementCovariance)
{
    if (!initialized || stateSize != 11 || X.size() != 11 ||
        nominalObservationMatrix.rows() <= 0 || nominalObservationMatrix.cols() != 11 ||
        nominalObservationMatrix.rows() != z.size() || !nominalObservationMatrix.allFinite()) {
        return NUMX_ERR_INVALID_ARG;
    }
    const Eigen::VectorXd predictedMeasurement = nominalObservationMatrix * X;
    Eigen::MatrixXd measurementJacobian;
    if (ConvertNavigationMeasurementJacobian(nominalObservationMatrix, X,
                                            measurementJacobian) != NUMX_OK) {
        return NUMX_ERR_INVALID_ARG;
    }
    return UpdateEKF(z, predictedMeasurement, measurementJacobian, measurementCovariance);
}

// Steps 4 and 5 select matching rows of z, h and H and both axes of R so only fresh readings enter the correction.
numx_status_t ExtendedKalmanFilter::UpdateNavigation(
    const NavigationMeasurements &measurements, const NavigationModelInputs &inputs)
{
    if (!initialized || stateSize != 11 || X.size() != 11) {
        return NUMX_ERR_INVALID_ARG;
    }

    int rows[6];
    int count = 0;
    if (measurements.hasGPS) {
        rows[count++] = 0;
        rows[count++] = 1;
    }
    if (measurements.hasBarometer) {
        rows[count++] = 2;
    }
    if (measurements.hasAccelerometer) {
        rows[count++] = 3;
        rows[count++] = 4;
        rows[count++] = 5;
    }
    if (count == 0) {
        return NUMX_ERR_INVALID_ARG;
    }

    NavigationMeasurementModel model;
    if (measurements.hasAccelerometer) {
        if (MeasurementJacobian(X, inputs, model) != NUMX_OK) {
            return NUMX_ERR_INVALID_ARG;
        }
    } else {
        model.prediction.head<3>() = X.head<3>();
        model.jacobian.topRows<3>() = positionMeasurementJacobian();
    }

    Eigen::VectorXd z(count), prediction(count);
    Eigen::MatrixXd jacobian(count, 10), covariance(count, count);
    for (int i = 0; i < count; ++i) {
        const int row = rows[i];
        z(i) = measurements.values(row);
        prediction(i) = model.prediction(row);
        jacobian.row(i) = model.jacobian.row(row);
        for (int j = 0; j < count; ++j) {
            covariance(i, j) = measurements.covariance(row, rows[j]);
        }
    }
    return UpdateEKF(z, prediction, jacobian, covariance);
}

// Steps 4 and 5 select the barometer row to correct relative Up position.
numx_status_t ExtendedKalmanFilter::UpdateBarometer(double relativeAltitude, double variance)
{
    NavigationMeasurements measurements;
    measurements.hasBarometer = true;
    measurements.values(2) = relativeAltitude;
    measurements.covariance(2, 2) = variance;
    return UpdateNavigation(measurements, NavigationModelInputs{});
}

// Steps 4 and 5 compare a local East/North GPS reading with the predicted position to correct the state and covariance.
numx_status_t ExtendedKalmanFilter::UpdateGPSHorizontal(
    const Eigen::Vector2d &position, const Eigen::Matrix2d &covariance)
{
    NavigationMeasurements measurements;
    measurements.hasGPS = true;
    measurements.values.head<2>() = position;
    measurements.covariance.topLeftCorner<2, 2>() = covariance;
    return UpdateNavigation(measurements, NavigationModelInputs{});
}

// Steps 4 and 5 predict body specific force and its Jacobian so an accelerometer reading corrects the physics-based state and covariance.
numx_status_t ExtendedKalmanFilter::UpdateAccelerometer(
    const Eigen::Vector3d &specificForce, const NavigationModelInputs &inputs,
    const Eigen::Matrix3d &covariance)
{
    NavigationMeasurements measurements;
    measurements.hasAccelerometer = true;
    measurements.values.tail<3>() = specificForce;
    measurements.covariance.bottomRightCorner<3, 3>() = covariance;
    return UpdateNavigation(measurements, inputs);
}

// Step 4 converts continuous white-noise intensity into covariance for a sensor reading averaged over its interval.
numx_status_t ExtendedKalmanFilter::DiscretizeMeasurementNoise(
    const Eigen::MatrixXd &continuousIntensity, double averagingInterval,
    Eigen::MatrixXd &measurementCovariance)
{
    if (!std::isfinite(averagingInterval) || averagingInterval <= 0 ||
        continuousIntensity.rows() <= 0 ||
        !isValidCovariance(continuousIntensity, continuousIntensity.rows())) {
        return NUMX_ERR_INVALID_ARG;
    }
    Eigen::MatrixXd candidate = (0.5 * continuousIntensity
        + 0.5 * continuousIntensity.transpose()) / averagingInterval;
    if (!isValidCovariance(candidate, continuousIntensity.rows())) {
        return NUMX_ERR_INVALID_ARG;
    }
    measurementCovariance.swap(candidate);
    return NUMX_OK;
}

} // namespace astra
