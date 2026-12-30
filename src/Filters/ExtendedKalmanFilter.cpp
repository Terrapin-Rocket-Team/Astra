//Created by Divyansh Srivastava on 11/11/2026
#include "ExtendedKalmanFilter.h"
#include "../RecordData/Logging/EventLogger.h"

namespace astra {

using namespace Eigen;

#pragma region Shared Helpers

struct NavigationForces {
    Matrix3d rotation;
    Vector3d dragAcceleration = Vector3d::Zero();
    double thrustAcceleration = 0;
    Vector3d relativeVelocity;
    double speed = 0;
    double dragArea = 0;
};

struct NavigationLinearization : NavigationForces {
    Matrix3d dragVelocity = Matrix3d::Zero();
    Vector3d dragAltitude = Vector3d::Zero();
    Vector3d dragCorrection = Vector3d::Zero();
};

// Steps 1, 3, and 5 validate finite symmetric positive-semidefinite covariances so the saved uncertainty remains meaningful.
static bool isValidCovariance(const MatrixXd &value, Index size)
{
    if (size <= 0 || value.rows() != size || value.cols() != size || !value.allFinite()) {
        return false;
    }
    const double scale = std::max(1.0, value.cwiseAbs().maxCoeff());
    if ((value - value.transpose()).cwiseAbs().maxCoeff() > 1e-10 * scale) {
        return false;
    }
    MatrixXd symmetric = 0.5 * value + 0.5 * value.transpose();
    symmetric.diagonal().array() += 1e-12 * scale;
    const LLT<MatrixXd> decomposition(symmetric);
    return decomposition.info() == Success;
}

// Steps 1, 2, and 5 normalize the nominal quaternion so propagation and correction keep a valid body-to-ENU rotation.
static bool normalizeNavigationState(VectorXd &state)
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

// Steps 2, 4 and 5 check the state length before reading the unit quaternion used for rotations.
static bool isValidNavigationState(const VectorXd &state)
{
    return state.size() == 11 && state.allFinite() &&
        std::abs(state.segment<4>(6).squaredNorm() - 1.0) <= 1e-6;
}

// Returns the matrix representing the cross product with the supplied vector.
static Matrix3d skew(const Vector3d &value)
{
    Matrix3d result;
    result << 0, -value.z(), value.y(),
              value.z(), 0, -value.x(),
              -value.y(), value.x(), 0;
    return result;
}

#pragma endregion // Shared Helpers

#pragma region Initialization

// Stores the dimensions used by the state and its A/H Jacobians.
ExtendedKalmanFilter::ExtendedKalmanFilter(int measurementSize, int controlSize, int stateSize)
    : measurementSize(measurementSize), controlSize(controlSize), stateSize(stateSize)
{
}

// Step 1 initializes the nominal state and error covariance while preserving the configured Q and R.
void ExtendedKalmanFilter::Init(const VectorXd &x_in, const MatrixXd &P_in)
{
    VectorXd initialState = x_in;
    if (stateSize != 11 || measurementSize < 0 || controlSize < 0 ||
        !isValidCovariance(P_in, 10) || !isValidCovariance(Q, 10) ||
        !normalizeNavigationState(initialState)) {
        return;
    }
    const MatrixXd initialCovariance = 0.5 * P_in + 0.5 * P_in.transpose();
    X = initialState;
    P = initialCovariance;
    A.resize(0, 0);
    H.resize(0, 0);
    K.resize(0, 0);
    F = MatrixXd::Identity(10, 10);
    initialized = true;
    LOGI("EKF initialized");
}

#pragma endregion // Initialization

#pragma region Navigation Dynamics

// Step 2 computes the forces once so the nominal dynamics and their optional linearization use the same acceleration.
static bool evaluateNavigationForces(const VectorXd &state,
                                     const ExtendedKalmanFilter::NavigationModelInputs &inputs,
                                     NavigationForces &result)
{
    if (!isValidNavigationState(state) || !inputs.windENU.allFinite() ||
        !inputs.bodyRates.allFinite() || !std::isfinite(inputs.thrust) ||
        !std::isfinite(inputs.mass) || inputs.mass <= 0 ||
        !std::isfinite(inputs.density) || inputs.density < 0 ||
        !std::isfinite(inputs.referenceArea) || inputs.referenceArea < 0 ||
        !std::isfinite(inputs.bodyDragCoefficient) || inputs.bodyDragCoefficient < 0 ||
        !std::isfinite(inputs.airbrakeDragArea) || inputs.airbrakeDragArea < 0) {
        return false;
    }
    const Vector4d q = state.segment<4>(6);
    const Vector3d qv = q.tail<3>();
    result.rotation = Matrix3d::Identity()
        + 2 * q(0) * skew(qv) + 2 * skew(qv) * skew(qv);
    result.thrustAcceleration = inputs.thrust / inputs.mass;
    const double halfInverseMass = 0.5 / inputs.mass;
    result.relativeVelocity = state.segment<3>(3) - inputs.windENU;
    if (!result.rotation.allFinite() || !std::isfinite(result.thrustAcceleration) ||
        !std::isfinite(halfInverseMass) || !result.relativeVelocity.allFinite()) {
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
static VectorXd navigationDynamics(const VectorXd &state,
                                   const Vector3d &bodyRates,
                                   const NavigationForces &forces)
{
    const Vector3d velocity = state.segment<3>(3);
    const Vector3d gravity(0, 0, -9.81);
    const Vector3d thrustAcceleration = forces.thrustAcceleration * forces.rotation.col(2);
    const Vector3d acceleration = thrustAcceleration + forces.dragAcceleration + gravity;

    const double qw = state(6);
    const Vector3d qv = state.segment<3>(7);
    Vector4d qDot;
    qDot(0) = -0.5 * qv.dot(bodyRates);
    qDot.tail<3>() = 0.5 * (qw * bodyRates + qv.cross(bodyRates));

    VectorXd xDot(11);
    xDot << velocity, acceleration, qDot, 0.0; // The nominal drag correction c stays constant.
    return xDot;
}

// Dynamics of the system
VectorXd ExtendedKalmanFilter::Dynamics(const VectorXd &state,
                                        const NavigationModelInputs &inputs)
{
    NavigationForces forces;
    if (!evaluateNavigationForces(state, inputs, forces)) {
        return {};
    }
    VectorXd xDot = navigationDynamics(state, inputs.bodyRates, forces);
    if (!xDot.allFinite()) {
        return {};
    }
    return xDot;
}

#pragma endregion // Navigation Dynamics

#pragma region Jacobian Calculations

// Evaluates the drag derivatives needed for the dynamics and accelerometer Jacobians.
//evaluates drag and stuff using lookup table values and current state. NEED TO CHECK
//needed for our A matrix and state propogation
static bool linearizeNavigation(const VectorXd &state,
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

    const Vector3d &relativeVelocity = result.relativeVelocity;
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
    const Matrix3d velocityOuter = relativeVelocity * relativeVelocity.transpose();
    const Matrix3d speedDerivative = speed * Matrix3d::Identity()
        + velocityOuter / speed;
    const Matrix3d frozenDragDerivative = dragArea * speedDerivative;
    const Matrix3d machDragDerivative = dragAreaSpeedGradient * velocityOuter;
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
static FixedMatrix<10, 10> navigationDynamicsJacobian(
    const NavigationLinearization &model,
    const ExtendedKalmanFilter::NavigationModelInputs &inputs)
{
    FixedMatrix<10, 10> result = FixedMatrix<10, 10>::Zero();
    result.block<3, 3>(0, 3).setIdentity();
    result.block<3, 1>(3, 2) = model.dragAltitude;
    result.block<3, 3>(3, 3) = model.dragVelocity;
    result.block<3, 3>(3, 6) = -model.thrustAcceleration * model.rotation
        * skew(Vector3d::UnitZ());
    result.block<3, 1>(3, 9) = model.dragCorrection;
    result.block<3, 3>(6, 6) = -skew(inputs.bodyRates);
    return result;
}

// Step 4 shares the first three rows of H so GPS and barometer readings can be used without a drag model.
static FixedMatrix<3, 10> positionMeasurementJacobian()
{
    return FixedMatrix<3, 10>::Identity();
}

// Step 4 predicts body specific force and its three Jacobian rows from the same drag and attitude model.
static bool accelerometerMeasurement(
    const VectorXd &state, const ExtendedKalmanFilter::NavigationModelInputs &inputs,
    FixedMatrix<3, 10> &jacobian, Vector3d &prediction)
{
    NavigationLinearization model;
    if (!linearizeNavigation(state, inputs, model)) {
        return false;
    }
    const Matrix3d enuToBody = model.rotation.transpose();
    const Vector3d bodyDrag = enuToBody * model.dragAcceleration;
    prediction = bodyDrag;
    prediction.z() += model.thrustAcceleration;

    jacobian.leftCols<2>().setZero();
    jacobian.col(2) = enuToBody * model.dragAltitude;
    jacobian.middleCols<3>(3) = enuToBody * model.dragVelocity;
    jacobian.middleCols<3>(6) = skew(bodyDrag);
    jacobian.col(9) = enuToBody * model.dragCorrection;
    return jacobian.allFinite() && prediction.allFinite();
}

// Step 4 stacks the position and specific-force rows when a joint correction needs all six channels.
void ExtendedKalmanFilter::MeasurementJacobian(
    const VectorXd &state, const NavigationModelInputs &inputs,
    FixedMatrix<6, 10> &jacobian, FixedMatrix<6, 1> &prediction)
{
    FixedMatrix<3, 10> accelJacobian;
    Vector3d specificForce;
    if (!accelerometerMeasurement(state, inputs, accelJacobian, specificForce)) {
        return;
    }
    jacobian.topRows<3>() = positionMeasurementJacobian();
    jacobian.bottomRows<3>() = accelJacobian;
    prediction.head<3>() = state.head<3>();
    prediction.tail<3>() = specificForce;
}

#pragma endregion // Jacobian Calculations

#pragma region Jacobian Setters

// Stores the supplied numerical continuous error-dynamics Jacobian A.
void ExtendedKalmanFilter::SetDynamicsJacobian(const MatrixXd &value)
{
    if (stateSize <= 0 || value.rows() <= 0 || value.rows() != value.cols() ||
        !value.allFinite() || (initialized && value.rows() != 10) ||
        (H.size() > 0 && H.cols() != value.cols())) {
        return;
    }

    A = value;
}

// Stores the supplied numerical measurement Jacobian H in error coordinates.
void ExtendedKalmanFilter::SetMeasurementJacobian(const MatrixXd &value)
{
    if (stateSize <= 0 || measurementSize <= 0 || value.rows() != measurementSize ||
        value.cols() <= 0 || !value.allFinite() || (initialized && value.cols() != 10) ||
        (A.size() > 0 && A.cols() != value.cols())) {
        return;
    }

    H = value;
}

#pragma endregion // Jacobian Setters

#pragma region Jacobian Evaluation

// Evaluates the prederived right-local navigation dynamics Jacobian and saves A.
void ExtendedKalmanFilter::EvaluateDynamicsJacobian(
    const VectorXd &nominalState, const NavigationModelInputs &inputs)
{
    NavigationLinearization model;
    if (stateSize != 11 || (H.size() > 0 && H.cols() != 10) ||
        !linearizeNavigation(nominalState, inputs, model)) {
        return;
    }
    const FixedMatrix<10, 10> candidate = navigationDynamicsJacobian(model, inputs);
    if (!candidate.allFinite()) {
        return;
    }
    A = candidate;
}

// Evaluates the prederived specific-force measurement Jacobian and saves H.
void ExtendedKalmanFilter::EvaluateAccelerometerJacobian(
    const VectorXd &nominalState, const NavigationModelInputs &inputs)
{
    FixedMatrix<3, 10> jacobian;
    Vector3d prediction;
    if (stateSize != 11 || measurementSize != 3 ||
        (A.size() > 0 && A.cols() != 10) ||
        !accelerometerMeasurement(nominalState, inputs, jacobian, prediction)) {
        return;
    }
    H = jacobian;
}

// Evaluates the fixed relative-altitude Jacobian and saves H.
void ExtendedKalmanFilter::EvaluateBarometerJacobian()
{
    if (stateSize != 11 || measurementSize != 1 ||
        (A.size() > 0 && A.cols() != 10)) {
        return;
    }
    H = BarometerJacobian();
}

// Evaluates the fixed East/North position Jacobian and saves H.
void ExtendedKalmanFilter::EvaluateGPSHorizontalJacobian()
{
    if (stateSize != 11 || measurementSize != 2 ||
        (A.size() > 0 && A.cols() != 10)) {
        return;
    }
    H = GPSHorizontalJacobian();
}

#pragma endregion // Jacobian Evaluation

#pragma region Jacobian Mappings

// Returns the barometer measurement Jacobian H_baro that selects the Up position error.
FixedMatrix<1, 10> ExtendedKalmanFilter::BarometerJacobian()
{
    // Columns: [dp_E dp_N dp_U dv_E dv_N dv_U dth_x dth_y dth_z dc].
    // H_baro = [ 0    0    1    0    0    0    0     0     0    0 ].
    // One row: relative barometric altitude (Up).
    return positionMeasurementJacobian().bottomRows<1>();
}

// Returns the GPS measurement Jacobian H_gps that selects East and North position errors.
FixedMatrix<2, 10> ExtendedKalmanFilter::GPSHorizontalJacobian()
{
    // Columns: [dp_E dp_N dp_U dv_E dv_N dv_U dth_x dth_y dth_z dc].
    // H_gps = [ 1    0    0    0    0    0    0     0     0    0 ]  East
    //         [ 0    1    0    0    0    0    0     0     0    0 ]  North.
    return positionMeasurementJacobian().topRows<2>();
}

// Converts a supplied nominal sensor Jacobian J into the right-local measurement Jacobian H.
void ExtendedKalmanFilter::ConvertNavigationMeasurementJacobian(
    const MatrixXd &nominalJacobian, const VectorXd &nominalState,
    MatrixXd &measurementJacobian)
{
    // Rows are sensor outputs; columns are [dp_ENU(3), dv_ENU(3), dtheta_body(3), dc].
    // H (m x 10) = [ H_p(m x 3)  H_v(m x 3)  H_theta(m x 3)  H_c(m x 1) ].
    // Each block contains dh/d(error component); values depend on the sensor model.
    // H = J_nominal(m x 11) * stateLift(11 x 10).
    if (!isValidNavigationState(nominalState) || nominalJacobian.rows() <= 0 ||
        nominalJacobian.cols() != 11 || !nominalJacobian.allFinite()) {
        return;
    }
    const Vector4d q = nominalState.segment<4>(6);
    // Derivative of [p, v, q_est * Exp(dtheta_body), c] at zero error.
    // stateLift columns:       dp(3)  dv(3)  dtheta_body(3)             dc(1)
    // stateLift (11 x 10) = [   I3     0       0                         0  ] p(3)
    //                      [    0    I3       0                         0  ] v(3)
    //                      [    0     0      -0.5*qv^T                  0  ] qw(1)
    //                      [    0     0       0.5*(qw*I3 + [qv]_x)      0  ] qv(3)
    //                      [    0     0       0                         1  ] c(1)
    // qv = [qx, qy, qz]^T and [qv]_x is the cross-product matrix.
    FixedMatrix<11, 10> stateLift = FixedMatrix<11, 10>::Zero();
    stateLift.block<6, 6>(0, 0).setIdentity();
    stateLift.block<1, 3>(6, 6) = -0.5 * q.tail<3>().transpose();
    Matrix3d cross;
    cross << 0, -q(3), q(2), q(3), 0, -q(1), -q(2), q(1), 0;
    stateLift.block<3, 3>(7, 6) = 0.5 * (q(0) * Matrix3d::Identity() + cross);
    stateLift(10, 9) = 1;

    const MatrixXd errorMeasurementJacobian = nominalJacobian * stateLift;
    if (!errorMeasurementJacobian.allFinite()) {
        return;
    }
    measurementJacobian = errorMeasurementJacobian;
}

#pragma endregion // Jacobian Mappings

#pragma region Predict Step

#pragma region RK4 Helpers

using IntervalSTM = FixedMatrix<10, 10>;
static_assert(std::is_same_v<numx_real_t, double>, "Build Astra and numx with NUMX_USE_DOUBLE");
static_assert(NUMX_MAX_ODE_DIM >= 130, "Build Astra and numx with NUMX_MAX_ODE_DIM >= 130");

// Step 2 starts the interval at the current state and identity STM so only this interval advances P.
static VectorXd initialPredictionValues(
    const VectorXd &state, const ExtendedKalmanFilter::NavigationModelInputs &inputs)
{
    // y[0..10] holds the state, y[11..110] the STM, and y[111..129] the inputs held fixed during RK4.
    VectorXd y(130);
    y.head<11>() = state;
    Map<IntervalSTM>(y.data() + 11).setIdentity();

    y[111] = state(2); // Initial altitude
    y[112] = (state.segment<3>(3) - inputs.windENU).stableNorm() / inputs.soundSpeed; // Initial Mach
    y[113] = inputs.mass;
    y[114] = inputs.thrust;
    y[115] = inputs.density;
    y[116] = inputs.densityGradient;
    y[117] = inputs.soundSpeed;
    y[118] = inputs.soundSpeedGradient;
    y[119] = inputs.bodyDragCoefficient;
    y[120] = inputs.bodyDragCoefficientMachSlope;
    y[121] = inputs.referenceArea;
    y[122] = inputs.airbrakeDragArea;
    y[123] = inputs.airbrakeDragAreaMachSlope;
    y.segment<3>(124) = inputs.windENU;
    y.segment<3>(127) = inputs.bodyRates;
    return y;
}

// Step 2 adjusts the initial atmosphere and drag values for the altitude and Mach at this solver stage.
static bool inputsAtState(const double *y, const VectorXd &state,
                          ExtendedKalmanFilter::NavigationModelInputs &inputs)
{
    const double altitudeChange = state(2) - y[111];
    inputs.mass = y[113];
    inputs.thrust = y[114];
    inputs.densityGradient = y[116];
    inputs.density = y[115] + inputs.densityGradient * altitudeChange;
    inputs.soundSpeedGradient = y[118];
    inputs.soundSpeed = y[117] + inputs.soundSpeedGradient * altitudeChange;
    if (!std::isfinite(inputs.soundSpeed) || inputs.soundSpeed <= 0) {
        return false;
    }
    inputs.windENU = Map<const Vector3d>(y + 124);
    inputs.bodyRates = Map<const Vector3d>(y + 127);
    const double mach = (state.segment<3>(3) - inputs.windENU).stableNorm() / inputs.soundSpeed;
    const double machChange = mach - y[112];
    inputs.referenceArea = y[121];
    inputs.bodyDragCoefficientMachSlope = y[120];
    inputs.bodyDragCoefficient = y[119] + y[120] * machChange;
    inputs.airbrakeDragAreaMachSlope = y[123];
    inputs.airbrakeDragArea = y[122] + y[123] * machChange;
    return std::isfinite(machChange);
}

// Step 2 supplies f(X) and A(X) Phi to numx at the same stage and stops the solve if either rate is invalid.
static numx_status_t predictionDerivative(double, const double *y, numx_size_t n, double *dy)
{
    if (n != 130) {
        return NUMX_ERR_INVALID_ARG;
    }
    VectorXd state = Map<const VectorXd>(y, 11);
    ExtendedKalmanFilter::NavigationModelInputs inputs;
    NavigationLinearization model;
    if (!normalizeNavigationState(state) || !inputsAtState(y, state, inputs) ||
        !linearizeNavigation(state, inputs, model)) {
        return NUMX_ERR_INVALID_ARG;
    }
    Map<VectorXd> rates(dy, 130);
    rates.head<11>() = navigationDynamics(state, inputs.bodyRates, model);
    Map<IntervalSTM> phiDot(dy + 11);
    phiDot.noalias() = navigationDynamicsJacobian(model, inputs) * Map<const IntervalSTM>(y + 11);
    rates.tail<19>().setZero(); // The reference values and model inputs stay constant during the step.
    return rates.allFinite() ? NUMX_OK : NUMX_ERR_INVALID_ARG;
}

#pragma endregion // RK4 Helpers

// Steps 2 and 3 propagate the state and STM before applying P_minus = F P_plus F_transpose + Q_k once.
void ExtendedKalmanFilter::Predict(double dt, const NavigationModelInputs &inputs)
{
    if (!initialized || stateSize != 11 || !std::isfinite(dt) || dt <= 0 ||
        X.size() != 11 || !isValidCovariance(P, 10) || !isValidCovariance(Q, 10) ||
        !std::isfinite(inputs.soundSpeed) || inputs.soundSpeed <= 0) {
        return;
    }
    VectorXd y = initialPredictionValues(X, inputs);
    if (!y.allFinite() ||
        numx_ode_rk4(predictionDerivative, 0.0, y.data(), 130, dt, 1, y.data()) != NUMX_OK) {
        return;
    }

    VectorXd predictedState = y.head<11>();
    MatrixXd transition = Map<const IntervalSTM>(y.data() + 11);
    if (!normalizeNavigationState(predictedState) || !transition.allFinite()) {
        return;
    }
    MatrixXd predictedCovariance = transition * P * transition.transpose() + Q;
    predictedCovariance = (0.5 * predictedCovariance
        + 0.5 * predictedCovariance.transpose()).eval();
    NavigationModelInputs endpointInputs;
    NavigationLinearization endpointModel;
    if (!isValidCovariance(predictedCovariance, 10) ||
        !inputsAtState(y.data(), predictedState, endpointInputs) ||
        !linearizeNavigation(predictedState, endpointInputs, endpointModel)) {
        return;
    }
    MatrixXd endpointDynamics = navigationDynamicsJacobian(endpointModel, endpointInputs);
    if (!endpointDynamics.allFinite()) {
        return;
    }
    X.swap(predictedState); //use .swap to avoid copy; internal pointers switch
    P.swap(predictedCovariance);
    F.swap(transition);
    A.swap(endpointDynamics);
}

#pragma endregion // Predict Step

#pragma region Update Step

// Step 5 injects the right-local attitude correction and computes its covariance-reset Jacobian to keep P consistent with the corrected quaternion.
static bool injectMeasurementCorrection(VectorXd &state,
                                        const FixedMatrix<10, 1> &error,
                                        Matrix3d &attitudeReset)
{
    if (state.size() != 11 || !state.allFinite() || !error.allFinite()) {
        return false;
    }
    const Vector3d angle = error.segment<3>(6);
    const double magnitude = angle.stableNorm();
    if (!std::isfinite(magnitude)) {
        return false;
    }
    Vector4d deltaQuaternion;
    if (magnitude < 1e-4) {
        const double squared = magnitude * magnitude;
        const double fourth = squared * squared;
        const double quaternionScale = 0.5 - squared / 48.0 + fourth / 3840.0;
        deltaQuaternion(0) = 1.0 - squared / 8.0 + fourth / 384.0;
        deltaQuaternion.tail<3>() = quaternionScale * angle;
        const Matrix3d cross = skew(angle);
        attitudeReset = Matrix3d::Identity()
            - (0.5 - squared / 24.0 + fourth / 720.0) * cross
            + (1.0 / 6.0 - squared / 120.0 + fourth / 5040.0) * cross * cross;
    } else {
        const Vector3d axis = angle / magnitude;
        deltaQuaternion(0) = std::cos(0.5 * magnitude);
        deltaQuaternion.tail<3>() = std::sin(0.5 * magnitude) * axis;
        const Matrix3d axisCross = skew(axis);
        attitudeReset = Matrix3d::Identity()
            - ((1.0 - std::cos(magnitude)) / magnitude) * axisCross
            + (1.0 - std::sin(magnitude) / magnitude) * axisCross * axisCross;
    }
    const Vector4d quaternion = state.segment<4>(6);
    Vector4d correctedQuaternion;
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
void ExtendedKalmanFilter::UpdateEKF(
    const VectorXd &z, const VectorXd &predictedMeasurement,
    const MatrixXd &measurementJacobian,
    const MatrixXd &measurementCovariance)
{
    const Index count = z.size();
    if (!initialized || stateSize != 11 || !isValidNavigationState(X) ||
        count <= 0 || predictedMeasurement.size() != count ||
        measurementJacobian.rows() != count || measurementJacobian.cols() != 10 ||
        !z.allFinite() || !predictedMeasurement.allFinite() ||
        !measurementJacobian.allFinite() || !isValidCovariance(P, 10) ||
        !isValidCovariance(measurementCovariance, count)) {
        return;
    }
    const MatrixXd priorCovariance = 0.5 * P + 0.5 * P.transpose();
    MatrixXd nextH = measurementJacobian;
    MatrixXd nextR = 0.5 * measurementCovariance
        + 0.5 * measurementCovariance.transpose();
    const VectorXd residual = z - predictedMeasurement;
    const MatrixXd projectedCovariance = nextH * priorCovariance;
    MatrixXd innovationCovariance = projectedCovariance * nextH.transpose() + nextR;
    if (!residual.allFinite() || !projectedCovariance.allFinite() ||
        !innovationCovariance.allFinite()) {
        return;
    }
    innovationCovariance = (0.5 * innovationCovariance
        + 0.5 * innovationCovariance.transpose()).eval();
    const LDLT<MatrixXd> innovationSolve(innovationCovariance);
    if (innovationSolve.info() != Success ||
        !innovationSolve.vectorD().allFinite() ||
        (innovationSolve.vectorD().array() <= 0).any()) {
        return;
    }
    MatrixXd nextK = innovationSolve.solve(projectedCovariance).transpose();
    if (innovationSolve.info() != Success || !nextK.allFinite()) {
        return;
    }
    const FixedMatrix<10, 1> error = nextK * residual;
    const FixedMatrix<10, 10> joseph =
        FixedMatrix<10, 10>::Identity() - nextK * nextH;
    MatrixXd nextP = joseph * priorCovariance * joseph.transpose()
        + nextK * nextR * nextK.transpose();
    VectorXd nextState = X;
    Matrix3d attitudeReset;
    if (!error.allFinite() || !joseph.allFinite() || !nextP.allFinite() ||
        !injectMeasurementCorrection(nextState, error, attitudeReset)) {
        return;
    }
    FixedMatrix<10, 10> reset = FixedMatrix<10, 10>::Identity();
    reset.block<3, 3>(6, 6) = attitudeReset;
    nextP = (reset * nextP * reset.transpose()).eval();
    nextP = (0.5 * nextP + 0.5 * nextP.transpose()).eval();
    if (!isValidCovariance(nextP, 10)) {
        return;
    }
    X.swap(nextState);
    P.swap(nextP);
    H.swap(nextH);
    K.swap(nextK);
    measurementSize = static_cast<int>(count);
}

// Step 4 predicts a linear nominal measurement and maps its Jacobian into right-local error coordinates before correction.
void ExtendedKalmanFilter::Update(
    const VectorXd &z, const MatrixXd &nominalObservationMatrix,
    const MatrixXd &measurementCovariance)
{
    if (!initialized || stateSize != 11 || X.size() != 11 ||
        nominalObservationMatrix.rows() <= 0 || nominalObservationMatrix.cols() != 11 ||
        nominalObservationMatrix.rows() != z.size() || !nominalObservationMatrix.allFinite()) {
        return;
    }
    const VectorXd predictedMeasurement = nominalObservationMatrix * X;
    MatrixXd measurementJacobian;
    ConvertNavigationMeasurementJacobian(nominalObservationMatrix, X, measurementJacobian);
    if (measurementJacobian.size() == 0) {
        return;
    }
    UpdateEKF(z, predictedMeasurement, measurementJacobian, measurementCovariance);
}

#pragma region Sensor Updates

// Steps 4 and 5 compare relative altitude with the current Up position to correct the estimate.
void ExtendedKalmanFilter::UpdateBarometer(double relativeAltitude, double variance)
{
    const bool useDefaultNoise = variance == 0.0;
    if (!initialized || X.size() != 11 ||
        (useDefaultNoise && (R.rows() != 6 || R.cols() != 6))) {
        return;
    }
    const VectorXd z = VectorXd::Constant(1, relativeAltitude);
    const MatrixXd noise = MatrixXd::Constant(1, 1, useDefaultNoise ? R(2, 2) : variance);
    UpdateEKF(z, X.segment<1>(2), BarometerJacobian(), noise);
}

// Steps 4 and 5 compare local GPS East and North with the current horizontal position to correct the estimate.
void ExtendedKalmanFilter::UpdateGPSHorizontal(
    const Vector2d &position, const Matrix2d &covariance)
{
    const bool useDefaultNoise = (covariance.array() == 0.0).all();
    if (!initialized || X.size() != 11 ||
        (useDefaultNoise && (R.rows() != 6 || R.cols() != 6))) {
        return;
    }
    const Matrix2d noise = useDefaultNoise ? R.topLeftCorner<2, 2>() : covariance;
    UpdateEKF(position, X.head<2>(), GPSHorizontalJacobian(), noise);
}

// Steps 4 and 5 compare measured and predicted body specific force to correct the physics-based estimate.
void ExtendedKalmanFilter::UpdateAccelerometer(
    const Vector3d &specificForce, const NavigationModelInputs &inputs,
    const Matrix3d &covariance)
{
    FixedMatrix<3, 10> jacobian;
    Vector3d prediction;
    const bool useDefaultNoise = (covariance.array() == 0.0).all();
    if (!initialized || (useDefaultNoise && (R.rows() != 6 || R.cols() != 6)) ||
        !accelerometerMeasurement(X, inputs, jacobian, prediction)) {
        return;
    }
    const Matrix3d noise = useDefaultNoise ? R.bottomRightCorner<3, 3>() : covariance;
    UpdateEKF(specificForce, prediction, jacobian, noise);
}

#pragma endregion // Sensor Updates

#pragma endregion // Update Step

#pragma region Measurement Noise

// Step 4 converts continuous white-noise intensity into covariance for a sensor reading averaged over its interval.
void ExtendedKalmanFilter::DiscretizeMeasurementNoise(
    const MatrixXd &continuousIntensity, double averagingInterval,
    MatrixXd &measurementCovariance)
{
    if (!std::isfinite(averagingInterval) || averagingInterval <= 0 ||
        continuousIntensity.rows() <= 0 ||
        !isValidCovariance(continuousIntensity, continuousIntensity.rows())) {
        return;
    }
    MatrixXd candidate = (0.5 * continuousIntensity
        + 0.5 * continuousIntensity.transpose()) / averagingInterval;
    if (!isValidCovariance(candidate, continuousIntensity.rows())) {
        return;
    }
    measurementCovariance.swap(candidate);
}

#pragma endregion // Measurement Noise

} // namespace astra
