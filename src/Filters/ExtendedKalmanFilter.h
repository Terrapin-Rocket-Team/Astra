//Created by Divyansh Srivastava on 11/11/2026
#ifndef EXTENDED_KALMAN_FILTER_H
#define EXTENDED_KALMAN_FILTER_H
#include <ArduinoEigen.h>
#include <algorithm>
#include <cmath>
#include <type_traits>

extern "C" {
#include <numx/ode.h>
}

namespace astra {

using Eigen::Matrix2d;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;

// Astra already has a Matrix class, so give fixed-size Eigen matrices a distinct name.
template <int Rows, int Cols>
using FixedMatrix = Eigen::Matrix<double, Rows, Cols>;

class ExtendedKalmanFilter {
public:
    /** Supply local physics values and signed table gradients for navigation dynamics and Jacobians. */
    struct NavigationModelInputs {
        double mass = 0;
        double thrust = 0;
        double density = 0;
        double densityGradient = 0;
        double soundSpeed = 0;
        double soundSpeedGradient = 0;
        double bodyDragCoefficient = 0;
        double bodyDragCoefficientMachSlope = 0;
        double referenceArea = 0;
        double airbrakeDragArea = 0;
        double airbrakeDragAreaMachSlope = 0;
        Vector3d windENU = Vector3d::Zero();
        Vector3d bodyRates = Vector3d::Zero();
    };

    int measurementSize;
    int controlSize;
    int stateSize;

    ExtendedKalmanFilter(int measurementSize, int controlSize, int stateSize);
    virtual ~ExtendedKalmanFilter() = default;

    // Invalid inputs leave the filter and output arguments unchanged.
    // Step 1 initializes the state and covariance using the filter's existing Q and R.
    void Init(const VectorXd &x_in, const MatrixXd &P_in);

    // Step 2 returns the nonlinear state derivative for integration, or an empty vector if the state or physics inputs are invalid.
    static VectorXd Dynamics(const VectorXd &state, const NavigationModelInputs &inputs);

    // Steps 2 and 3 advance the nonlinear state and STM with RK4 and add discrete Q once to the predicted covariance.
    void Predict(double dt, const NavigationModelInputs &inputs);

    // Steps 4 and 5 predict a linear measurement from the nominal state and correct its state and error covariance.
    void Update(const VectorXd &z,
                const MatrixXd &nominalObservationMatrix,
                const MatrixXd &measurementCovariance);

    // Steps 4 and 5 use a supplied nonlinear predicted measurement and error Jacobian to correct the nominal state and covariance.
    void UpdateEKF(const VectorXd &z,
                   const VectorXd &predictedMeasurement,
                   const MatrixXd &measurementJacobian,
                   const MatrixXd &measurementCovariance);

    // Step 4 evaluates the full H and prediction in GPS, barometer, accelerometer order for a joint correction.
    static void MeasurementJacobian(const VectorXd &state,
                                    const NavigationModelInputs &inputs,
                                    FixedMatrix<6, 10> &jacobian,
                                    FixedMatrix<6, 1> &prediction);

    // Steps 4 and 5 compare relative barometric altitude with predicted Up position to correct the navigation estimate.
    void UpdateBarometer(double relativeAltitude, double variance = 0.0);

    // Steps 4 and 5 compare local GPS East/North positions with the prediction to correct the navigation estimate.
    void UpdateGPSHorizontal(const Vector2d &position,
                             const Matrix2d &covariance = Matrix2d::Zero());

    // Steps 4 and 5 predict body specific force and its Jacobian so an accelerometer reading corrects the physics-based estimate.
    void UpdateAccelerometer(const Vector3d &specificForce,
                             const NavigationModelInputs &inputs,
                             const Matrix3d &covariance = Matrix3d::Zero());

    // Step 4 converts continuous white measurement-noise intensity into the covariance of a reading averaged over the supplied interval.
    static void DiscretizeMeasurementNoise(
        const MatrixXd &continuousIntensity, double averagingInterval,
        MatrixXd &measurementCovariance);

    // Returns the nominal state produced by step 1, step 2, or the latest step 5 correction.
    const VectorXd &GetState() const { return X; }

    // Returns the error covariance predicted in step 3 or corrected and reset in step 5.
    const MatrixXd &GetCovariance() const { return P; }

    // Returns the most recent interval STM F calculated in step 2 for discrete covariance prediction.
    const MatrixXd &GetStateTransitionMatrix() const { return F; }

    // Returns the discrete Q added once per prediction.
    const MatrixXd &GetDiscreteProcessCovariance() const { return Q; }

    /** Store a finite square dynamics Jacobian A; errors leave A unchanged. */
    void SetDynamicsJacobian(const MatrixXd &value);

    /** Store a finite measurementSize-by-errorSize H; errors leave H unchanged. */
    void SetMeasurementJacobian(const MatrixXd &value);

    /** Return the stored continuous error-dynamics Jacobian A. */
    const MatrixXd &GetDynamicsJacobian() const { return A; }

    /** Return the stored measurement Jacobian H in error coordinates. */
    const MatrixXd &GetMeasurementJacobian() const { return H; }

    /** Evaluate and save the 10-by-10 navigation error-dynamics Jacobian A. */
    void EvaluateDynamicsJacobian(const VectorXd &nominalState,
                                  const NavigationModelInputs &inputs);

    /** Evaluate and save the 3-by-10 body-frame specific-force Jacobian H. */
    void EvaluateAccelerometerJacobian(const VectorXd &nominalState,
                                       const NavigationModelInputs &inputs);

    /** Evaluate and save the barometer Jacobian selecting relative Up position. */
    void EvaluateBarometerJacobian();

    /** Evaluate and save the GPS Jacobian selecting East and North positions. */
    void EvaluateGPSHorizontalJacobian();

    /**
     * Mappings for the 11-component [p_ENU, v_ENU, q_wxyz, c] nominal state.
     * Error order: [dp_ENU(3), dv_ENU(3), dtheta_body(3), dc].
     * Use right-local attitude errors: q_true = q_est * Exp(dtheta_body).
     * These helpers do not resize or initialize the filter state/covariance.
     */
    /** Relative barometric altitude in metres: H selects the Up position error. */
    static FixedMatrix<1, 10> BarometerJacobian();

    /** Local GPS [East, North] position in metres, matching State's current use. */
    static FixedMatrix<2, 10> GPSHorizontalJacobian();

    /**
     * Convert a supplied sensor Jacobian with 11 nominal-state columns into H
     * with 10 right-local error columns; this does not differentiate a model.
     * nominalState's quaternion (indices 6..9, w first) must have unit length.
     * Writes a nominalJacobian.rows()-by-10 H and leaves it unchanged on failure.
     */
    static void ConvertNavigationMeasurementJacobian(
        const MatrixXd &nominalJacobian,
        const VectorXd &nominalState,
        MatrixXd &measurementJacobian);

protected:
    // Navigation has 11 nominal components and 10 right-local error components.
    VectorXd X; // Nominal state vector
    MatrixXd P; // State-error covariance

    // Q at 100 Hz (dt = 0.01 s), assuming 1 m/s^2 acceleration error per axis.
    MatrixXd Q = (FixedMatrix<10, 1>() <<
        2.5e-9, 2.5e-9, 2.5e-9,  // Position x, y, z (m^2)
        1.0e-4, 1.0e-4, 1.0e-4,  // Velocity x, y, z (m^2/s^2)
        0.0, 0.0, 0.0,           // Attitude x, y, z (rad^2), pending tuning
        0.0                       // Drag correction c, pending tuning
    ).finished().asDiagonal();

    // R per reading in the same order as the six measurement channels.
    MatrixXd R = (FixedMatrix<6, 1>() <<
        1.623, 1.623,            // GPS x, y (m^2)
        0.005613,                // Barometer z (m^2)
        10.82, 10.82, 10.82      // Accelerometer x, y, z (m^2/s^4)
    ).finished().asDiagonal();

    MatrixXd A; // Continuous dynamics Jacobian in error coordinates
    MatrixXd H; // Measurement Jacobian in error coordinates
    MatrixXd F; // Discrete error-state transition / interval STM
    MatrixXd K; // Kalman gain
    bool initialized = false;
};

} // namespace astra

#endif // EXTENDED_KALMAN_FILTER_H
