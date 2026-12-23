//Created by Divyansh Srivastava on 11/11/2026
#ifndef EXTENDED_KALMAN_FILTER_H
#define EXTENDED_KALMAN_FILTER_H
#include <ArduinoEigen.h>

#include <numx/numx_types.h>

namespace astra {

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
        Eigen::Vector3d windENU = Eigen::Vector3d::Zero();
        Eigen::Vector3d bodyRates = Eigen::Vector3d::Zero();
    };

    // Rows 0-1 are GPS East/North, row 2 is barometric Up, and rows 3-5 are body specific force.
    struct NavigationMeasurementModel {
        Eigen::Matrix<double, 6, 10> jacobian;
        Eigen::Matrix<double, 6, 1> prediction;
    };

    // Set only the flags for new readings at this timestamp, using the same row order for values and covariance.
    struct NavigationMeasurements {
        bool hasGPS = false;
        bool hasBarometer = false;
        bool hasAccelerometer = false;
        Eigen::Matrix<double, 6, 1> values = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
    };

    int measurementSize;
    int controlSize;
    int stateSize;

    ExtendedKalmanFilter(int measurementSize, int controlSize, int stateSize);
    virtual ~ExtendedKalmanFilter() = default;

    // Step 1 initializes the 11-component nominal state, 10-component error covariance, and continuous error-noise intensity before prediction.
    numx_status_t Init(const Eigen::VectorXd &x_in, const Eigen::MatrixXd &P_in,
                       const Eigen::MatrixXd &continuousErrorNoise);

    // Step 1 also accepts initial A/H and discrete measurement noise for callers that already have those matrices.
    numx_status_t Init(const Eigen::VectorXd &x_in, const Eigen::MatrixXd &P_in,
                       const Eigen::MatrixXd &A_in, const Eigen::MatrixXd &H_in,
                       const Eigen::MatrixXd &R_in, const Eigen::MatrixXd &Q_in);

    // Step 2 returns the nonlinear state derivative for integration, or an empty vector if the state or physics inputs are invalid.
    static Eigen::VectorXd Dynamics(const Eigen::VectorXd &state, const NavigationModelInputs &inputs);

    // Steps 2 and 3 advance the nonlinear state and STM with RK4, accumulate Q_d, and apply the discrete covariance prediction.
    numx_status_t Predict(double dt, const NavigationModelInputs &inputs);

    // Steps 4 and 5 predict a linear measurement from the nominal state and correct its state and error covariance.
    numx_status_t Update(const Eigen::VectorXd &z,
                         const Eigen::MatrixXd &nominalObservationMatrix,
                         const Eigen::MatrixXd &measurementCovariance);

    // Steps 4 and 5 use a supplied nonlinear predicted measurement and error Jacobian to correct the nominal state and covariance.
    numx_status_t UpdateEKF(const Eigen::VectorXd &z,
                            const Eigen::VectorXd &predictedMeasurement,
                            const Eigen::MatrixXd &measurementJacobian,
                            const Eigen::MatrixXd &measurementCovariance);

    // Step 4 evaluates the full 6-by-10 H and six predicted readings together at one nominal state.
    static numx_status_t MeasurementJacobian(const Eigen::VectorXd &state,
                                             const NavigationModelInputs &inputs,
                                             NavigationMeasurementModel &result);

    // Steps 4 and 5 select the fresh sensor rows and their covariance for a single correction at this timestamp.
    numx_status_t UpdateNavigation(const NavigationMeasurements &measurements,
                                   const NavigationModelInputs &inputs);

    // Steps 4 and 5 compare relative barometric altitude with predicted Up position to correct the navigation estimate.
    numx_status_t UpdateBarometer(double relativeAltitude, double variance);

    // Steps 4 and 5 compare local GPS East/North positions with the prediction to correct the navigation estimate.
    numx_status_t UpdateGPSHorizontal(const Eigen::Vector2d &position,
                                      const Eigen::Matrix2d &covariance);

    // Steps 4 and 5 predict body specific force and its Jacobian so an accelerometer reading corrects the physics-based estimate.
    numx_status_t UpdateAccelerometer(const Eigen::Vector3d &specificForce,
                                      const NavigationModelInputs &inputs,
                                      const Eigen::Matrix3d &covariance);

    // Step 4 converts continuous white measurement-noise intensity into the covariance of a reading averaged over the supplied interval.
    static numx_status_t DiscretizeMeasurementNoise(
        const Eigen::MatrixXd &continuousIntensity, double averagingInterval,
        Eigen::MatrixXd &measurementCovariance);

    // Returns the nominal state produced by step 1, step 2, or the latest step 5 correction.
    const Eigen::VectorXd &GetState() const { return X; }

    // Returns the error covariance predicted in step 3 or corrected and reset in step 5.
    const Eigen::MatrixXd &GetCovariance() const { return P; }

    // Returns the most recent interval STM F calculated in step 2 for discrete covariance prediction.
    const Eigen::MatrixXd &GetStateTransitionMatrix() const { return F; }

    // Returns the most recent interval process covariance Q_d added in step 3 rather than its continuous intensity.
    const Eigen::MatrixXd &GetDiscreteProcessCovariance() const { return Qd; }

    /** Store a finite square dynamics Jacobian A; errors leave A unchanged. */
    numx_status_t SetDynamicsJacobian(const Eigen::MatrixXd &value);

    /** Store a finite measurementSize-by-errorSize H; errors leave H unchanged. */
    numx_status_t SetMeasurementJacobian(const Eigen::MatrixXd &value);

    /** Return the stored continuous error-dynamics Jacobian A. */
    const Eigen::MatrixXd &GetDynamicsJacobian() const { return A; }

    /** Return the stored measurement Jacobian H in error coordinates. */
    const Eigen::MatrixXd &GetMeasurementJacobian() const { return H; }

    /** Evaluate and save the 10-by-10 navigation error-dynamics Jacobian A. */
    numx_status_t EvaluateDynamicsJacobian(const Eigen::VectorXd &nominalState,
                                          const NavigationModelInputs &inputs);

    /** Evaluate and save the 3-by-10 body-frame specific-force Jacobian H. */
    numx_status_t EvaluateAccelerometerJacobian(const Eigen::VectorXd &nominalState,
                                               const NavigationModelInputs &inputs);

    /** Evaluate and save the barometer Jacobian selecting relative Up position. */
    numx_status_t EvaluateBarometerJacobian();

    /** Evaluate and save the GPS Jacobian selecting East and North positions. */
    numx_status_t EvaluateGPSHorizontalJacobian();

    /**
     * Mappings for the 11-component [p_ENU, v_ENU, q_wxyz, c] nominal state.
     * Error order: [dp_ENU(3), dv_ENU(3), dtheta_body(3), dc].
     * Use right-local attitude errors: q_true = q_est * Exp(dtheta_body).
     * These helpers do not resize or initialize the filter state/covariance.
     */
    /** Relative barometric altitude in metres: H selects the Up position error. */
    static Eigen::Matrix<double, 1, 10> BarometerJacobian();

    /** Local GPS [East, North] position in metres, matching State's current use. */
    static Eigen::Matrix<double, 2, 10> GPSHorizontalJacobian();

    /**
     * Convert a supplied sensor Jacobian with 11 nominal-state columns into H
     * with 10 right-local error columns; this does not differentiate a model.
     * nominalState's quaternion (indices 6..9, w first) must have unit length.
     * Returns a nominalJacobian.rows()-by-10 H; H is unchanged on failure.
     */
    static numx_status_t ConvertNavigationMeasurementJacobian(
        const Eigen::MatrixXd &nominalJacobian,
        const Eigen::VectorXd &nominalState,
        Eigen::MatrixXd &measurementJacobian);

protected:
    // Navigation has 11 nominal components and 10 right-local error components.
    Eigen::VectorXd X; // Nominal state vector
    Eigen::MatrixXd P; // State-error covariance
    Eigen::MatrixXd Q; // Continuous error-noise intensity, already mapped as L Q_c L^T
    Eigen::MatrixXd R; // Discrete measurement-noise covariance of the latest update
    Eigen::MatrixXd A; // Continuous dynamics Jacobian in error coordinates
    Eigen::MatrixXd H; // Measurement Jacobian in error coordinates
    Eigen::MatrixXd F; // Discrete error-state transition / interval STM
    Eigen::MatrixXd Qd; // Process covariance accumulated over the latest interval
    Eigen::MatrixXd K; // Kalman gain
    bool initialized = false;
};

} // namespace astra

#endif // EXTENDED_KALMAN_FILTER_H
