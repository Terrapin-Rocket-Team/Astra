//Created by Divyansh Srivastava on 11/11/2026
#ifndef EXTENDED_KALMAN_FILTER_H
#define EXTENDED_KALMAN_FILTER_H
#include <ArduinoEigen.h>

#include <numx/numx_types.h>

namespace astra {

class ExtendedKalmanFilter {
public:
    /** Supply local physics values and signed table gradients for navigation Jacobians. */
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

    int measurementSize;
    int controlSize;
    int stateSize;

    ExtendedKalmanFilter(int measurementSize, int controlSize, int stateSize);
    virtual ~ExtendedKalmanFilter() = default;

    /**
     * Initialize the state, covariance, Jacobians, and noise covariances.
     * @param A_in Continuous-time dynamics Jacobian.
     * @param Q_in Continuous-time process-noise intensity Q_c.
     */
    void Init(Eigen::VectorXd &x_in, Eigen::MatrixXd &P_in, Eigen::MatrixXd &A_in,
              Eigen::MatrixXd &H_in, Eigen::MatrixXd &R_in, Eigen::MatrixXd &Q_in);

    /** Predict the state and state covariance using the process model. */
    void Predict();

    /**
     * Update the state using a linear measurement model.
     * @param z The new measurement.
     */
    void Update(const Eigen::VectorXd &z);

    /**
     * Update the state using a nonlinear measurement model.
     * @param z The new measurement.
     */
    void UpdateEKF(const Eigen::VectorXd &z);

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
    // Sized and initialized by the model; nominal and error-state sizes may differ.
    Eigen::VectorXd X; // Nominal state vector
    Eigen::MatrixXd P; // State-error covariance
    Eigen::MatrixXd Q; // Continuous-time process-noise intensity Q_c
    Eigen::MatrixXd R; // Measurement-noise covariance
    Eigen::MatrixXd A; // Continuous dynamics Jacobian in error coordinates
    Eigen::MatrixXd H; // Measurement Jacobian in error coordinates
    Eigen::MatrixXd L; // Process-noise mapping
    Eigen::MatrixXd M; // Measurement-noise mapping
    Eigen::MatrixXd K; // Kalman gain
};

} // namespace astra

#endif // EXTENDED_KALMAN_FILTER_H
