# Filters

Astra uses two filter layers:

- **Orientation**: `MahonyAHRS`
- **Position/Velocity**: `LinearKalmanFilter` (usually `DefaultKalmanFilter`)

`State` consumes both.

---

## LinearKalmanFilter

`LinearKalmanFilter` is an abstract base class. You override the matrix methods:

```cpp
class LinearKalmanFilter {
public:
    virtual void initialize() = 0;
    virtual Matrix getF(double dt) = 0;
    virtual Matrix getG(double dt) = 0;
    virtual Matrix getH() = 0;
    virtual Matrix getR() = 0;
    virtual Matrix getQ(double dt) = 0;

    void predict(double dt, Matrix control);
    void update(Matrix measurement);
    void update(Matrix z, Matrix H, Matrix R);
    void updateGPS(double px, double py, double gpsNoise = -1.0);
    void updateBaro(double pz, double baroNoise = -1.0);
    void updateGPSBaro(double px, double py, double pz,
                       double gpsNoise = -1.0, double baroNoise = -1.0);
};
```

---

## DefaultKalmanFilter

`DefaultKalmanFilter` is a 6‑state position/velocity filter:

```
[px, py, pz, vx, vy, vz]
```

It expects:

- **Control**: acceleration (ENU)
- **Measurements**: GPS horizontal position + baro altitude

```cpp
DefaultKalmanFilter kf(1.0, 5.0, 2.0);
MahonyAHRS ahrs;
State state(&kf, &ahrs);
```

---

## ExtendedKalmanFilter Jacobians

`ExtendedKalmanFilter` is an experimental scaffold. Compiled navigation Jacobian
evaluators, numeric Jacobian storage, and measurement-mapping helpers are
implemented. `Init()`, `Predict()`, `Update()`, and `UpdateEKF()` remain
declarations awaiting implementation; the scaffold is not connected to `State`
or `DefaultState`.

### Evaluate Navigation Jacobians

The derivative formulas live in ordinary compiled C++ functions. During flight,
the evaluators substitute the current nominal state and model inputs into those
formulas and save the numeric entries in the existing `A` and `H` fields. There
is no additional symbolic-Jacobian field, runtime symbolic engine, automatic
differentiation, or stored function pointer.

The navigation model uses nominal state `[p_ENU(3), v_ENU(3), q_wxyz(4), c]`
and error state `[dp_ENU(3), dv_ENU(3), dtheta_body(3), dc]`. Configure the
constructor with `stateSize = 11`; the dynamics Jacobian is 10-by-10. The
quaternion is a unit, scalar-first, body-to-ENU rotation. Attitude errors are
right-local: `q_true = q_est * Exp(dtheta_body)`.

The compiled physics assume thrust along **body +Z**, drag opposite air-relative
velocity, and a scalar correction `c` multiplying the body drag coefficient.
They account for the supplied altitude and Mach sensitivities. The evaluators
do not implement state propagation, an attitude-bias model, process-noise
selection, or a complete navigation filter.

Populate `ExtendedKalmanFilter::NavigationModelInputs` from your application's
current thrust/mass schedule, atmosphere model, drag tables, brake position,
wind estimate, and calibrated gyro readings:

| Input fields | Meaning |
| --- | --- |
| `mass`, `thrust` | Current mass in kg and thrust in N along body +Z. |
| `density`, `densityGradient` | Atmospheric density in kg/m³ and its derivative with respect to altitude Up. |
| `soundSpeed`, `soundSpeedGradient` | Sound speed in m/s and its derivative with respect to altitude Up. |
| `bodyDragCoefficient`, `bodyDragCoefficientMachSlope`, `referenceArea` | Body drag coefficient at the current Mach, its derivative with respect to Mach, and reference area in m². |
| `airbrakeDragArea`, `airbrakeDragAreaMachSlope` | Combined `C_D,ab * A_ab` in m² at the current brake position/Mach, and its derivative with respect to Mach. |
| `windENU`, `bodyRates` | ENU wind velocity in m/s and calibrated body angular rates in rad/s. |

The application supplies these evaluated inputs; the library provides no rocket
coefficients or lookup data. Zero altitude gradients and Mach slopes freeze
those dependencies in the local Jacobian. Even in that approximation, refresh
the atmosphere and coefficient values using the current state before each call.

```cpp
#include <Filters/ExtendedKalmanFilter.h>

using EKF = astra::ExtendedKalmanFilter;
EKF filter(3, 0, 11); // Three accelerometer measurements; 11 nominal components.

// The application supplies its current nominal state and evaluated model inputs.
void refreshJacobians(const Eigen::VectorXd& nominalState,
                      const EKF::NavigationModelInputs& inputs) {
    if (filter.EvaluateDynamicsJacobian(nominalState, inputs) != NUMX_OK) return;
    if (filter.EvaluateAccelerometerJacobian(nominalState, inputs) != NUMX_OK) return;

    const Eigen::MatrixXd& A = filter.GetDynamicsJacobian(); // 10 by 10
    const Eigen::MatrixXd& H = filter.GetMeasurementJacobian(); // 3 by 10
    // Use A in covariance prediction and H in accelerometer correction.
}
```

Call `EvaluateDynamicsJacobian()` at the current nominal state for each
prediction or covariance integration stage. Call
`EvaluateAccelerometerJacobian()` at the measurement-time predicted state before
an accelerometer correction. The example groups the calls only to show their
inputs and stored results; they need not share a sensor cadence.

`EvaluateAccelerometerJacobian()` evaluates the body-frame specific-force
measurement Jacobian. `EvaluateBarometerJacobian()` saves the fixed 1-by-10
relative-Up selector in `H`, and `EvaluateGPSHorizontalJacobian()` saves the
fixed 2-by-10 East/North selector. The constructor's `measurementSize` must
match the chosen sensor's row count: 3 for accelerometer, 1 for barometer, or
2 for horizontal GPS. Each evaluator updates the one stored `H` field.

The state-dependent evaluators require a finite 11-component nominal state with
a unit quaternion and finite model inputs. `mass` and `soundSpeed` must be
positive; density, reference area, body drag coefficient, and airbrake drag area
must be nonnegative. Altitude gradients and Mach slopes may have either sign.
Check for `NUMX_OK` before consuming
a new result; failures leave the last saved matrix unchanged.

### Stored Numeric Jacobians

For a custom model, derive its Jacobian formulas before building firmware and
evaluate them in ordinary C++ functions at the current state. Pass the resulting
matrices to `SetDynamicsJacobian(A)` and `SetMeasurementJacobian(H)`. These
optional setters copy the numeric entries into the same `A` and `H` fields used
by the built-in evaluators.
`GetDynamicsJacobian()` and `GetMeasurementJacobian()` return const references
to the stored matrices. The filter stores no function pointers or parameter
objects.

`A` must be a nonempty square matrix in error coordinates. `H` must have
`measurementSize` rows and a positive column count. When both are stored, their
error dimensions must agree: `H.cols() == A.rows()`. Both setters require a
positive constructor `stateSize`, reject nonfinite entries or invalid shapes,
and leave the last saved matrix unchanged on failure. The matrices start empty;
check for `NUMX_OK` before using a newly supplied result.

The constructor's `stateSize` describes the **nominal state**. Covariance and
Jacobian dimensions follow the **error state**, which can have fewer components:
navigation uses 11 nominal components and 10 error components. Dynamics formulas
must produce the continuous error-dynamics Jacobian in those coordinates.
Differentiating four independent quaternion entries does not produce the
required three-component attitude-error dynamics. Measurement formulas must
likewise produce `H` in error coordinates, either directly or by the conversion
described below.

### Derive Formulas Offline

For custom models, the optional host tool `tools/generate_ekf_jacobian.py`
separates symbolic derivation from numeric evaluation.
`derive_jacobian(model, state_symbols)`
computes symbolic derivatives with SymPy. `generate_jacobian_header(...)` emits
an ordinary named C++ function for evaluating the supplied symbolic matrix.
Symbolic algebra runs when regenerating the header; firmware evaluates the
compiled expressions using `double` values.

Install the development dependency from the repository root:

```sh
python -m pip install -r tools/requirements-jacobian.txt
```

Import both functions from `tools.generate_ekf_jacobian` in your model script.
Supply symbolic equations and their independent variables to `derive_jacobian`,
then pass the resulting matrix and numeric input symbols to
`generate_jacobian_header`. Write the returned header into your application's
source tree and compile it into firmware. For an error-coordinate model, derive
the error Jacobian and substitute zero error before generation. The generator's
numeric input count can differ from the resulting matrix's column count.

The generated function takes an input vector and a pre-sized output matrix. If
the model has parameters, it also takes a const reference to a struct containing
their `double` values. The Python `context_name` argument names this struct.
Models without parameters generate a function with only input and output
arguments. For example, generated dynamics and sensor functions can be called
directly before saving their results:

```cpp
// dynamicsJacobian and sensorJacobian are generated functions in your app.
// dynamicsInputs and sensorInputs hold their typed parameters.
// nominalState has 11 components.
Eigen::MatrixXd nextA(10, 10);
Eigen::MatrixXd nextH(1, 10);
if (dynamicsJacobian(nominalState, nextA, dynamicsInputs) != NUMX_OK) return;
if (filter.SetDynamicsJacobian(nextA) != NUMX_OK) return;
if (sensorJacobian(nominalState, nextH, sensorInputs) != NUMX_OK) return;
if (filter.SetMeasurementJacobian(nextH) != NUMX_OK) return;

const Eigen::MatrixXd& A = filter.GetDynamicsJacobian();
const Eigen::MatrixXd& H = filter.GetMeasurementJacobian();
```

This example assumes a filter configured for one measurement. Generated
functions validate input and output sizes, finite input and parameter values,
and finite results. They fill every entry, including zeros, without resizing
the output matrix. Only pass a successful result to a setter. Keep your working
matrices between updates if you want to reuse their allocations.

Update time, controls, atmosphere, and other parameter values before each call.
Treating a state-dependent lookup value as an independent constant omits its
state derivative; include the interpolation law or its derivative when that
sensitivity is required. Regenerate and rebuild when the equations change.
SymPy is a development dependency only; generated firmware needs no Python or
symbolic machinery. Supply the error-dynamics and sensor formulas for custom
models; the built-in evaluators above do not provide a full state propagator.

### Sensor Measurement Mappings

The navigation helpers use nominal state `[p_ENU(3), v_ENU(3), q_wxyz(4), c]`
and error state `[dp_ENU(3), dv_ENU(3), dtheta_body(3), dc]`. Attitude errors
are right-local: `q_true = q_est * Exp(dtheta_body)`. Their measurement
Jacobians have **10 columns**, matching the error covariance.

| Sensor data | Measurement mapping |
| --- | --- |
| Relative barometric altitude, metres | `EvaluateBarometerJacobian()` stores a 1-by-10 H selecting Up position (column 2). `BarometerJacobian()` returns the same selector without storing it. |
| GPS East/North position, metres | `EvaluateGPSHorizontalJacobian()` stores a 2-by-10 H selecting columns 0 and 1, matching current `State` fusion. `GPSHorizontalJacobian()` returns the same selector. Convert latitude/longitude first. |
| Body-frame accelerometer specific force | `EvaluateAccelerometerJacobian(nominalState, inputs)` evaluates and stores the 3-by-10 H for the supplied free-flight force model. It already uses error coordinates. |
| Body-frame gyro angular velocity | Prediction input; there is no gyro measurement selector for this state, which contains no angular-velocity state. |
| Magnetometer | Currently used by the optional Mahony path. A future direct EKF vector update needs a calibrated body-vector model and a navigation-frame magnetic-field reference. |

```cpp
auto H_baro = astra::ExtendedKalmanFilter::BarometerJacobian();
auto H_gps = astra::ExtendedKalmanFilter::GPSHorizontalJacobian();
```

For nonlinear sensor models, first evaluate their already derived Jacobian at
the current state. If that numeric matrix has **11 nominal columns**, call
`ConvertNavigationMeasurementJacobian(nominalJ, nominalState, H)` to map its four
quaternion columns onto three attitude-error columns. The static helper accepts
numeric values only and returns a matrix with the same row count and 10 columns.
The nominal quaternion must have unit length; invalid dimensions or nonfinite
values leave the output unchanged.

```cpp
Eigen::MatrixXd H;
if (astra::ExtendedKalmanFilter::ConvertNavigationMeasurementJacobian(
        nominalJ, nominalState, H) != NUMX_OK) return;
if (filter.SetMeasurementJacobian(H) != NUMX_OK) return;
```

Skip this conversion when the sensor function already returns `H` directly in
the 10 error coordinates.

This conversion is for measurement Jacobians; continuous error-dynamics
Jacobians require their own derivation. These helpers do not initialize or wire
the filter into `State`, enable new sensor fusion, or choose numerical Q/R values.

---

## MahonyAHRS

`MahonyAHRS` estimates orientation from accel + gyro (and optional mag).  
It outputs a quaternion and earth-frame acceleration.

```cpp
MahonyAHRS ahrs(0.1, 0.0005);
```

If magnetometer calibration is performed, yaw stabilization improves.

---

## Recommended Path

Most projects should start with:

```cpp
DefaultState state;
```

This wires `DefaultKalmanFilter` + `MahonyAHRS` automatically.

