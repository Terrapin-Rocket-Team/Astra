# Extended Kalman Filter

> **Reference frame.** We use a local East–North–Up (ENU) frame centered at
> the launch site. The positive $x$, $y$, and $z$ axes point east, north,
> and up, respectively. For our expected maximum flight time of about
> 10 minutes, we treat this frame as approximately inertial and neglect
> Earth's rotation.

# Proposal: Physics-Based Propagation Model for the Flight Kalman Filter

Oct 19, 2026 · @Jack

## 1. Summary

We propose replacing the filter's accelerometer-driven, constant-acceleration propagation with a physics-based model driven by thrust, drag, gravity, and the airbrake as a control input. Thrust comes from our own static fire data and drag from a Mach-dependent drag curve. The filter estimates one drag correction factor, $c$, that absorbs the difference between predicted and actual vehicle drag. The accelerometer moves from driving propagation, where its noise passes straight into the estimates, to measuring the non-gravitational forces, which makes $c$ observable early in coast.

The main payoff is better apogee prediction during coast. That is the quantity the airbrake controller acts on, so filter fidelity there translates directly into control performance.

Scope: navigation filter, all powered and coast phases from ignition through apogee.

## 2. Motivation: Limitations of the Current Model

The current filter drives propagation directly with accelerometer readings, holding each reading constant between updates. No physics model sits behind it, so accelerometer noise and vibration go straight into the velocity and position estimates, and those errors integrate over the flight. The constant-acceleration assumption is also weakest exactly where we need accuracy:

- **Drag scales with $v^2$ and $\rho(h)$.** During coast, deceleration changes continuously. Holding it constant makes the prediction lag reality, so the filter leans on measurement corrections.
- **Transonic $C_D$ changes.** Our vehicle passes through Mach 1, where $C_D$ can change sharply. A constant-acceleration model cannot anticipate this.
- **Airbrake actuation looks like a disturbance.** When the brake deploys, the filter sees an unexplained jump in deceleration and must re-converge through process noise. It cannot tell brake effect from model error.
- **Apogee extrapolation.** Predicting apogee means integrating the dynamics forward many seconds. A constant-acceleration prediction is not physically meaningful over that horizon; a drag model is.

## 3. Proposed Model

### 3.1 State Vector

| State | Symbol | Notes |
| --- | --- | --- |
| Position (local ENU) | $\mathbf p=[p_x,p_y,p_z]^\top$ | East, North, Up in metres |
| Velocity (local ENU) | $\mathbf v=[v_x,v_y,v_z]^\top$ | East, North, Up in m/s |
| Attitude | $q=[q_1,q_2,q_3,q_4]^\top$ | Scalar first, then the $x,y,z$ quaternion components. The covariance uses three attitude errors. |
| Drag correction factor | $c$ | Scalar, nominal 1.0, random walk |

Accelerometer bias $\mathbf b_a$ is a possible future addition to the 11-component state.

The attitude and velocity states we are already adding let drag act along the actual air-relative velocity vector instead of assuming vertical flight.

**Body-frame convention:** body **+Z** follows the rocket's longitudinal axis,
pointing from the motor toward the nose, and is the positive thrust direction.
Body X and Y are transverse axes completing a right-handed frame. Sensor mounting
transforms and body-frame gyro/accelerometer values must use this convention.
The quaternion rotates body-frame vectors into the navigation frame. In local
ENU, navigation +Z is Up; when the rocket is upright, body +Z points Up as well.
As the rocket tilts, its body axes rotate relative to ENU.

### 3.2 Inputs

| Input | Source |
| --- | --- |
| Thrust $T(t)$ | Static fire thrust curve of our motor, indexed by time since ignition detection (Get from static fire testing) |
| Mass $m(t)$ | Dry mass + propellant mass depleted in proportion to cumulative impulse from static fire |
| Airbrake deployment $\delta$ | Measured airbrake position (commanded position with an actuator lag model if feedback is unavailable). Depends on intra-rocket communication between the flight computer and the airbrake (see 3.2.1) |
| Body rates $\boldsymbol{\omega}$ | Gyro, for attitude propagation |
| Launch-day atmosphere | Pad pressure and temperature, anchoring the ISA model |

**Why gyro and magnetometer stay inputs:** A rotational dynamics model (moments of inertia, aerodynamic moments) is out of scope for this proposal, so there is no physics prediction of attitude to measure against. The gyro and magnetometer can therefore keep driving attitude as they do now. The accelerometer is deliberately not an input: it becomes a measurement against the translational physics model (see 3.5).

#### 3.2.1 Dependency: Intra-Rocket Communication with the Airbrake

Using airbrake deflection as a control input depends on intra-rocket communication between the flight computer running the filter and the airbrake. The filter needs the deflection value at its update rate, with known or timestamped latency, so the drag term reflects the brake's actual position at each propagation step. If the link drops, lags, or reports a stale position, the filter applies the wrong drag area and pushes the error into $c$ and the velocity estimate.

Requirements this places on the avionics:

- A defined message carrying airbrake deflection (measured position preferred) from the airbrake to the flight computer
- Update rate at or above the filter rate, with timestamps or bounded latency
- A fallback when the link is lost: hold the last known position and inflate velocity process noise, or revert to commanded position plus the actuator lag model

### 3.3 Translational Dynamics

Air-relative velocity and Mach number, with wind $\mathbf{w}$ (zero, or a launch-day estimate):

$$
\mathbf{v}_r = \mathbf{v} - \mathbf{w}, \qquad M = \frac{\|\mathbf{v}_r\|}{a(h)}
$$

Equations of motion:

$$
\begin{aligned}
\dot{\mathbf{p}} &= \mathbf{v} \\
\dot{\mathbf{v}} &= \mathbf{g} + \frac{T(t)}{m(t)}\,\hat{\mathbf{z}}_b - \frac{\rho(h)}{2\,m(t)}\,D\,\|\mathbf{v}_r\|\,\mathbf{v}_r \\
\dot{c} &= w_c
\end{aligned}
$$

$\hat{\mathbf{z}}_b$ is the unit vector along the rocket's positive body Z-axis,
expressed in the navigation frame. Rotate the body-frame unit vector through the
body-to-navigation rotation $R(q)$:

$$
\hat{\mathbf{z}}_b = R(q)\hat{\mathbf e}_z,
\qquad \hat{\mathbf e}_z = \begin{bmatrix}0 & 0 & 1\end{bmatrix}^{\top}.
$$

For the normalized, scalar-first Hamilton quaternion
$q=(q_w,q_x,q_y,q_z)$, this is the third column of $R(q)$:

$$
\hat{\mathbf{z}}_b =
\begin{bmatrix}
2(q_xq_z+q_wq_y) \\
2(q_yq_z-q_wq_x) \\
1-2(q_x^2+q_y^2)
\end{bmatrix}.
$$

The motor pushes along the airframe, which may point away from vertical or
from the velocity vector. Express $\mathbf{p}$, $\mathbf{v}$, $\mathbf{w}$,
and $\mathbf{g}$ in local ENU. Altitude is $h=h_{\mathrm{launch}}+p_z$.

The total drag area is:

$$
D = c \cdot C_{D,\text{body}}(M)\,A_{\text{ref}} + C_{D,\text{ab}}(M,\delta)\,A_{\text{ab}}(\delta)
$$

- $C_{D,\text{body}}(M)$: lookup table from RASAero/OpenRocket for the airbrake-retracted vehicle.
- $C_{D,\text{ab}} A_{\text{ab}}$: lookup table from our airbrake wind tunnel testing, vs. deployment (and Mach where data exists).
- $\rho(h)$, $a(h)$: ISA, offset to launch-day pad pressure and temperature.

**Why a correction factor instead of a raw ballistic coefficient:** $C_D$ varies strongly with Mach on our vehicle, especially through transonic. A single ballistic coefficient state would spend coast chasing that variation instead of converging. Scaling a known drag curve with $c$ keeps the physics in the table and leaves the filter to estimate only true model error (surface finish, build differences, sim error). $c$ effectively scales $1/\beta_{\text{body}}$, and drag is linear in it, which keeps the Jacobian well-conditioned.

**Why the airbrake is a separate input:** If the brake were folded into the same coefficient, every actuation would look like a sudden change in $c$. Treating deployment as a known input lets the filter anticipate the added drag and keeps $c$ steady through actuation.

### 3.4 Flight Phases

The same free-flight equations cover boost and coast; only the inputs change. Phase transitions use existing event detection (ignition, burnout). On the pad, launch support constrains position and velocity; hold them fixed until release rather than integrating the free-flight equations.

| Phase | Thrust | Mass | Airbrake | $c$ process noise |
| --- | --- | --- | --- | --- |
| Pad | 0 | $m_0$ | Retracted | 0 (frozen) |
| Boost | Static fire curve | Depleting | Retracted | Low or frozen (see 3.6) |
| Coast | 0 | $m_{\text{dry}}$ | Active, $\delta$ input | Nominal |
| Apogee onward | Out of scope |  |  |  |

### 3.5 Measurement Models

**Accelerometer (specific force, body frame).** An accelerometer measures non-gravitational forces only:

$$
\mathbf{f}_{\text{meas}} = R(q)^{\top} \left[ \frac{T(t)}{m(t)}\,\hat{\mathbf{z}}_b - \frac{\rho}{2m}\,D\,\|\mathbf{v}_r\|\,\mathbf{v}_r \right] + \mathbf{b}_a + \mathbf{n}_a
$$

During coast this is a direct measurement of drag, so it gives direct information about $c$. This is the key structural change: the accelerometer stops driving propagation and starts correcting the physics model.

The bias term $\mathbf{b}_a$ is optional and prospective, matching its status in 3.1. If the bias state is not carried, drop $\mathbf{b}_a$ from this equation and absorb any residual bias into the accelerometer measurement noise $\mathbf{n}_a$.

**Barometer:**

$$
h_{\text{meas}} = h + n_h
$$

Static port pressure errors through transonic flight are not modeled. The
proposal calls for the application to skip barometer updates in a transonic
window (Mach bounds TBD), using prediction and accelerometer corrections during
that interval and resuming barometer updates afterward. `UpdateBarometer()`
itself does not apply this gating.

**GPS** (if used): unchanged from the current filter.

### 3.6 Thrust Uncertainty

Static fire data defines the nominal thrust curve, but flight motors vary (grain temperature, casting variation). During boost:

- Set velocity process noise from the motor-to-motor spread seen across our static fires.
- Keep $c$ frozen or very low noise. Thrust uncertainty dominates drag in this phase, so a free $c$ would absorb thrust error instead of drag error.
- Optional later extension: a thrust scale factor state, if static fire repeatability shows it is worth it.

## 4. EKF Implementation

The model is nonlinear, so the filter becomes an EKF (a UKF is an option if hand-derived Jacobians become a burden).

**State propagation** uses the rate function
`ExtendedKalmanFilter::Dynamics(state, inputs)`, which returns
$\dot{x}=[\mathbf v,\mathbf a,\dot q,0]$ at one instant.
`Predict(dt, inputs)` integrates those same equations with RK4 over an
explicit positive interval in seconds. It is
implemented as a discrete interval predictor, separate from `State` and
`DefaultState`; applications must call it directly.

**Covariance propagation:** the implemented predictor integrates the interval
STM and accumulated process covariance alongside the nominal state:

$$
\begin{aligned}
\dot\Phi &= A\Phi, & \Phi(t_k)&=I, \\
\dot Q_d &= A Q_d+Q_d A^\top+Q_{c,\mathrm{effective}}, & Q_d(t_k)&=0, \\
F_k &= \Phi(t_{k+1}), & P_{k+1}^-&=F_kP_k^+F_k^\top+Q_{d,k}.
\end{aligned}
$$

`Init(x0, P0, effectiveQc)` takes the 11-component nominal state, a 10-by-10
error covariance, and continuous intensity already mapped into error coordinates
($Q_{c,\mathrm{effective}}=LQ_cL^\top$). The six-matrix legacy `Init` overload
uses the same convention. Prediction applies the discrete covariance equation
once. `GetDynamicsJacobian()` returns the endpoint `A`.
`GetStateTransitionMatrix()` returns the interval `F` and
`GetDiscreteProcessCovariance()` returns the accumulated noise.

The continuous error Jacobian $A$ varies along the nominal trajectory.
For sufficiently small intervals,
$\Phi_k \approx I + A(t_k)\Delta t$ is a first-order alternative, not the
implemented STM integration. The drag-related blocks below hold wind fixed and
ignore the Mach dependence of both drag coefficients during differentiation;
optional supplied slopes add those dependencies in the implementation. These
blocks apply when $\|\mathbf{v}_r\| > 0$:

$$
\begin{aligned}
\mathbf{a}_{\mathrm{drag}} &= -\frac{\rho D}{2m}\|\mathbf{v}_r\|\,\mathbf{v}_r \\
\frac{\partial \mathbf{a}_{\mathrm{drag}}}{\partial \mathbf{v}} &= -\frac{\rho D}{2m}\left(\|\mathbf{v}_r\|\,I + \frac{\mathbf{v}_r\mathbf{v}_r^{\top}}{\|\mathbf{v}_r\|}\right) \\
\frac{\partial \mathbf{a}_{\mathrm{drag}}}{\partial h} &= -\frac{D}{2m}\frac{d\rho}{dh}\|\mathbf{v}_r\|\,\mathbf{v}_r \\
\frac{\partial \mathbf{a}_{\mathrm{drag}}}{\partial c} &= -\frac{\rho}{2m}\,C_{D,\text{body}}(M)\,A_{\text{ref}}\,\|\mathbf{v}_r\|\,\mathbf{v}_r
\end{aligned}
$$

At zero air-relative speed, set $\mathbf{a}_{\mathrm{drag}}$ and the displayed drag Jacobian blocks to zero using their continuous limits, rather than dividing by $\|\mathbf{v}_r\| = 0$.

Attitude blocks must use the same three-component attitude-error coordinates as the covariance, including the thrust term's dependence on attitude through $\hat{\mathbf{z}}_b$ during boost.

**Derive once, evaluate during flight:** derive the Jacobian expressions before
building firmware, then keep their formulas in ordinary compiled functions.
`EvaluateDynamicsJacobian(nominalState, inputs)` now evaluates this proposal's
continuous dynamics Jacobian and saves the numeric 10-by-10 `A`.
`MeasurementJacobian(nominalState, inputs, model)` fills
`NavigationMeasurementModel::jacobian` with the combined 6-by-10 matrix and
`prediction` with the six predicted readings at the same state.
`EvaluateAccelerometerJacobian(nominalState, inputs)` saves the last three
rows of that matrix in `H`. The nominal input has
11 components `[p_x, p_y, p_z, v_x, v_y, v_z, q_1, q_2, q_3, q_4, c]`.
The matrices use 10 right-local error coordinates
`[dp_x, dp_y, dp_z, dv_x, dv_y, dv_z, dtheta_x, dtheta_y, dtheta_z, dc]`.
The three attitude errors use body axes. The dynamics formulas include
thrust's attitude coupling and the gyro-driven attitude-error dynamics.

Pass current values in `NavigationModelInputs`: mass, thrust, density and its
altitude gradient, sound speed and its altitude gradient, body drag coefficient
and its Mach slope, reference area, combined airbrake drag area and its Mach
slope, wind in ENU, and body gyro rates. Lookup values and gradients must be
evaluated at the current estimated altitude/Mach and airbrake setting. Controls
and wind are held fixed while differentiating, and gravity is constant.
Within a prediction call, mass, thrust, wind, and gyro rates remain fixed;
atmosphere and drag values at RK4 stages are reconstructed locally from the
starting state's values, altitude gradients, and Mach slopes. Refresh the full
input values from your tables at each small prediction step. There is no new
lookup callback inside the predictor.

The accelerometer model simplifies to $(T/m)\hat{\mathbf e}_z+R(q)^\top\mathbf{a}_{\mathrm{drag}}$:
thrust cancels out of its attitude derivative in body coordinates. Its `H`
therefore uses rotated drag derivatives and the right-local attitude sensitivity
of that rotated drag. The fixed `EvaluateBarometerJacobian()` and
`EvaluateGPSHorizontalJacobian()` wrappers save their corresponding `H` mappings.
These single-sensor evaluators require active `measurementSize` to match the
selected sensor's row count. The correction wrappers below handle changing
sensor dimensions on the same filter instance.

Call the evaluators again as state or inputs change, then read the saved matrices
through `GetDynamicsJacobian()` and `GetMeasurementJacobian()`. Numeric setters
remain available for other models. No function pointers or symbolic expressions
are stored onboard; check each returned status because invalid input leaves the
last saved matrix intact. The predictor and correction wrappers perform their
required evaluations internally.

**Measurement correction (implemented):**
`UpdateEKF(z, predictedMeasurement, H_error, Rd)` accepts $h(\hat x^-)$ and its
10-column error Jacobian evaluated at the same current nominal state.
`Update(z, C_nominal, Rd)` handles a linear measurement of the 11 nominal
components and converts its Jacobian into error coordinates. Correction solves
the innovation system with LDLT, applies Joseph-form covariance correction,
injects the right-local attitude correction by quaternion multiplication, and
normalizes the quaternion. It then transforms the full covariance with the
right SO(3) reset Jacobian.

`UpdateNavigation(measurements, inputs)` corrects the estimate once using
the sensors with fresh readings at the same timestamp. Supply
`NavigationMeasurements::values` and `covariance` in GPS East/North,
barometer Up, body specific force X/Y/Z order. Set `hasGPS`, `hasBarometer`
and `hasAccelerometer` for the available sensors. Position-only corrections
use the fixed first three rows without evaluating the drag model.

`UpdateBarometer(relativeAltitude, variance)`,
`UpdateGPSHorizontal(localEN, covariance2x2)`, and
`UpdateAccelerometer(specificForceBody, inputs, covariance3x3)` each call
`UpdateNavigation` with one sensor selected. A successful update stores
the selected rows in `H` and sets `measurementSize` and `R` accordingly.
Supply accelerometer model inputs at the current predicted/corrected state.
Invalid inputs and unsuccessful calculations return a status without committing
the candidate state and covariance. `GetState()` and `GetCovariance()` expose
the saved estimates.

`Rd` is the covariance of an individual sensor reading. If that reading is an
average of continuous white noise with intensity $V$, the optional
`DiscretizeMeasurementNoise(V, averagingInterval, Rd)` helper computes
$R_d=V/\Delta t_{\mathrm{average}}$. Use the actual averaging window; an existing
per-sample covariance is passed directly and is not divided by prediction `dt`.
The implementation does not add bias states, magnetometer fusion, pad constraints,
transonic gating, or automatic integration with `State`.

`tools/generate_ekf_jacobian.py` provides offline symbolic derivation with SymPy
from supplied model equations. It does not implement the full rocket dynamics or
derive the quaternion error dynamics. See the
[filter guide](../../docs/docs/user-guide/ifaces/filters.md#stored-numeric-jacobians)
for the calculation, storage, and generation workflow.

**Optional Mach sensitivity:** the compiled evaluators include the supplied body
drag-coefficient and airbrake drag-area Mach slopes, including the altitude
dependence of Mach through $a(h)$. Zero Mach slopes reproduce the frozen-drag-table
approximation above; nonzero values include those derivative paths.

**Apogee prediction:** forward-integrate the same dynamics from the current estimate (with the planned brake schedule) to zero vertical velocity. The controller can use this directly (if it has access, we could run this same filter on their computer too).

## 5. Observability and Tuning

- $c$ is observable when drag is significant, meaning high velocity in early coast. That is exactly when apogee prediction matters most. Near apogee $c$ becomes unobservable and holds its value, which is harmless.
- Initialize $c = 1.0$ with a prior standard deviation reflecting confidence in the drag curve (starting point: 10–20%).
- $c$ and airbrake-model error are only separable while the brake is moving. We estimate one factor for now and treat brake-table error as measurement/process noise.
- Process noise on $c$ stays small, since vehicle drag characteristics should not change during flight.

## 6. Data Required

| Item | Source | Status |
| --- | --- | --- |
| Body $C_D$ vs. Mach | RASAero / OpenRocket | TBD |
| Airbrake $C_D A$ vs. deployment | Team wind tunnel testing | Exists; confirm Mach range covered |
| Thrust curve(s) | Static fire data | Exists; pull and format |
| Propellant mass, dry mass, $A_{\text{ref}}$ | Vehicle mass budget | TBD |
| Airbrake position feedback | Avionics | Confirm availability |
| Airbrake ↔ flight computer communication link | Avionics | Define message, rate, latency, and dropout behavior |

## 7. Validation Plan

1. **Simulation with truth.** Generate trajectories from OpenRocket/RASAero, add sensor noise matching our hardware, and perturb the true drag (e.g. $C_D \times 1.15$) and thrust (static fire spread).
   1. We could also try to make our own sim (GNC sub team plug)
2. **Head-to-head.** Run the current constant-acceleration filter and the proposed EKF on identical data. Metrics:
   - Apogee prediction error vs. time-to-apogee
   - Velocity and altitude RMSE by phase
   - Convergence time of $c$
   - Filter consistency (NEES / NIS)
3. **Airbrake scenarios.** Repeat with scripted brake deployments to confirm $c$ stays steady through actuation.
4. **Flight log replay.** Run both filters on previous flight data and compare against recorded apogee.
5. **Hardware-in-the-loop.** Confirm the EKF meets loop timing on the flight computer.

## 8. Risks

| Risk | Mitigation |
| --- | --- |
| Drag table wrong in transonic | $c$ absorbs scale error; baro ignored through transonic; validate in sim with perturbed tables |
| Airbrake data outside tested Mach range | Inflate uncertainty or restrict deployment envelope (see Section 6) |
| Flight motor differs from static fire | Velocity process noise from static fire spread; $c$ frozen during boost |
| Loss or delay of airbrake deflection data over the intra-rocket link | Timestamped messages; hold last value and inflate process noise on dropout; fall back to commanded position with lag model |
| Wind / angle of attack | Air-relative velocity; small-AoA assumption stated; normal force can be added later |
| Computational load | Low state dimension; table lookups are cheap; fall back to fixed-gain or reduced-order if needed |
| Jacobian errors | Unit test Jacobians against finite differences |

## 9. Implementation Plan

The core prediction and correction loop is implemented. The following simulation,
tuning, replay, and hardware work remains a validation plan.

1. Build lookup tables (body $C_D$, airbrake $C_D A$, thrust, mass) and the ISA model.
2. Validate the implemented nonlinear propagation against OpenRocket with zero noise.
3. Validate covariance propagation and measurement models, including Jacobian comparisons against finite differences.
4. Run the simulation comparison (Section 7, steps 1–3) and tune.
5. Replay flight logs.
6. Port to flight software and run HIL.

## 10. References

- Team airbrake wind tunnel test report — TBD
- Team static fire data — TBD

# EKF Study Notes and Pseudocode

The continuous equations describe how the rocket moves. For each discrete
prediction step, `Predict` integrates those equations, the STM, and the
process noise over the interval, then updates the error covariance once.

## 1. LTI vs. LTV Systems

A **linear time-invariant (LTI)** system has a constant dynamics matrix $A$, while a **linear time-varying (LTV)** system has a matrix $A(t)$ that can change with time. Both describe linear dynamics, but an LTV model can describe changing behavior along a trajectory. For an LTI system, the state transition matrix (STM) is $\Phi(t,t_0)=e^{A(t-t_0)}$. For a general LTV system, we instead solve a matrix differential equation to find the STM.

$$
\dot{x}=A(t)x+B(t)u
$$

## 2. State Transition Matrix (STM)

The **STM** maps the state of a homogeneous linear system, or a small state error in a linearized system, from one time to another. For an LTV system, its differential equation is $\dot\Phi(t,t_k)=A(t)\Phi(t,t_k)$, with initial condition $\Phi(t_k,t_k)=I$. We integrate this equation over the prediction interval $[t_k,t_{k+1}]$ to obtain a new $\Phi_k$ for that interval. The STM is **not the derivative of $A$**: its derivative is $A(t)\Phi$, and for small timesteps we can approximate $\Phi_k\approx I+A(t_k)\Delta t$.

$$
\boxed{
\begin{aligned}
\dot\Phi(t,t_k) &= A(t)\Phi(t,t_k), \\
\Phi(t_k,t_k) &= I, \\
\Phi_k &= \Phi(t_{k+1},t_k).
\end{aligned}
}
$$

## 3. Nonlinear Dynamics, the Jacobian, and the Nominal Trajectory

The nonlinear model $\dot X=f(X,u,t)$ gives the rate of change of each
state component. Evaluating it along the current estimate traces the
nominal trajectory $\hat X(t)$. The Jacobian $A(t)$ describes how small
errors evolve along that trajectory. For additive state errors this gives

$$
A(t)=\left.\frac{\partial f}{\partial X}\right|_{\hat X(t),\,u(t)}.
$$

The rocket uses three local attitude errors for its four quaternion
components. The problem setup below explains why its $A$ has 10 rows.

## 4. Nominal Trajectory: Linearized KF vs. EKF

A traditional **linearized Kalman filter** can linearize a nonlinear model around a separately known nominal trajectory. The **EKF** instead uses its own current corrected state estimate as the starting point for the next predicted trajectory. It propagates that estimate using nonlinear physics, evaluates Jacobians along the prediction, and corrects the result when measurements arrive. Ordinary Kalman filters also reuse previous estimates; the special feature of the EKF is **relinearizing around its evolving estimate**.

$$
\hat x_k^+ \xrightarrow{\text{nonlinear prediction}} \hat x_{k+1}^- \xrightarrow{\text{measurement correction}} \hat x_{k+1}^+
$$

## 5. The Three Covariance Matrices: $P$, $Q$, and $R$

**$P$** is the covariance of state-estimation errors, **$Q$** describes process disturbances and uncertainty in the dynamics, and **$R$** describes measurement noise from sensors. A covariance matrix has variances on its diagonal and covariances between different error components off the diagonal. For uncorrelated sensor measurement errors, $R$ is diagonal; correlated errors give nonzero off-diagonal values, which can be estimated from synchronized measurement-error data. In continuous-time dynamics, the process noise is described by a continuous-time covariance **intensity** $Q_c$, which must be accumulated over an interval to obtain discrete process covariance $Q_{d,k}$.

$Q_c(t)$ is treated as a known input to covariance propagation. It may be constant or scheduled by flight phase and is chosen from modeling assumptions, test data, and tuning rather than calculated from a Jacobian. `Init` receives the intensity mapped into the filter's error coordinates.

## 6. How the STM Relates to $P$, $Q$, and $R$

In the EKF, the STM is **primarily used for propagating $P$** and, when discretizing continuous process noise, for calculating $Q_{d,k}$. The state covariance propagates as $P^-_{k+1}=\Phi_kP_k^+\Phi_k^T+Q_{d,k}$, where $Q_{d,k}$ represents disturbances accumulated over that interval. The same STM also maps small state deviations, but **we do not propagate the sensor noise covariance $R$ using the STM**.

$$
\boxed{P^-_{k+1}=\Phi_kP_k^+\Phi_k^T+Q_{d,k}}
$$

$$
Q_{d,k}=\int_{t_k}^{t_{k+1}}\Phi(t_{k+1},\tau)L(\tau)Q_c(\tau)L(\tau)^T\Phi(t_{k+1},\tau)^T\,d\tau
$$

## 7. The Four System and Noise Jacobians: $A$, $L$, $C$, $M$

**$A=\partial f/\partial x$** tells us how the states affect the dynamics, and **$L=\partial f/\partial w$** tells us how process noise enters those dynamics. **$C=\partial h/\partial x$** describes how states affect predicted sensor readings (often called $H$), while **$M=\partial h/\partial v$** describes how measurement noise enters those readings. These roles also exist in linear Kalman filters; when process and measurement noise are directly additive with matching dimensions, **$L=I$ and $M=I$**, but that must be verified from the model rather than assumed.

$$
\dot x=f(x,u,w,t),\qquad y_k=h_k(x_k,v_k)
$$

## 8. From Continuous Motion to Discrete Measurements

The sensors sample the rocket at discrete times. Integrate the motion
between timestamps and evaluate the measurement function at the time of
the reading. The residual is the difference between the observed and
predicted readings in the sensor's own units.

$$
\boxed{r_k=y_k-h_k(\hat X_k^-,u_k,t_k)}
$$

## 9. Discrete Measurement Correction

The filter weighs the residual using the predicted uncertainty and the
sensor's noise covariance. For additive measurement noise, the code calls
the measurement Jacobian $H_k$ and uses the per-reading covariance $R_k$.

$$
S_k=H_kP_k^-H_k^\top+R_k,\qquad
K_k=P_k^-H_k^\top S_k^{-1},\qquad
\widehat{\delta x}_k=K_kr_k.
$$

The estimated error corrects the nominal state. The corrected state and
covariance become the starting point for the next prediction.

---

## EKF Pseudocode

### Problem setup — define the continuous-time model

**State and inputs.** The EKF stores the 11 nominal state components in this order.

$$
X(t)=
\begin{bmatrix}
p_x \\ p_y \\ p_z \\
v_x \\ v_y \\ v_z \\
q_1 \\ q_2 \\ q_3 \\ q_4 \\
c
\end{bmatrix}
\quad
\begin{array}{l}
\text{East position} \\
\text{North position} \\
\text{Up position} \\
\text{East velocity} \\
\text{North velocity} \\
\text{Up velocity} \\
\text{Quaternion scalar } (q_w) \\
\text{Quaternion } x \text{ component } (q_x) \\
\text{Quaternion } y \text{ component } (q_y) \\
\text{Quaternion } z \text{ component } (q_z) \\
\text{Body drag correction factor}
\end{array}
$$

The unit quaternion $q$ rotates body vectors into ENU. The rotation
equations use $(q_w,q_x,q_y,q_z)=(q_1,q_2,q_3,q_4)$.

The inputs $u(t)$ supply mass $m$, thrust $T$, body gyro rates
$\boldsymbol\omega$, wind $\mathbf w$, and the current atmosphere and drag
table values. Body $+Z$ points toward the nose.

**Dynamics vector $f$.** First compute air-relative velocity, effective drag
area, and drag acceleration using the current state and inputs.

$$
\begin{aligned}
\mathbf v_r &= \mathbf v-\mathbf w, \qquad
D = c\,C_{D,\mathrm{body}} A_{\mathrm{ref}} + C_{D,\mathrm{ab}} A_{\mathrm{ab}}, \\
\mathbf{a}_{\mathrm{drag}} &= -\frac{\rho D}{2m}\|\mathbf v_r\|\,\mathbf v_r.
\end{aligned}
$$

**Quaternion dynamics (entries 7–10 of $f$).** The gyro supplies the
calibrated angular rates $\boldsymbol\omega=[\omega_x,\omega_y,\omega_z]^\top$
about the rocket's body axes in rad/s. If starting with raw readings, subtract
the gyro bias once before passing the rates to the filter. The current state
does not estimate gyro bias.

For our scalar-first, body-to-ENU quaternion, the Hamilton product
$q\otimes(0,\boldsymbol\omega)$ gives the following rate equation.

$$
\dot q = \frac12 \Omega(\boldsymbol\omega)q
= \frac12
\begin{bmatrix}
0 & -\omega_x & -\omega_y & -\omega_z \\
\omega_x & 0 & \omega_z & -\omega_y \\
\omega_y & -\omega_z & 0 & \omega_x \\
\omega_z & \omega_y & -\omega_x & 0
\end{bmatrix}
\begin{bmatrix}q_1\\q_2\\q_3\\q_4\end{bmatrix}.
$$

Expanding the four rows gives the derivatives used by RK4.

$$
\begin{aligned}
\dot q_1 &= \tfrac12(-q_2\omega_x-q_3\omega_y-q_4\omega_z),\\
\dot q_2 &= \tfrac12( q_1\omega_x+q_3\omega_z-q_4\omega_y),\\
\dot q_3 &= \tfrac12( q_1\omega_y+q_4\omega_x-q_2\omega_z),\\
\dot q_4 &= \tfrac12( q_1\omega_z+q_2\omega_y-q_3\omega_x).
\end{aligned}
$$

The predictor normalizes the quaternion at each RK4 stage and at the end
of the step. The updated attitude determines the thrust direction
$R(q)\hat{\mathbf e}_z$ in ENU.

**Drag correction (entry 11 of $f$).** The nominal $c$ stays constant
during prediction. Process noise lets its uncertainty grow.

The function `Dynamics(X, inputs)` returns the instantaneous rates that RK4
integrates. With $\hat{\mathbf e}_z=[0,0,1]^\top$ and $\mathbf g=[0,0,-9.81]^\top$,
the nominal equations of motion are

$$
\boxed{
\dot X(t) = f(X(t),u(t),t) =
\begin{bmatrix}
\dot{\mathbf p} \\ \dot{\mathbf v} \\ \dot q \\ \dot c
\end{bmatrix}
=
\begin{bmatrix}
\mathbf v \\
\mathbf g + \frac{T}{m}R(q)\hat{\mathbf e}_z + \mathbf{a}_{\mathrm{drag}} \\
\frac12 q\otimes(0,\boldsymbol\omega) \\
0
\end{bmatrix}}
$$

**Measurement vector $\mathbf h$.** The measurement function returns a
$6\times1$ column vector of ideal sensor readings. Write $(x,y,z)=(p_x,p_y,p_z)$
for ENU position relative to launch and
$\tilde{\mathbf a}_{\mathrm{drag}}=R(q)^\top\mathbf a_{\mathrm{drag}}$
for drag acceleration in the body frame.

$$
\boxed{
\mathbf h(X(t),u(t),t)=
\begin{bmatrix}
\mathbf h_{\mathrm{GPS}}\\
h_{\mathrm{baro}}\\
\mathbf h_{\mathrm{accel}}
\end{bmatrix}
=
\begin{bmatrix}
x\\
y\\
z\\
\frac{T}{m}\hat{\mathbf e}_z+R(q)^\top\mathbf a_{\mathrm{drag}}
\end{bmatrix}
=
\begin{bmatrix}
x \\
y \\
z \\
\tilde a_{\mathrm{drag},x} \\
\tilde a_{\mathrm{drag},y} \\
\tilde a_{\mathrm{drag},z}+T/m
\end{bmatrix}}
$$

At time $t_k$, the EKF predicts $\hat{\mathbf Y}_k=\mathbf h(\hat X_k^-,u_k,t_k)$.
The actual readings $\mathbf Y_k$ include measurement noise $\boldsymbol\nu_k$.
The last three readings are **body-frame specific force**.

$$
\mathbf Y_k=
\begin{bmatrix}
x_{\mathrm{GPS}} \\
y_{\mathrm{GPS}} \\
z_{\mathrm{baro}} \\
\ddot x_{\mathrm{accel}} \\
\ddot y_{\mathrm{accel}} \\
\ddot z_{\mathrm{accel}}
\end{bmatrix}
=\mathbf h(X(t_k),u_k,t_k)+\boldsymbol\nu_k.
$$

The unsubscripted double dots are the second derivatives of ENU position.
To predict the accelerometer reading, subtract gravity from that acceleration
and rotate the result into the body frame.

$$
\mathbf h_{\mathrm{accel}}(X,u)
= R(q)^\top\left(
\begin{bmatrix}\ddot x\\\ddot y\\\ddot z\end{bmatrix}-\mathbf g
\right)
= \frac{T}{m}\hat{\mathbf e}_z+\tilde{\mathbf a}_{\mathrm{drag}}.
$$

**Where the gyro readings go.** The gyro measures angular rates
$(\omega_x,\omega_y,\omega_z)$ about the body axes. These generally differ
from the time derivatives of Euler roll, pitch, and yaw. The EKF uses all
three rates in $u_k$ to propagate the quaternion through $f$. They therefore
do not add three more rows to the correction vector $Y_k$.

The EKF can process any combination of sensors reporting at the same time.
Use rows 1–2 for GPS, row 3 for the barometer and rows 4–6 for the accelerometer.

### Dynamics Jacobian $A$ and combined measurement Jacobian $H$

Both matrices use the same ten error columns. The four quaternion components
in $X$ contribute three small rotations about the body axes.

$$
\delta x^\top =
\begin{bmatrix}
\delta p_x & \delta p_y & \delta p_z &
\delta v_x & \delta v_y & \delta v_z &
\delta\theta_x & \delta\theta_y & \delta\theta_z & \delta c
\end{bmatrix}.
$$

**Values shared by both matrices.** Write the air-relative velocity in ENU
as $\mathbf r=\mathbf v_r=\mathbf v-\mathbf w$. Its magnitude is the airspeed.

$$
\|\mathbf v_r\|=\sqrt{(v_x-w_x)^2+(v_y-w_y)^2+(v_z-w_z)^2}.
$$

With speed of sound $a$, the Mach number is $M=\|\mathbf v_r\|/a$.
The thrust acceleration is $\tau=T/m$. The rotation $R$ maps body
vectors into ENU, so $R_{xy}$ gives the ENU $x$ component of the body $y$ axis.

$$
R(q)=
\begin{bmatrix}
1-2(q_3^2+q_4^2)&2(q_2q_3-q_1q_4)&2(q_2q_4+q_1q_3)\\
2(q_2q_3+q_1q_4)&1-2(q_2^2+q_4^2)&2(q_3q_4-q_1q_2)\\
2(q_2q_4-q_1q_3)&2(q_3q_4+q_1q_2)&1-2(q_2^2+q_3^2)
\end{bmatrix}.
$$

Write $\mathbf a_{\mathrm{drag}}=-\kappa\mathbf r$. The drag tables supply
the Mach slopes in $D_M$, and the atmosphere supplies the altitude slopes
$\rho_z=\partial\rho/\partial p_z$ and $a_z=\partial a/\partial p_z$.

$$
D_M=c A_{\mathrm{ref}}\frac{\partial C_{D,\mathrm{body}}}{\partial M}
+\frac{\partial(C_{D,\mathrm{ab}}A_{\mathrm{ab}})}{\partial M}.
$$

For $\|\mathbf v_r\|>0$, compute these four scalars once per evaluation.

$$
\begin{aligned}
\kappa &= \frac{\rho D\|\mathbf v_r\|}{2m},\\
\lambda &= \frac{1}{\|\mathbf v_r\|}\frac{\partial\kappa}{\partial\|\mathbf v_r\|}
= \frac{\rho}{2m}\left(\frac{D}{\|\mathbf v_r\|}+\frac{D_M}{a}\right),\\
\kappa_z &= \frac{\partial\kappa}{\partial p_z}
= \frac{\|\mathbf v_r\|}{2m}\left(\rho_z D-\rho D_M M\frac{a_z}{a}\right),\\
\kappa_c &= \frac{\partial\kappa}{\partial c}
= \frac{\rho\|\mathbf v_r\|}{2m} C_{D,\mathrm{body}} A_{\mathrm{ref}}.
\end{aligned}
$$

When $\|\mathbf v_r\|=0$, skip the division in $\lambda$ and set every
drag contribution in both matrices to zero.

**Dynamics Jacobian $A$ ($10\times10$).** The rows follow the order of
$\delta\dot x$. Rows 4–6 show how altitude, velocity, tilt and the drag
correction change the predicted ENU acceleration. The body gyro rates
$\omega_x,\omega_y,\omega_z$ determine rows 7–9.

$$
\small
A =
\begin{bmatrix}
0&0&0&1&0&0&0&0&0&0\\
0&0&0&0&1&0&0&0&0&0\\
0&0&0&0&0&1&0&0&0&0\\
0&0&-\kappa_z r_x&-\kappa-\lambda r_x^2&-\lambda r_x r_y&-\lambda r_x r_z&-\tau R_{xy}&\tau R_{xx}&0&-\kappa_c r_x\\
0&0&-\kappa_z r_y&-\lambda r_y r_x&-\kappa-\lambda r_y^2&-\lambda r_y r_z&-\tau R_{yy}&\tau R_{yx}&0&-\kappa_c r_y\\
0&0&-\kappa_z r_z&-\lambda r_z r_x&-\lambda r_z r_y&-\kappa-\lambda r_z^2&-\tau R_{zy}&\tau R_{zx}&0&-\kappa_c r_z\\
0&0&0&0&0&0&0&\omega_z&-\omega_y&0\\
0&0&0&0&0&0&-\omega_z&0&\omega_x&0\\
0&0&0&0&0&0&\omega_y&-\omega_x&0&0\\
0&0&0&0&0&0&0&0&0&0
\end{bmatrix}.
$$

For example, $a_{\mathrm{drag},x}=-\kappa r_x$ changes with $v_x$ through
both $\kappa$ and $r_x$. That gives $A_{44}=-\kappa-\lambda r_x^2$.
Changing $v_y$ only affects $\kappa$ in that same row, giving
$A_{45}=-\lambda r_x r_y$.

**Combined measurement Jacobian $H$ ($6\times10$).** Stack the rows in
the order of $Y_k$ with GPS $x,y$ first, barometer $z$ next, then body
accelerometer $x,y,z$. Let $\mathbf b=R^\top\mathbf r$ be the air-relative
velocity in body coordinates, so $\tilde{\mathbf a}_{\mathrm{drag}}=-\kappa\mathbf b$.

$$
\small
H =
\begin{bmatrix}
1&0&0&0&0&0&0&0&0&0\\
0&1&0&0&0&0&0&0&0&0\\
0&0&1&0&0&0&0&0&0&0\\
0&0&-\kappa_z b_x&-\kappa R_{xx}-\lambda b_x r_x&-\kappa R_{yx}-\lambda b_x r_y&-\kappa R_{zx}-\lambda b_x r_z&0&\kappa b_z&-\kappa b_y&-\kappa_c b_x\\
0&0&-\kappa_z b_y&-\kappa R_{xy}-\lambda b_y r_x&-\kappa R_{yy}-\lambda b_y r_y&-\kappa R_{zy}-\lambda b_y r_z&-\kappa b_z&0&\kappa b_x&-\kappa_c b_y\\
0&0&-\kappa_z b_z&-\kappa R_{xz}-\lambda b_z r_x&-\kappa R_{yz}-\lambda b_z r_y&-\kappa R_{zz}-\lambda b_z r_z&\kappa b_y&-\kappa b_x&0&-\kappa_c b_z
\end{bmatrix}.
$$

Thrust appears in $A$ because tilting the rocket changes its thrust direction
in ENU. In the body frame the predicted $z$ accelerometer reading is
$T/m-\kappa b_z$. The inputs $T$ and $m$ are fixed when differentiating
with respect to the state, so $T/m$ contributes zero to $H$.

The matrix above shows all six channels at one nominal state. At each
correction the EKF selects the rows for the sensors that reported.

### Convert the Jacobians to discrete time — $F_k$ and $H_k$

**From $A(t)$ to $F_k$.** The dynamics Jacobian describes how fast a
small state error changes. The state transition matrix (STM) describes
how that error evolves over the entire interval from $t_k$ to $t_{k+1}$.
With process noise omitted for this derivation,

$$
\delta\dot x(t)=A(t)\delta x(t),\qquad
\delta x(t)=\Phi(t,t_k)\,\delta x(t_k).
$$

At the start of each interval the error maps to itself, so the STM starts
at the $10\times10$ identity. Differentiate the second equation with
respect to $t$ to obtain the equation that RK4 integrates in Step 2.

$$
\frac{d}{dt}\Phi(t,t_k)=A(t)\Phi(t,t_k),\qquad
\Phi(t_k,t_k)=I_{10}.
$$

The integral gives the **change** in the STM. Add its starting value
to get the full transition.

$$
\boxed{
F_k=\Phi(t_{k+1},t_k)
=I_{10}+\int_{t_k}^{t_{k+1}} A(\tau)\Phi(\tau,t_k)\,d\tau
}
$$

**Why reset the STM?** We reset $\Phi$ to $I_{10}$ at the start of each
prediction step because $F_k$ only needs to cover $t_k$ to $t_{k+1}$.
The covariance $P_k^+$ already includes earlier predictions and corrections,
so applying a cumulative STM to it would count earlier transitions twice.

RK4 evaluates $A$ along the predicted trajectory. The resulting $F_k$
maps $\delta x_k$ to $\delta x_{k+1}$ and propagates $P$ in Step 3.

**From $C(t)$ to the discrete measurement Jacobian $H_k$.** In the
notation of the study notes, $C(t)$ is the measurement Jacobian $H$
above evaluated along the nominal trajectory. It tells us how a small
state error changes the predicted sensor readings at that instant.

$$
C(t)=\left.
\frac{\partial h(\hat X(t)\oplus\delta x,u(t),t)}
     {\partial\delta x}
\right|_{\delta x=0}.
$$

Here $\oplus$ adds the position, velocity and drag errors and applies
the small body rotation as $\hat q\otimes\mathrm{Exp}(\delta\boldsymbol\theta)$.
This gives ten error columns for the eleven nominal state components.

At the sample time $t_k$, use the estimate just before the correction.

$$
\boxed{H_k=\left.C(t)\right|_{t=t_k}=H(\hat X_k^-,u_k,t_k)}
$$

For all six channels in $Y_k$, the evaluation bar applies to every entry.

$$
\small
H_k=\left.
\begin{bmatrix}
1&0&0&0&0&0&0&0&0&0\\
0&1&0&0&0&0&0&0&0&0\\
0&0&1&0&0&0&0&0&0&0\\
0&0&-\kappa_z b_x&-\kappa R_{xx}-\lambda b_x r_x&-\kappa R_{yx}-\lambda b_x r_y&-\kappa R_{zx}-\lambda b_x r_z&0&\kappa b_z&-\kappa b_y&-\kappa_c b_x\\
0&0&-\kappa_z b_y&-\kappa R_{xy}-\lambda b_y r_x&-\kappa R_{yy}-\lambda b_y r_y&-\kappa R_{zy}-\lambda b_y r_z&-\kappa b_z&0&\kappa b_x&-\kappa_c b_y\\
0&0&-\kappa_z b_z&-\kappa R_{xz}-\lambda b_z r_x&-\kappa R_{yz}-\lambda b_z r_y&-\kappa R_{zz}-\lambda b_z r_z&\kappa b_y&-\kappa b_x&0&-\kappa_c b_z
\end{bmatrix}
\right|_{\hat X_k^-,\,u_k,\,t_k}.
$$

For example, the first GPS entry stays $1$. The body $z$ accelerometer
entry in the $v_z$ column becomes
$(H_k)_{6,6}=-\kappa_k R_{zz,k}-\lambda_k b_{z,k}r_{z,k}$.
Compute these values from the predicted attitude, air-relative velocity
and drag model at $t_k$.

In Step 4, use rows 1–2 for GPS, row 3 for the barometer or rows 4–6
for the accelerometer. For sensor $s$, the selected rows $H_{s,k}$ map
the ten state errors to the expected change in its reading.

$$
y_{s,k}-h_s(\hat X_k^-,u_k,t_k)
\approx H_{s,k}\,\delta x_k^-+\nu_{s,k}.
$$

Each reading samples a single instant, so $H_k$ needs no integration or
factor of $\Delta t$. For a reading at the end of the interval covered
by $F_k$, use $H_{k+1}$.

### Step 1 — Initialize the filter

Call `Init(X0, P0, effectiveQc)` with the starting estimate, its covariance
and the continuous process-noise intensity $Q_{\mathrm{eff}}=LQ_cL^\top$.
Set $t_{\mathrm{prev}}=t_0$.

#### Process noise $Q_k$

As a rough starting point, we ignore correlations and assume each axis's
acceleration error, with standard deviation $\sigma_{a_i}$, stays constant
over one timestep $\Delta t$.

$$
\mathbf d_k =
\underbrace{
\begin{bmatrix}
\sigma_{p_x}^2\\
\sigma_{p_y}^2\\
\sigma_{p_z}^2\\
\sigma_{v_x}^2\\
\sigma_{v_y}^2\\
\sigma_{v_z}^2\\
\sigma_{\theta_x}^2\\
\sigma_{\theta_y}^2\\
\sigma_{\theta_z}^2\\
\sigma_c^2
\end{bmatrix}}_{10\times1}
=
\begin{bmatrix}
(\sigma_{a_x}\Delta t^2/2)^2\\
(\sigma_{a_y}\Delta t^2/2)^2\\
(\sigma_{a_z}\Delta t^2/2)^2\\
(\sigma_{a_x}\Delta t)^2\\
(\sigma_{a_y}\Delta t)^2\\
(\sigma_{a_z}\Delta t)^2\\
\sigma_{\theta_x}^2\\
\sigma_{\theta_y}^2\\
\sigma_{\theta_z}^2\\
\sigma_c^2
\end{bmatrix},
\qquad
\boxed{Q_k^{\mathrm{diag}}=\operatorname{diag}(\mathbf d_k)\in\mathbb R^{10\times10}}.
$$

We’ll tune $Q$ later using flight data, including the attitude and drag
variances, while Step 2 computes the full $Q_k$ from $Q_{\mathrm{eff}}$.

#### Measurement noise $R_k$

Each of the six entries in $\mathbf Y_k$ gets one row and one column in
$R_k$, ordered GPS $x,y$, barometer $z$, then body accelerometer $x,y,z$.
We assume independent measurement errors, so the off-diagonal entries are zero.

$$
\boxed{
R_k^{\mathrm{full}}=
\begin{bmatrix}
\sigma_x^2&0&0&0&0&0\\
0&\sigma_y^2&0&0&0&0\\
0&0&\sigma_z^2&0&0&0\\
0&0&0&\sigma_{\mathrm{accel},x}^2&0&0\\
0&0&0&0&\sigma_{\mathrm{accel},y}^2&0\\
0&0&0&0&0&\sigma_{\mathrm{accel},z}^2
\end{bmatrix}_{6\times6}}
$$

**Example with [1.5 m GPS CEP](https://content.u-blox.com/sites/default/files/MAX-M10_ProductSummary_UBX-20017987.pdf#page=2) and a BMP390 at sea level**

$$
\sigma_x^2=\sigma_y^2=\frac{\mathrm{CEP}^2}{2\ln 2}\approx1.623\,\mathrm{m^2},
\qquad
\sigma_z^2\approx\left(\frac{\sigma_P}{\rho(h_k)g}\right)^2
\approx0.005613\,\mathrm{m^2}.
$$

Until the accelerometer variances are specified, use the upper-left
$3\times3$ block when GPS and barometer both report.

$$
R_k^{\mathrm{GPS+baro}}\approx
\operatorname{diag}(1.623,1.623,0.005613)\,\mathrm{m^2}.
$$

| Barometer | Datasheet settings | RMS pressure noise | $R_{\mathrm{baro}}(0)$ in $\mathrm{m^2}$ |
| --- | --- | ---: | ---: |
| [BMP390](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp390-ds002.pdf) | 25 Hz, 32× pressure oversampling | 0.90 Pa | 0.005613 |
| [DPS368 standard](https://www.infineon.com/assets/row/public/documents/30/49/infineon-dps368-datasheet-en.pdf#page=31) | 16×, up to 32 Hz for pressure only | 0.35 Pa | 0.000849 |
| [DPS368 high precision](https://www.infineon.com/assets/row/public/documents/30/49/infineon-dps368-datasheet-en.pdf#page=31) | 64×, up to 8 Hz for pressure only | 0.20 Pa | 0.000277 |
| [LPS22DF](https://www.st.com/resource/en/datasheet/lps22df.pdf#page=34) | 512 averages, bandwidth ODR/9, up to 25 Hz in this mode | 0.34 Pa | 0.000801 |

### Step 2 — Predict the state and STM

For each prediction interval, set $\Delta t=t_{\mathrm{next}}-t_{\mathrm{prev}}$.
Call `Predict(dt, inputs)` once for that positive interval. Start with
$\hat X(t_{\mathrm{prev}})=\hat X^+$, $\Phi(t_{\mathrm{prev}})=I_{10}$,
and $Q_d(t_{\mathrm{prev}})=0$. At every RK4 stage, evaluate $f$ and $A$
at the same nominal state and integrate

$$
\begin{aligned}
\dot{\hat X} &= f(\hat X,u,t), \\
\dot\Phi &= A(t)\Phi, \\
\dot Q_d &= A(t)Q_d + Q_d A(t)^\top + Q_{\mathrm{eff}}.
\end{aligned}
$$

At the end of the interval, take $\hat X^-=\hat X(t_{\mathrm{next}})$,
$F_k=\Phi(t_{\mathrm{next}})$, and $Q_{d,k}=Q_d(t_{\mathrm{next}})$.

### Step 3 — Predict the error covariance

`Predict` uses the interval STM and accumulated noise once to compute

$$
P^- = F_k P^+ F_k^\top + Q_{d,k}.
$$

Advance $t_{\mathrm{prev}}$ to $t_{\mathrm{next}}$. If no measurement is
available, carry the prediction forward as the next starting estimate.

### Step 4 — Predict the sensor reading

At the measurement timestamp, `UpdateNavigation` uses the following
selection. Here $I$ lists the fresh rows, numbered from 1 as in $Y_k$.

```text
I = rows for fresh sensors in GPS, barometer, accelerometer order
if I is empty, skip correction
if accelerometer is fresh:
    H_full, y_hat_full = MeasurementJacobian(X_minus, inputs)
else:
    use the fixed position rows of H_full and the position in X_minus
y     = Y[I]
y_hat = y_hat_full[I]
H     = H_full[I, :]
R_s   = R_full[I, I]    # select both rows and columns
UpdateEKF(y, y_hat, H, R_s)
```

For example, GPS and accelerometer together use rows 1, 2, 4, 5 and 6.
Their correction uses a $5\times10$ Jacobian and a $5\times5$ covariance.

### Step 5 — Correct the estimate and covariance

Compute the residual $r$, innovation covariance $S$, Kalman gain $K$, and
estimated error $\widehat{\delta x}$.

$$
\begin{aligned}
r &= y-\hat y, & S &= H P^- H^\top + R_s, \\
S K^\top &= H P^-, & \widehat{\delta x} &= K r.
\end{aligned}
$$

Solve the system for $K^\top$. Add the position, velocity, and drag
corrections directly. Apply the body-axis rotation on the right of the
predicted quaternion and normalize the result.
Use the Joseph covariance update, then reset the attitude error about the
corrected quaternion with the right Jacobian $J_r$.

$$
\begin{aligned}
\hat{\mathbf p}^+ &= \hat{\mathbf p}^-+\widehat{\delta\mathbf p}, \qquad
\hat{\mathbf v}^+ = \hat{\mathbf v}^-+\widehat{\delta\mathbf v}, \\
\hat q^+ &= \operatorname{normalize}\!\left(\hat q^-\otimes\mathrm{Exp}(\widehat{\delta\boldsymbol\theta})\right), \qquad
\hat c^+ = \hat c^-+\widehat{\delta c}, \\
J &= I_{10}-KH, \qquad P_{\mathrm{Joseph}}=JP^-J^\top+KR_sK^\top, \\
G &= \operatorname{diag}(I_6,J_r(\widehat{\delta\boldsymbol\theta}),1), \\
P^+ &= G P_{\mathrm{Joseph}} G^\top.
\end{aligned}
$$

For another independent reading at the same timestamp, repeat steps 4–5
using the latest corrected estimate and covariance. Advance time again
only when the next prediction interval begins. See
[Solà, Sections 6.2–6.3](https://arxiv.org/pdf/1711.02508#page=64)
for quaternion error injection and reset.

## Ground-Precomputed STMs vs. Onboard Prediction

For our nonlinear rocket, ground precomputation would store interval STMs $\bar{\Phi}_k$ and matching process covariances $\bar{Q}_{d,k}$ along a simulated reference trajectory $\bar{x}(t)$. This reduces onboard computation but requires storage and alignment with the actual prediction interval and flight phase. Each stored STM describes local errors around that reference, rather than a universal transition for every possible flight.

Both approaches integrate the nonlinear state onboard when only the covariance
transitions are precomputed.

| EKF calculation | Ground-precomputed covariance transitions | Onboard STM prediction |
| --- | --- | --- |
| State prediction | Integrate $f$ from the latest corrected estimate. | Integrate the same $f$ from the latest corrected estimate. |
| Covariance prediction | Use $\bar\Phi_k$ and $\bar Q_{d,k}$ from the planned flight. | Compute $F_k$ and $Q_{d,k}$ along the current predicted trajectory. |
| Measurement correction | Use $P^-$ from the stored transitions to calculate the gain. | Use $P^-$ from the onboard transitions to calculate the gain. |

Thus, storing an STM alone does not eliminate integration of our nonlinear state equations. To replace that state integration too, we would also need the reference states and a local prediction of deviations. With the reference input schedule and Euclidean state components, this gives:

$$
\begin{aligned}
\delta\hat{x}_k^{+} &= \hat{x}_k^{+}-\bar{x}_k, \\
\hat{x}_{k+1}^{-} &\approx \bar{x}_{k+1}+\bar{\Phi}_k\,\delta\hat{x}_k^{+}.
\end{aligned}
$$

Actual input changes, such as a different airbrake deployment, need an additional input-sensitivity contribution or fresh nonlinear prediction. For attitude, use the quaternion error and composition rules above; the error STM cannot directly multiply the full nominal quaternion state. This reference-based state prediction neglects higher-order nonlinear effects as the estimate moves away from the reference.

**Example of why the stored transition can become inaccurate:** during straight upward coast with no wind or airbrakes, hold density, mass, and the body drag coefficient locally constant and define $\beta=\rho C_D A_{\text{ref}}/(2m)$. Then:

$$
\dot{v}=-g-\beta c v^2,
\qquad
A_{vv}=\frac{\partial\dot{v}}{\partial v}=-2\beta c v.
$$

For $\beta=0.001\,\mathrm{m}^{-1}$ and $c=1$, a reference speed of $100\,\mathrm{m/s}$ gives $A_{vv}=-0.2\,\mathrm{s}^{-1}$, whereas a current estimated speed of $200\,\mathrm{m/s}$ gives $A_{vv}=-0.4\,\mathrm{s}^{-1}$. The same force law therefore produces different local error dynamics at different states. An accelerometer correction to $c$, changes in Mach or altitude, and different brake commands can also move our flight away from the precomputed linearization.

**How the estimates can diverge:** an inaccurate transition or noise accumulation can make $P^{-}$ too small or too large. Since $P^{-}$ enters the innovation covariance and Kalman gain, underestimated uncertainty can weaken useful measurement corrections, while overestimated uncertainty can overweight noisy readings. Those different corrections change the next starting state, so estimates can separate even when both methods still integrate the nonlinear mean onboard. Replacing the mean prediction with the fixed-reference approximation adds another source of prediction error. Repeated errors can produce growing state error or a covariance that understates the actual error; divergence is possible, not inevitable. The sensor covariance $R$ is still selected for each update and is not propagated by the STM.

Onboard prediction updates the STM as the estimated flight path changes.
This requires repeated model and Jacobian evaluations. For a known LTV
system, exact interval STMs remain valid across initial-state changes.
For the nonlinear rocket, accuracy depends on how closely the reference
flight matches the actual trajectory.

## Example

Imagine tracking only the speed of a car that starts at **0 m/s** and gains
**2 m/s every second**. Hybrid and discrete prediction describe that same motion
in two ways:

- **Hybrid starts with a continuous rate:** speed changes at $2\,\mathrm{m/s^2}$.
  Integrating this rate over the prediction interval gives the next speed.
- **Discrete starts with a next-step recipe:** add the speed gained during the
  interval to the current speed. For a one-second step, add $2\,\mathrm{m/s}$.

$$
\begin{aligned}
\text{Hybrid:}\quad &\dot{v}=2,
\qquad v(t)=2t \quad \text{when }v(0)=0, \\
\text{Discrete:}\quad &v_{k+1}=v_k+2\Delta t,
\qquad v_{k+1}=v_k+2 \quad \text{when }\Delta t=1\,\mathrm{s}.
\end{aligned}
$$

| Time | Hybrid speed | Discrete speed |
| --- | --- | --- |
| 0 seconds | 0 m/s | 0 m/s |
| 1 second | 2 m/s | 2 m/s |
| 2 seconds | 4 m/s | 4 m/s |

For an equally simple uncertainty example, suppose $P$ starts at zero and process
noise adds one unit of speed variance per second. The hybrid form integrates
$\dot{P}=1$; the discrete form uses $P_{k+1}=P_k+\Delta t$, or $P_{k+1}=P_k+1$
for a one-second step. Both give $P=1$ after one second and $P=2$ after two
seconds, before any measurement corrections. When a sensor reading arrives,
both use the same Kalman correction.

**The results are the same here:** the discrete recipes are the continuous
equations already integrated over one step. The distinction concerns how both
the state and covariance prediction are expressed, rather than an inherent
accuracy difference. For our nonlinear rocket, a discrete next-state function
can itself perform RK4 integration; matching state transitions and accumulated
process noise can make its sampled predictions equivalent to the hybrid form.
