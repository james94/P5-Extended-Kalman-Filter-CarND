# Problem Statement: C++ Extended Kalman Filter Backend for Udacity 2D Simulator

## 1. Background and Context
Autonomous systems depend on reliable state estimation to make safe planning and control decisions. In the Udacity Self-Driving Car Engineer Nanodegree EKF project context, the simulator provides noisy 2D observations of a moving target using two different sensor modalities: lidar and radar. These sensors provide complementary information, but they differ in both measurement space and noise behavior. Lidar provides direct position observations in Cartesian coordinates, while radar provides range, bearing, and range rate in polar coordinates.

The project challenge is implemented as a C++ backend application that communicates with the Udacity Term 2 simulator over uWebSockets. The simulator sends telemetry packets to the backend, and the backend returns estimated state and quality metrics in near real time. This backend is therefore both a numerical estimation system and a communication service endpoint. Its value is not just in producing mathematically correct updates, but in doing so continuously and robustly while integrated with an external simulator event stream.

## 2. Core Problem
The core problem is to estimate a target object's 2D position and velocity state vector, [px, py, vx, vy], from sequential, noisy, alternating lidar and radar measurements in real time, while maintaining tracking accuracy that satisfies project rubric thresholds.

This requires implementing a complete sensor fusion pipeline that:
- Initializes state from the first measurement.
- Predicts forward in time using elapsed timestamps.
- Applies the correct update model for each sensor type.
- Reports running Root Mean Squared Error (RMSE) against provided ground truth.

The backend must also correctly parse simulator telemetry payloads and return estimates in the expected response schema so the simulator can visualize tracking and RMSE continuously.

## 3. Why the Problem Is Hard
This problem is difficult for both mathematical and systems-integration reasons.

From the estimation perspective, the algorithm must combine linear and nonlinear observation models in one consistent state estimator. Lidar updates use standard Kalman Filter equations with a linear measurement matrix. Radar updates require Extended Kalman Filter handling because radar observations are nonlinear functions of the state. That introduces Jacobian-based linearization and angle normalization constraints. Small mistakes in Jacobian computation, innovation formulation, or angle wrapping can destabilize tracking.

From the time-domain perspective, measurements arrive with timestamps and must be projected through variable delta time. The transition matrix and process covariance matrix must be recomputed every cycle from dt, dt^2, dt^3, and dt^4 terms using configured acceleration process noise (ax = 9, ay = 9).

From the integration perspective, correctness depends on end-to-end data flow: websocket message parsing, measurement typing, timestamp handling, state estimation execution, and response serialization. A mathematically correct filter can still fail project goals if message handling is incorrect or if output fields do not match simulator expectations.

## 4. Proposed System Scope
The system in scope is a single-process C++ backend that tracks one target stream from simulator telemetry in 2D.

In scope:
- Websocket-based simulator integration on port 4567.
- Measurement parsing for lidar and radar telemetry payloads.
- EKF fusion pipeline orchestrated by ProcessMeasurement.
- Prediction and measurement updates using shared state and covariance.
- Jacobian computation and radar innovation angle normalization.
- RMSE computation from accumulated estimates and ground truth.
- Outbound response containing current estimate and RMSE components.

The architecture is organized by responsibility:
- main.cpp manages websocket I/O, parsing, EKF invocation, and RMSE publishing.
- FusionEKF.cpp manages initialization, prediction setup, and sensor-specific update routing.
- kalman_filter.cpp encapsulates Predict, Update, UpdateEKF, and shared update math.
- tools.cpp provides RMSE and Jacobian helper functions.

## 5. Functional Requirements
1. The backend shall accept telemetry input from the simulator containing sensor measurements and ground truth values.
2. The backend shall classify each measurement as lidar or radar and map raw values to the corresponding measurement vector shape.
3. On first measurement, the backend shall initialize state and covariance appropriately, converting radar polar input to Cartesian position for initialization.
4. For each subsequent measurement, the backend shall compute elapsed time from timestamps and update the state transition and process covariance matrices accordingly.
5. The backend shall execute the prediction step before each update step.
6. For lidar measurements, the backend shall execute a standard Kalman Filter update using the linear H and R matrices.
7. For radar measurements, the backend shall compute the Jacobian from current predicted state, apply Extended Kalman Filter update equations, and normalize bearing innovation to the interval [-pi, pi].
8. The backend shall maintain cumulative estimate and ground truth histories for RMSE calculation.
9. The backend shall return estimate_x, estimate_y, rmse_x, rmse_y, rmse_vx, and rmse_vy to the simulator for visualization.

## 6. Non-Functional Requirements
1. Accuracy: Tracking performance should satisfy rubric-level RMSE constraints of <= [0.11, 0.11, 0.52, 0.52] for [px, py, vx, vy].
2. Numerical stability: The implementation should avoid invalid operations such as divide-by-zero in Jacobian or radar projection computations.
3. Runtime responsiveness: The backend should process each incoming measurement quickly enough to support simulator-interactive operation.
4. Deterministic behavior: Given the same input sequence, output estimates and RMSE progression should be reproducible.
5. Maintainability: Separation of concerns across parsing, fusion orchestration, filtering math, and utility helpers should remain clear.

## 7. Constraints and Dependencies
- Language and build system: C++11 with CMake and Make.
- Core math dependency: Eigen linear algebra library.
- Communication dependency: uWebSockets stack for simulator connectivity.
- Runtime dependency: Udacity Term 2 simulator scenario for EKF/UKF project.
- Measurement model constraint: Input stream alternates lidar and radar observations in dataset scenarios.
- Deployment constraint: Build and linking behavior differs by platform; project includes platform-specific setup scripts and Darwin link path handling.

The implementation is constrained by the simulator protocol and expected output field names, which must be preserved for proper client rendering and feedback.

## 8. Success Criteria and Metrics
Primary success criterion is meeting or exceeding RMSE rubric thresholds over simulator datasets:
- px <= 0.11
- py <= 0.11
- vx <= 0.52
- vy <= 0.52

A successful system also demonstrates stable tracking throughout full dataset playback, without divergence or communication failures. Based on project results documented in the repository README, representative achieved performance includes:
- Dataset 1 RMSE approximately [0.0974, 0.0855, 0.4517, 0.4404]
- Dataset 2 RMSE approximately [0.0726, 0.0967, 0.4582, 0.4971]

These values indicate rubric-compliant behavior while validating that the backend's fusion, timing update, and measurement update logic are functioning as intended.

## 9. Risks and Edge Cases
1. Near-zero position during radar update: When px and py are very small, Jacobian and rho calculations can produce divide-by-zero or unstable values.
2. Angle discontinuity: Radar bearing innovation can exceed principal range without explicit normalization, causing large incorrect corrections.
3. Initialization sensitivity: Incorrect first-measurement handling can bias state and increase convergence time.
4. Timestamp anomalies: Non-monotonic or malformed timestamps would distort dt and break prediction quality.
5. Sensor parsing errors: Misclassification or malformed token parsing can map measurements incorrectly and invalidate updates.
6. Long session accumulation effects: RMSE history accumulation across unintended runs can misrepresent per-run quality unless filter lifecycle is reset properly.

## 10. Assumptions and Out of Scope
Assumptions:
- Simulator telemetry format and field ordering remain consistent with current project protocol.
- Ground truth values are available and correctly aligned with each measurement for RMSE reporting.
- Process noise constants (ax = 9, ay = 9) are acceptable fixed parameters for the provided datasets.
- Single-target tracking in 2D is sufficient for project objectives.

Out of scope:
- Multi-target data association and tracking.
- 3D motion/state estimation.
- Adaptive noise estimation, parameter learning, or model auto-tuning.
- Production-grade fault tolerance, persistence, and distributed deployment concerns.
- Replacing EKF with alternate filters (for example UKF or particle filters) in this project baseline.

In summary, this project addresses a concrete and realistic autonomy backend problem: robust, real-time fusion of heterogeneous noisy sensor streams into accurate motion-state estimates under simulator integration constraints. The delivered C++ EKF backend solves this by combining rigorous state estimation math with an operational telemetry pipeline and measurable, rubric-aligned performance outcomes.
