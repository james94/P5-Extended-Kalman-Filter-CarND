## Copilot Prompt: Generate Problem Statement for EKF Backend

Use the following instructions to write a polished, technical problem statement for my C++ backend project.

### Role
You are a senior systems engineer and technical writer. Your task is to produce a clear, professional problem statement for a C++ Extended Kalman Filter backend application that integrates with the Udacity Term 2 2D Self-Driving Car simulator.

### Objective
Create a problem statement that explains why this backend exists, what technical challenge it solves, how it works at a high level, and how success is measured.

### Project Facts You Must Use
- The backend is a C++ application that connects to the simulator through uWebSockets and listens on port 4567.
- The simulator sends telemetry messages containing alternating sensor measurements from lidar and radar.
- Input parsing and simulator communication are handled in main.cpp.
- The backend performs sensor fusion via FusionEKF::ProcessMeasurement.
- State vector is 4D: [px, py, vx, vy].
- Lidar measurements are linear and processed with standard Kalman Filter update.
- Radar measurements are nonlinear and processed with Extended Kalman Filter update.
- Radar uses polar coordinates [rho, phi, rho_dot], converted and linearized with a Jacobian.
- Time delta dt is computed from timestamps, and F and Q are updated per cycle.
- Process noise uses ax = 9 and ay = 9.
- Angle normalization for radar innovation is handled to stay within [-pi, pi].
- RMSE is computed between estimates and ground truth using Tools::CalculateRMSE.
- The simulator displays RMSE for [px, py, vx, vy].
- Rubric target for this project is RMSE <= [0.11, 0.11, 0.52, 0.52].

### Important Code Context to Reflect
- main.cpp: websocket server loop, measurement parsing, fusion call, RMSE reporting.
- FusionEKF.cpp: initialization, prediction, and sensor-specific update routing.
- kalman_filter.cpp: Predict, Update (lidar), UpdateEKF (radar), shared update math.
- tools.cpp: RMSE and Jacobian helpers.

### Deliverable Requirements
Write the output as a formal problem statement document with these sections:
1. Background and Context
2. Core Problem
3. Why the Problem Is Hard
4. Proposed System Scope
5. Functional Requirements
6. Non-Functional Requirements
7. Constraints and Dependencies
8. Success Criteria and Metrics
9. Risks and Edge Cases
10. Assumptions and Out of Scope

### Writing Constraints
- Keep the tone professional and engineering-focused.
- Ground claims in the provided project facts; do not invent architecture or features not present.
- Mention both algorithmic and integration challenges (math + real-time simulator communication).
- Keep it concise but substantive (roughly 700-1100 words).
- Use precise technical language but remain understandable to interviewers and reviewers.

### Quality Bar
The final problem statement should be suitable for:
- a portfolio project writeup,
- interview discussion material,
- and a design-review style technical summary.

If any detail is uncertain, label it explicitly as an assumption instead of presenting it as fact.
