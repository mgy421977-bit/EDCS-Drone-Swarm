# IMU, Relative Localization and READY-State Design for EDCS

**Status: research concept only — not implemented in the EDCS simulator.**

## 1. Scope and terminology

An IMU normally combines a three-axis accelerometer and gyroscope; a magnetometer may be included. Sensor-fusion software estimates a vehicle's attitude and motion. This is analogous to the orientation-tracking principle used by spatial-audio head tracking, but it is not a transferable copy of Apple's proprietary implementation.

The IMU measures the motion of its own drone. It does **not** directly measure absolute position or the relative position of another drone. Integrating acceleration to estimate position accumulates bias and drift.

## 2. Separate the state-estimation problems

For drone i, maintain a timestamped local state such as:

- attitude: quaternion (preferred internally) or roll/pitch/yaw;
- angular rate and specific force;
- velocity and position estimates, each with uncertainty;
- sensor-health and estimator-confidence indicators.

Relative position between drones i and j requires an additional observation or shared reference. Candidate sources include calibrated UWB ranging, visual relative-pose estimation, GNSS where available, or other validated ranging infrastructure.

RSSI is a radio signal-strength measurement, **not a reliable distance sensor by itself**. A path-loss model can produce a rough range only after environment-specific calibration; multipath, antenna orientation, interference and obstruction can cause large errors. Do not treat RSSI-derived distance as ground truth.

## 3. Estimation model — conceptual

A suitable estimator may maintain a state and covariance for each drone, then incorporate valid relative observations:

```text
predict(local_state_i, imu_i, dt)
update_attitude(local_state_i, gravity / magnetic references when valid)
update_relative_state(i, j, measured_range_or_relative_pose, quality)
propagate_uncertainty()
```

An EKF or another estimator is a candidate, not a requirement established by the current prototype. Process and measurement noise must be measured or justified; IMU process noise must not simply be assumed small.

Two drones exchanging raw IMU packets does not, by itself, make their relative translation observable. Their coordinate frames, time synchronization, biases and the relative measurement model must be addressed explicitly.

## 4. READY state — proposed interface, not implemented

A drone should declare READY only when its own assigned task is valid and the relevant estimates are fresh and sufficiently certain.

Suggested local states:

- `WORKING`: task is in progress;
- `READY`: local task criteria are satisfied;
- `NOT_READY`: a required criterion is not satisfied;
- `DEGRADED`: sensor, estimator or communication quality is below its accepted threshold.

A READY message should be treated as a time-limited status, not a permanent declaration. A proposed message includes:

```text
drone_id, task_id, state, sequence_number, timestamp,
position_or_slot_error, attitude_error, confidence,
sensor_health, valid_until
```

The receiver must reject stale, duplicate, out-of-order or wrong-task messages. A drone must withdraw READY when a required tolerance is violated, data becomes stale, or confidence falls below the specified threshold.

Keep two decisions distinct:

1. **Local READY:** this drone satisfies its assigned task.
2. **Swarm convergence:** the required set of drones has fresh valid READY states and the required communication graph is connected.

A local READY must never be interpreted as proof that the whole formation is ready.

## 5. Validation sequence

Before integration into the existing EDCS architecture:

1. Define coordinate frames, units, timestamps and sensor-error assumptions.
2. Test attitude estimation with bias, noise, vibration and sensor dropout.
3. Test relative localization separately with calibrated ranging or vision observations.
4. Inject message delay, loss, duplication, reordering and stale READY states.
5. Measure false-READY rate, missed-READY rate, convergence time and recovery from degraded state.
6. Compare repeatable seeded simulation runs against a baseline.

## 6. Current implementation boundary

The repository's current simulator is a 2D point-agent model. It does not ingest physical IMU data, RSSI measurements, UWB, GNSS or camera observations; it does not run an EKF or implement the READY state machine. These sections define research requirements only.

No flight-control or safety claim follows from this document. Hardware integration requires separate simulation, software-in-the-loop, hardware-in-the-loop and independent safety validation.
