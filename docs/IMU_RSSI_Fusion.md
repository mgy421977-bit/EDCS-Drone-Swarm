# IMU + RSSI Fusion for EDCS

**AirPods-inspired relative state estimation for decentralized drone swarms**

## Motivation

Current EDCS uses passive Bluetooth RSSI for ranging. RSSI provides only coarse distance and is sensitive to multipath and noise. Adding low-cost MEMS IMU (accelerometer + gyroscope) on each drone — similar to the sensors used in Apple AirPods for head tracking — enables short-term high-quality relative motion and orientation estimation.

## Relative State

For each pair (i, j):

```math
\mathbf{x}_{ij} = \begin{bmatrix} \mathbf{p}_{ij} \\ \mathbf{v}_{ij} \\ \boldsymbol{\theta}_{ij} \end{bmatrix}
```

- $\mathbf{p}_{ij}$: relative position
- $\mathbf{v}_{ij}$: relative velocity
- $\boldsymbol{\theta}_{ij}$: relative orientation (primarily yaw)

## Prediction Step (IMU)

```math
\mathbf{x}_{ij}^{k|k-1} = f(\mathbf{x}_{ij}^{k-1|k-1}, \mathbf{u}_i^k, \mathbf{u}_j^k)
```

$$\mathbf{P}^{k|k-1} = \mathbf{F} \mathbf{P}^{k-1|k-1} \mathbf{F}^T + \mathbf{Q}$$

Where $\mathbf{u}$ contains local IMU acceleration and angular rate.

## Update Step (RSSI + shared IMU)

Distance from RSSI (log-distance path loss):

```math
d_{ij} = 10^{\frac{P_{tx} - \text{RSSI}_{ij} - n}{10 \cdot \alpha}}
```

Measurement vector:

```math
\mathbf{z} = \begin{bmatrix} d_{ij} \\ \Delta\theta_{ij} \end{bmatrix}
```

Standard EKF update. Process noise $\mathbf{Q}$ is kept small (IMU is reliable short-term); measurement noise $\mathbf{R}$ is larger for RSSI.

## Drift Reset

When a Reference Signal is received, global yaw and position offsets are reset.

## Local Decision Loop Integration (Pseudo-code)

```text
function LocalDecisionLoop(drone_i):
    while mission_active:
        neighbors = ScanBluetoothRSSI()
        imu_local = ReadLocalIMU()

        for each neighbor_j in neighbors:
            imu_j = ReceiveIMUPacket(j)          # ~10-20 Hz, ~30 bytes
            relative_state = UpdateEKF(
                previous_state[j],
                imu_local,
                imu_j,
                rssi_distance(neighbor_j)
            )
            previous_state[j] = relative_state

        missing = DetectMissingNeighbors(neighbors, relative_states)
        if missing:
            TriggerSelfHealing(missing)

        F_rep  = CalculateRepulsion(relative_states)
        F_coh  = CalculateCohesion(relative_states)
        F_goal = CalculateGoalForce(reference_signal)
        total_force = F_rep + F_coh + F_goal

        UpdateVelocityAndPosition(total_force)

        if ReferenceSignalReceived():
            ResetGlobalOffsets(reference_data)

        sleep(loop_period)
```

## Communication Budget

IMU packet: orientation + velocity delta + timestamp ≈ 20–40 bytes.  
At 10–20 Hz this remains well within the original 3–8 kbps per-drone budget.

## Next Steps

- Implement simplified EKF in the Python simulator.
- Add IMU noise models and wind disturbance tests.
- Evaluate formation error and recovery time vs. RSSI-only baseline.
