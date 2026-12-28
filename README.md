# EDCS — Emergent Drone Coordination System

**Research / 2D software simulation prototype**

EDCS is an experimental decentralized coordination model using local geometric neighbor interactions and deterministic force rules. The current implementation is a software simulation only. It does not establish real GPS acquisition, radio/RSSI propagation, IMU fusion, flight safety, or field performance.

## Implemented simulation scope

- 2D point-agent simulation with grid and circle formation slots.
- A simulated temporary reference is selected by lowest active drone ID; no GPS sensor/input is read.
- Initialization propagates through geometric neighbor links only. Disconnected graphs remain partially initialized; no synthetic fallback links are created.
- Local motion uses separation, alignment, cohesion, slot attraction, goal attraction, and a neighbor-local heuristic.
- Optional simulated drone loss. Recovery requires the survivor formation-error threshold to remain valid for 10 consecutive steps and is unavailable if any survivor lacks an assigned slot.
- CSV metrics (including active slot coverage) and PNG snapshots.
- Optional `--seed` parameter for reproducible initial scatter.

## Run

```bash
pip install -r requirements.txt
python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250 --seed 123
python src/edcs_swarm_sim.py --drones 12 --formation circle --steps 200 --seed 123
python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250 --loss 3 --loss_step 80 --seed 123
```

Valid patterns are `grid` and `circle`. Invalid counts, loss parameters, and zero plot intervals are rejected by the CLI.

## Metric interpretation

- `formation_error`: mean distance from active agents with assigned slots to their assigned target; read together with `slot_coverage` so partial assignments are not mistaken for a complete formation.
- `slot_coverage`: fraction of active drones that currently have an assigned slot.
- `near_collisions`: close active-agent pairs counted at each simulation step. Summing this column is pair-step observations, not unique collision events.
- `recovery_step`: a simplified software indicator requiring 10 consecutive valid survivor-error steps. It is not proof of physical swarm recovery.

## Tests

```bash
python -m pytest -q
```

Tests cover disconnected initialization, repeated-initialization reset, speed-vector norm limiting, stable recovery, invalid inputs (including non-finite values), and incomplete survivor slot assignments.

## Project links

- [EDCS project overview](https://vitavoltglobal.com/edcs.html)
- [EDCS research page](https://vitavoltglobal.com/research/edcs.html)
- [VitaVolt research](https://vitavoltglobal.com/research/)
- [Source repository](https://github.com/mgy421977-bit/EDCS-Drone-Swarm)

## Collaboration

Technical review and research collaboration are welcome. Please use GitHub issues for reproducible defects, proposed experiments, and documentation corrections.

## Limitations

This model is 2D and does not include aircraft dynamics, aerodynamics, actuator limits, battery, wind, sensor noise, radio packet loss/latency/bandwidth, real RSSI ranging, IMU integration, EKF localization, or hardware-in-the-loop. IMU/RSSI concepts elsewhere in the repository remain conceptual until implemented and separately validated. Simulation outputs are not flight or safety certification.
