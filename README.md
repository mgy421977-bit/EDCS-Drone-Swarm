# EDCS — Emergent Drone Coordination System

**Research / 2D software simulation prototype**

EDCS is an experimental decentralized coordination model using local geometric neighbor interactions and deterministic force rules. Results are software simulation outputs only; they do not establish real GPS acquisition, radio/RSSI propagation, IMU fusion, flight safety or field performance.

## Current implementation boundary

- 2D point-agent simulation with grid or circle slot patterns.
- Temporary reference selection is simulated from the lowest active drone ID. **No GPS input is read.**
- Signal initialization propagates only through geometric neighbor links. A disconnected graph remains explicitly partially initialized; no synthetic fallback link is invented.
- Local motion uses separation, alignment, cohesion, slot attraction, goal attraction and a local-neighbor heuristic.
- Optional simulated drone loss; recovery is reported only after survivor formation error remains within threshold for 10 consecutive steps, and only when every survivor has a valid slot.
- CSV metrics and PNG snapshots are generated.

## Quick start

```bash
pip install -r requirements.txt
python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250 --seed 123
```

Circle scenario:

```bash
python src/edcs_swarm_sim.py --drones 12 --formation circle --steps 200 --seed 123
```

Drone-loss scenario:

```bash
python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250 --loss 3 --loss_step 80 --seed 123
```

Valid patterns: `grid`, `circle`. Optional `--seed` makes initial scatter reproducible.

## Metrics

- `formation_error`: mean distance of active agents with assigned slots from their assigned slot positions.
- `near_collisions`: active pairs closer than the threshold at a given step. Summation produces pair-step observations, not unique collision events.
- `recovery_step`: reported only after the survivor-only error condition persists for 10 consecutive simulation steps. This remains a simplified metric, not proof of physical recovery.

## Tests

```bash
python -m pytest -q
```

Tests cover disconnected initialization, vector speed limiting, recovery persistence, invalid inputs and CLI validation.

## Research limitations

The model is 2D. It does not include aircraft dynamics, aerodynamics, actuator limits, battery, wind, sensor noise, radio packet loss/latency/bandwidth, real RSSI ranging, IMU integration, EKF localization or hardware-in-the-loop. IMU/RSSI concepts elsewhere in the repository remain conceptual until implemented and separately validated. Simulation plots and metrics are not flight or safety certification.
