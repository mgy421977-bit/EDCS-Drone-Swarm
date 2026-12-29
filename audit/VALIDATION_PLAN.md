# EDCS Validation Plan

**Repository:** mgy421977-bit/EDCS-Drone-Swarm  
**Baseline:** `main` at commit `de1d26e413b36bc4e7666d83156a3803ab040956`  
**Work branch:** `audit/edcs-validation`  
**Scope:** Validation and evidence only. Do not merge into `main` without review.

## 1. Purpose

Establish repeatable, measurable evidence for the existing 2D Python prototype before making stronger claims about distributed coordination, recovery, scalability, or hardware readiness.

## 2. Current implementation boundaries

The current simulator models drone positions and velocities in one Python process. Neighbor discovery uses global simulated positions and a geometric radius. The initialization chain uses geometric distance and contains a fallback that can assign slots without a demonstrated communication path. The self-healing helper searches all active drones. IMU/RSSI/EKF appears in documentation as a proposed model and pseudo-code, not as an implemented simulator component.

Therefore, results from this prototype must be labelled **centralized-process 2D simulation results**, not radio-network, hardware, or field-validation results.

## 3. Validation matrix

Run the same scenarios with fixed random seeds and preserve raw CSV, console output, configuration, and code revision.

| Scenario | Swarm sizes | Conditions | Required evidence |
|---|---:|---|---|
| Baseline formation | 15, 30, 50 | grid and circle | formation error over time, convergence, runtime |
| Node loss | 15, 30, 50 | one node disabled at defined step | pre/post-loss error, recovery criterion, recovery time |
| Multiple node loss | 15, 30, 50 | staged loss cases | active-node count, stability, recovery or failure |
| Connectivity sensitivity | 15, 30, 50 | varied neighbor radius and initial spread | connected components, unreachable nodes, initialization coverage |
| Collision proxy | 15, 30, 50 | baseline and loss | unique close-pair episodes and minimum separation |

Do not claim 50-drone scalability until the 50-drone cases complete and their outputs are retained.

## 4. Metric definitions to verify

- **Formation error:** report both mean and distribution across active drones with assigned slots; also report how many drones are excluded.
- **Recovery:** define a fixed criterion before running experiments. Report the full error curve and time to criterion; do not rely on a threshold that can mask degradation.
- **Collision proxy:** distinguish per-step close-pair observations from unique close-approach episodes. This is not a physical collision model.
- **Initialization coverage:** report assigned slots / active drones and whether each assignment had a valid simulated neighbor path.
- **Repeatability:** record seed, parameters, software versions, commit SHA, and output files.

## 5. Known code-review issues to address before interpreting metrics

1. Add deterministic random-seed control.
2. Validate CLI inputs, including drone-loss IDs and loss step.
3. Correct or remove the `random` formation option; it currently falls through to grid slot construction.
4. Make initialization coverage and fallback assignments explicit in metrics.
5. Replace global-drone scan in the self-healing helper with a clearly specified local-neighbor rule if the architecture is intended to represent local-only behavior.
6. Clarify recovery metric semantics so a removed drone cannot make formation error appear artificially improved.
7. Separate repeated per-step near-collision counts from unique event counts.
8. Add automated tests for slot generation, neighbor detection, initialization coverage, node loss, metrics, and CSV output.

## 6. Evidence and claim discipline

Every reported number must be reproducible from retained output files. Label evidence as one of:

- **Implemented:** present in source code.
- **Simulation-tested:** executed in the stated simulator and scenario.
- **Design proposal:** documented but not implemented.
- **Hardware-tested:** measured on physical hardware with setup and logs.
- **Field-validated:** tested in a real operational environment with documented protocol.

Do not describe design proposals as implemented features or simulation results as hardware/field results.

## 7. Execution sequence

1. Add deterministic test controls and automated unit tests on this branch.
2. Run baseline and node-loss cases at 15, 30, and 50 drones.
3. Inspect raw CSV and failure cases; repeat each scenario across multiple fixed seeds.
4. Publish an evidence report with configuration, commit SHA, raw data, plots, and limitations.
5. Review proposed code changes before any pull request or merge to `main`.

## 8. Non-goals

This validation branch does not add real radio networking, Bluetooth, RSSI, IMU/EKF fusion, 3D physics, flight control, or hardware integration. Those require separate implementation and validation work.


## Implementation checkpoint

Completed on `audit/edcs-validation`:
- Added an optional `--seed` argument and a per-swarm NumPy random generator.
- Replaced global random calls for initial drone positions and velocities with the per-swarm generator.
- Implemented seeded random formation-slot generation; `random` no longer falls through to grid.
- Added CLI checks for drone count, step count, plot interval, loss drone ID, and loss step.
- Added focused regression tests for reproducible initialization, seed variation, random-slot reproducibility, and slot counts.

Not yet verified:
- Tests have been added but have **not been executed** in this environment.
- No runtime metrics, convergence, recovery, or collision claims are established by this checkpoint.
- Local-neighbor self-healing and recovery/collision metric semantics remain open audit items.


## Second implementation checkpoint

Completed on `audit/edcs-validation`:
- `self_healing()` now receives the already-computed neighbor list and selects its closest member; it no longer scans all active drones globally.
- Recovery baseline is now measured over the surviving cohort (the drone about to be disabled is excluded before the loss), so pre/post-loss errors compare the same set of drones.
- Direct calls to `simulate_drone_loss()` reject unknown IDs and repeated loss of an already inactive drone.
- Added regression tests for local-neighbor-only healing, survivor-cohort baseline consistency, and invalid/repeated loss requests.

Still not verified:
- The test suite has not been executed in this environment.
- This remains a single-process simulation using shared in-memory positions; local-neighbor logic is a simulation abstraction, not proof of distributed radio communication.
- Recovery still means the survivor cohort's mean slot error crosses a configured threshold; it does not establish flight safety or successful physical re-formation.


## Automated test pipeline

- Added `requirements-dev.txt` with pytest.
- Added `.github/workflows/edcs-validation.yml` to run the regression suite on pushes to this audit branch and on pull requests targeting `main`.
- At the time of this update, GitHub reports no workflow runs for this branch yet. Therefore CI status is pending and no passing test result is claimed.
