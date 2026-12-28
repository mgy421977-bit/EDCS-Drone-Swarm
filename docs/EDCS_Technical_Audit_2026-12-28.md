# EDCS — Technical Audit and Demo Readiness
**Date:** 2026-12-28  
**Baseline:** `main` at `de1d26e413b36bc4e7666d83156a3803ab040956`  
**Work branch:** `edcs/audit-demo-2026-12-28`  
**Scope:** Static source review and software simulation validation; no new architecture or feature expansion.

## Executive summary

The baseline was a 2D point-agent simulation with deterministic force rules, slot attraction, geometric neighborhoods, loss simulation, metrics and plots. It did not read GPS, model radio RSSI, fuse IMU data, or represent physical aircraft dynamics. Several README claims exceeded what the source proved.

## Baseline defects found

1. Temporary reference was selected by lowest drone ID, not by a GPS fix.
2. Reference initialization could bypass disconnected neighbor links by assigning remaining slots via fallback.
3. `formation_ready` could be set true after incomplete propagation.
4. Self-healing was nearest-agent attraction, not slot-loss detection/reassignment.
5. Collision summary summed close-pair observations across time steps, not unique collision events.
6. Recovery checked only remaining active drones and could trigger immediately after a loss.
7. The CLI exposed `random` although slot construction fell through to grid.
8. Velocity components were clipped independently; vector magnitude could exceed the limit.
9. CLI values such as zero `plot_every`, invalid loss IDs, and out-of-range loss steps were not validated.

## Corrections on the work branch

- Removed disconnected-graph fallback; `formation_ready` now requires successful slot delivery to all active drones.
- Reset slot/reference state before initialization to prevent stale assignments.
- Explicitly call the temporary reference simulated; no GPS input is claimed.
- Restrict the local healing heuristic to geometric neighbors inside communication-radius proxy.
- Cap velocity by vector norm rather than component-wise clipping.
- Require recovery threshold to persist for 10 consecutive steps and compute it over the survivor set; recovery is unavailable if survivor slot coverage is incomplete.
- Reject invalid drone loss IDs/steps, invalid counts, invalid plotting intervals, unsupported formation choices, and invalid physical scale parameters.
- Add `--seed` support for reproducible initialization.
- Add active-drone slot coverage to CSV metrics and summary output so partial assignment cannot be confused with full formation coverage.
- Clarify metric terminology and repository scope in README.

## Baseline demo observations

Unseeded baseline software runs completed successfully:
- Grid: 15 drones / 250 steps; final formation error 8.65; mean 10.88; minimum 7.03; summed close-pair observations 1,878.
- Circle: 12 drones / 200 steps; final error 13.63; mean 15.23; minimum 12.17; summed close-pair observations 1,427.
- Loss: 15 drones / 250 steps, drone 3 removed at step 80; final active count 14; baseline reported recovery at step 81 (+1), illustrating the premature-recovery defect.

These are single unseeded software runs, not statistically meaningful performance claims or flight validation.

## Regression test plan

The test suite covers disconnected propagation, repeat-initialization state reset, slot coverage, speed norm, persistent recovery, invalid loss IDs, unsupported patterns, invalid plot intervals, missing survivor slots, and non-finite numeric inputs. Run with `python -m pytest -q`. The branch CI result is recorded in PR #4.

## Remaining scope and risks

- The current proximity test is Euclidean simulation geometry, not actual radio connectivity or RSSI.
- The IMU/RSSI document is conceptual; there is no IMU, RSSI or EKF implementation in the simulator.
- No wind, aerodynamic model, battery, actuator constraints, packet loss, latency, bandwidth, localization drift, SITL or HIL is implemented.
- The local-neighbor attraction heuristic is not yet a formally verified distributed recovery protocol.
- This branch does not implement the new per-drone task verification / READY-signal state machine. That requirement is tracked separately in Trello pending specification.

## Change control

All modifications are on `edcs/audit-demo-2026-12-28`. The `main` branch must not be changed or merged without separate review and explicit authorization.
