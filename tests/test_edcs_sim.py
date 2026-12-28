import numpy as np
import pytest

from src.edcs_swarm_sim import EDCSSwarm, V_MAX, RECOVERY_STABLE_STEPS


def separated_swarm():
    swarm = EDCSSwarm(n_drones=3, formation="grid", neighbor_radius=1.0)
    swarm.drones[0].position = np.array([0.0, 0.0])
    swarm.drones[1].position = np.array([20.0, 20.0])
    swarm.drones[2].position = np.array([-20.0, -20.0])
    return swarm


def test_disconnected_graph_does_not_falsely_initialize():
    swarm = separated_swarm()
    swarm.run_reference_signal_init()
    assert not swarm.formation_ready
    assert sum(d.slot is not None for d in swarm.drones) == 1
    assert swarm.slot_coverage() == pytest.approx(1 / 3)


def test_velocity_norm_is_limited():
    swarm = EDCSSwarm(n_drones=4, formation="grid")
    for d in swarm.drones:
        d.slot = d.position.copy()
        d.velocity = np.array([3.0, 3.0])
    swarm.update(goal=None, step=1)
    assert all(np.linalg.norm(d.velocity) <= V_MAX + 1e-9 for d in swarm.drones)


def test_recovery_needs_stable_window():
    swarm = EDCSSwarm(n_drones=2)
    for d in swarm.drones:
        d.slot = d.position.copy()
        d.velocity = np.zeros(2)
    swarm.simulate_drone_loss(1, step=5)
    for step in range(6, 6 + RECOVERY_STABLE_STEPS - 1):
        swarm.update(goal=None, step=step)
        assert swarm.recovery_step is None
    swarm.update(goal=None, step=6 + RECOVERY_STABLE_STEPS - 1)
    assert swarm.recovery_step == 15


def test_recovery_unavailable_for_incomplete_survivor_slots():
    swarm = separated_swarm()
    swarm.run_reference_signal_init()
    swarm.simulate_drone_loss(2, step=1)
    assert not swarm.recovery_tracking_available
    for step in range(2, 25):
        swarm.update(goal=None, step=step)
    assert swarm.recovery_step is None


def test_invalid_loss_id_is_rejected():
    swarm = EDCSSwarm(n_drones=3)
    with pytest.raises(ValueError):
        swarm.simulate_drone_loss(99, step=3)


def test_cli_rejects_random_formation():
    import subprocess, sys
    result = subprocess.run([sys.executable, "src/edcs_swarm_sim.py", "--formation", "random"],
                            capture_output=True, text=True)
    assert result.returncode != 0
    assert "invalid choice" in result.stderr


def test_cli_rejects_zero_plot_interval():
    import subprocess, sys
    result = subprocess.run([sys.executable, "src/edcs_swarm_sim.py", "--plot_every", "0"],
                            capture_output=True, text=True)
    assert result.returncode != 0
    assert "--plot_every must be greater than zero" in result.stderr

def test_missing_slots_cannot_trigger_recovery():
    swarm = EDCSSwarm(n_drones=3, formation="grid", neighbor_radius=1.0)
    swarm.drones[0].position = np.array([0.0, 0.0])
    swarm.drones[1].position = np.array([20.0, 20.0])
    swarm.drones[2].position = np.array([-20.0, -20.0])
    swarm.run_reference_signal_init()
    assert swarm.formation_ready is False
    swarm.simulate_drone_loss(2, step=1)
    assert swarm.recovery_tracking_available is False
    for step in range(2, 25):
        swarm.update(goal=None, step=step)
    assert swarm.recovery_step is None

def test_reinitialization_clears_stale_slots_and_reference_state():
    swarm = EDCSSwarm(n_drones=3, neighbor_radius=10.0)
    for i, drone in enumerate(swarm.drones):
        drone.position = np.array([float(i), 0.0])
    swarm.run_reference_signal_init()
    assert swarm.formation_ready
    assert all(drone.slot is not None for drone in swarm.drones)

    swarm.drones[1].position = np.array([100.0, 100.0])
    swarm.drones[2].position = np.array([-100.0, -100.0])
    swarm.run_reference_signal_init()

    assert not swarm.formation_ready
    assert sum(drone.slot is not None for drone in swarm.drones) == 1
    assert sum(drone.has_ref for drone in swarm.drones) == 1
    assert len(swarm.chain_log) == 2


def test_update_rejects_non_finite_dt():
    swarm = EDCSSwarm(n_drones=2)
    with pytest.raises(ValueError, match="finite and positive"):
        swarm.update(dt=float("nan"))


def test_constructor_rejects_non_finite_scale():
    with pytest.raises(ValueError, match="finite and positive"):
        EDCSSwarm(n_drones=2, world_size=float("inf"))


def test_slot_coverage_tracks_only_active_assigned_drones():
    swarm = EDCSSwarm(n_drones=3)
    for drone in swarm.drones:
        drone.slot = drone.position.copy()
    swarm.drones[2].active = False
    assert swarm.slot_coverage() == pytest.approx(1.0)
    swarm.drones[1].slot = None
    assert swarm.slot_coverage() == pytest.approx(0.5)
