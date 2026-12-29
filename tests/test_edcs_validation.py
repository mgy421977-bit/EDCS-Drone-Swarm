"""Focused regression tests for deterministic EDCS simulation inputs."""

import numpy as np

from src.edcs_swarm_sim import EDCSSwarm


def test_seed_reproduces_initial_drone_positions():
    first = EDCSSwarm(n_drones=8, formation="grid", seed=42)
    second = EDCSSwarm(n_drones=8, formation="grid", seed=42)

    for a, b in zip(first.drones, second.drones):
        np.testing.assert_array_equal(a.position, b.position)
        np.testing.assert_array_equal(a.velocity, b.velocity)


def test_different_seeds_change_initial_positions():
    first = EDCSSwarm(n_drones=8, seed=42)
    second = EDCSSwarm(n_drones=8, seed=43)

    assert any(
        not np.array_equal(a.position, b.position)
        for a, b in zip(first.drones, second.drones)
    )


def test_random_formation_is_seeded_and_has_one_slot_per_drone():
    first = EDCSSwarm(n_drones=12, formation="random", seed=7)
    second = EDCSSwarm(n_drones=12, formation="random", seed=7)

    first_slots = first._build_slot_pattern()
    second_slots = second._build_slot_pattern()

    assert len(first_slots) == 12
    for a, b in zip(first_slots, second_slots):
        np.testing.assert_array_equal(a, b)


def test_grid_and_circle_return_expected_slot_count():
    for formation in ("grid", "circle"):
        swarm = EDCSSwarm(n_drones=15, formation=formation, seed=1)
        assert len(swarm._build_slot_pattern()) == 15


def test_self_healing_uses_only_supplied_local_neighbors():
    swarm = EDCSSwarm(n_drones=3, neighbor_radius=5.0, seed=1)
    drone, local_neighbor, distant_drone = swarm.drones
    drone.position = np.array([0.0, 0.0])
    local_neighbor.position = np.array([2.0, 0.0])
    distant_drone.position = np.array([50.0, 0.0])

    force = swarm.self_healing(drone, [local_neighbor])

    np.testing.assert_allclose(force, np.array([0.6, 0.0]))


def test_survivor_baseline_excludes_failed_drone():
    swarm = EDCSSwarm(n_drones=3, seed=2)
    for drone in swarm.drones:
        drone.slot = drone.position.copy()
    swarm.drones[0].position = np.array([100.0, 100.0])

    baseline = swarm.formation_error(exclude_ids={0})
    swarm.simulate_drone_loss(0, step=10)

    assert baseline == 0.0
    assert swarm.pre_loss_error == baseline
    assert swarm.formation_error() == baseline


def test_drone_loss_rejects_unknown_or_already_inactive_drone():
    swarm = EDCSSwarm(n_drones=2, seed=3)

    try:
        swarm.simulate_drone_loss(2, step=1)
    except ValueError:
        pass
    else:
        raise AssertionError("unknown drone ID should raise ValueError")

    swarm.simulate_drone_loss(1, step=2)
    try:
        swarm.simulate_drone_loss(1, step=3)
    except ValueError:
        pass
    else:
        raise AssertionError("already inactive drone should raise ValueError")
