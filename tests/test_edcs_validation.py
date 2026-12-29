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
