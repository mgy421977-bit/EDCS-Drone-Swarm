#!/usr/bin/env python3
"""
EDCS - Emergent Drone Coordination System

Pipeline:
  1) Scatter drones (no prior formation)
  2) One-shot GPS: pick temporary reference
  3) Reference signal chains nearest-neighbor → assign formation slots
  4) Temporary reference role ends
  5) Motion = local rules only (potential field + self-healing + score gains)

No permanent leader. No continuous GPS. No complex per-drone orders.

Usage:
    python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250
    python src/edcs_swarm_sim.py --drones 15 --loss 3 --loss_step 80 --steps 250
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set

import matplotlib.pyplot as plt
import numpy as np

# ---------------------------------------------------------------------------
# Score / adaptation parameters (deterministic, learning-free)
# ---------------------------------------------------------------------------
ALPHA = 0.6
BETA = 0.4
W_G, W_C, W_E = 0.5, 0.3, 0.2
W_F, W_N = 0.6, 0.4
K_REP0, K_COH0, K_GOAL0 = 1.5, 0.6, 0.8
GAMMA_R, GAMMA_C, GAMMA_G = 0.5, 0.7, 0.3
V_MAX = 3.0
SLOT_PULL = 1.1  # pull toward assigned formation slot after init


@dataclass
class Drone:
    position: np.ndarray
    velocity: np.ndarray
    id: int
    active: bool = True
    has_ref: bool = False          # received reference signal
    slot: Optional[np.ndarray] = None  # assigned formation slot (local target)


class EDCSSwarm:
    def __init__(
        self,
        n_drones: int = 15,
        formation: str = "grid",
        world_size: float = 100.0,
        neighbor_radius: float = 18.0,
        slot_spacing: float = 8.0,
    ):
        self.n_drones = n_drones
        self.world_size = world_size
        self.neighbor_radius = neighbor_radius
        self.formation = formation
        self.slot_spacing = slot_spacing
        self.drones: List[Drone] = []
        self.history: List[List[np.ndarray]] = []
        self.score_log: List[dict] = []
        self.ref_id: Optional[int] = None
        self.ref_active: bool = False  # True only during chain phase
        self.chain_log: List[str] = []
        self.formation_ready: bool = False

        self._scatter_drones()

    # ------------------------------------------------------------------
    # 1) Scatter — no prior formation knowledge
    # ------------------------------------------------------------------
    def _scatter_drones(self):
        for i in range(self.n_drones):
            pos = np.random.uniform(-35, 35, 2).astype(float)
            vel = np.random.uniform(-0.5, 0.5, 2).astype(float)
            self.drones.append(Drone(position=pos, velocity=vel, id=i))

    # ------------------------------------------------------------------
    # Desired formation slots (relative pattern only)
    # ------------------------------------------------------------------
    def _build_slot_pattern(self) -> List[np.ndarray]:
        n = self.n_drones
        s = self.slot_spacing
        if self.formation == "circle":
            angles = np.linspace(0, 2 * np.pi, n, endpoint=False)
            r = max(12.0, s * n / (2 * np.pi))
            return [
                np.array([r * np.cos(a), r * np.sin(a)], dtype=float) for a in angles
            ]
        # default grid
        side = int(np.ceil(np.sqrt(n)))
        slots = []
        for i in range(n):
            x = (i % side) * s - (side - 1) * s / 2
            y = (i // side) * s - (side - 1) * s / 2
            slots.append(np.array([x, y], dtype=float))
        return slots

    # ------------------------------------------------------------------
    # 2–3) One-shot GPS + reference signal chain
    # ------------------------------------------------------------------
    def run_reference_signal_init(self) -> None:
        """
        GPS once: pick temporary reference (lowest id among active as proxy
        for 'first with reliable fix'). Broadcast formation pattern by
        nearest-neighbor chain (highest RSSI = closest). Then drop role.
        """
        active = [d for d in self.drones if d.active]
        if not active:
            return

        # One-shot "GPS fix" → temporary reference
        ref = min(active, key=lambda d: d.id)
        self.ref_id = ref.id
        self.ref_active = True
        ref.has_ref = True

        pattern = self._build_slot_pattern()
        # Anchor pattern on reference position at init time
        origin = ref.position.copy()
        absolute_slots = [origin + p for p in pattern]

        # Reference keeps slot 0 (its current area as anchor)
        ref.slot = absolute_slots[0].copy()

        self.chain_log.append(
            f"GPS one-shot: drone {ref.id} is temporary reference at {origin}"
        )

        informed: Set[int] = {ref.id}
        slot_queue = list(range(1, len(absolute_slots)))  # remaining slots

        # Nearest-neighbor chain until all have the signal
        safety = 0
        while len(informed) < len(active) and slot_queue and safety < self.n_drones * 3:
            safety += 1
            progressed = False
            for carrier_id in list(informed):
                carrier = self.drones[carrier_id]
                if not carrier.active:
                    continue
                # Candidates without signal, in radio range
                candidates = []
                for d in active:
                    if d.id in informed:
                        continue
                    dist = np.linalg.norm(carrier.position - d.position)
                    if dist < self.neighbor_radius * 1.5:  # slightly wider for init
                        candidates.append((dist, d))
                if not candidates:
                    continue
                candidates.sort(key=lambda x: x[0])  # closest = highest RSSI
                _, nxt = candidates[0]
                if not slot_queue:
                    break
                slot_idx = slot_queue.pop(0)
                nxt.has_ref = True
                nxt.slot = absolute_slots[slot_idx].copy()
                informed.add(nxt.id)
                self.chain_log.append(
                    f"  chain: {carrier.id} → {nxt.id} (slot {slot_idx}, d={candidates[0][0]:.1f})"
                )
                progressed = True
            if not progressed:
                # expand: any informed can try again with larger range
                for carrier_id in list(informed):
                    carrier = self.drones[carrier_id]
                    for d in active:
                        if d.id in informed or not slot_queue:
                            continue
                        slot_idx = slot_queue.pop(0)
                        d.has_ref = True
                        d.slot = absolute_slots[slot_idx].copy()
                        informed.add(d.id)
                        self.chain_log.append(
                            f"  chain(fallback): {carrier.id} → {d.id} (slot {slot_idx})"
                        )

        # Temporary reference role ends — no permanent leader
        self.ref_active = False
        self.formation_ready = True
        self.chain_log.append(
            f"Reference role ended. Formation signal delivered to {len(informed)}/{len(active)} drones."
        )
        for line in self.chain_log:
            print(line)

    # ------------------------------------------------------------------
    # Local sensing / forces
    # ------------------------------------------------------------------
    def get_neighbors(self, drone: Drone) -> List[Drone]:
        out = []
        for other in self.drones:
            if other.id != drone.id and other.active:
                if np.linalg.norm(drone.position - other.position) < self.neighbor_radius:
                    out.append(other)
        return out

    def separation(self, drone: Drone, neighbors: List[Drone]) -> np.ndarray:
        if not neighbors:
            return np.zeros(2)
        force = np.zeros(2)
        for n in neighbors:
            diff = drone.position - n.position
            dist = np.linalg.norm(diff)
            if dist > 0:
                force += diff / (dist ** 2)
        return force

    def alignment(self, drone: Drone, neighbors: List[Drone]) -> np.ndarray:
        if not neighbors:
            return np.zeros(2)
        return np.mean([n.velocity for n in neighbors], axis=0) - drone.velocity

    def cohesion(self, drone: Drone, neighbors: List[Drone]) -> np.ndarray:
        if not neighbors:
            return np.zeros(2)
        return np.mean([n.position for n in neighbors], axis=0) - drone.position

    def slot_force(self, drone: Drone) -> np.ndarray:
        """Pull toward assigned formation slot (from reference chain)."""
        if drone.slot is None:
            return np.zeros(2)
        delta = drone.slot - drone.position
        dist = np.linalg.norm(delta)
        if dist < 1e-6:
            return np.zeros(2)
        return SLOT_PULL * delta / max(dist, 1.0)

    def goal_force(self, drone: Drone, goal: Optional[np.ndarray]) -> np.ndarray:
        if goal is None:
            return np.zeros(2)
        delta = goal - drone.position
        dist = np.linalg.norm(delta)
        if dist < 1e-6:
            return np.zeros(2)
        return 0.8 * delta / dist

    def self_healing(self, drone: Drone) -> np.ndarray:
        if not drone.active:
            return np.zeros(2)
        active_neighbors = [d for d in self.drones if d.id != drone.id and d.active]
        if not active_neighbors:
            return np.zeros(2)
        distances = [np.linalg.norm(drone.position - n.position) for n in active_neighbors]
        closest = active_neighbors[int(np.argmin(distances))]
        return 0.3 * (closest.position - drone.position)

    def local_score(
        self, drone: Drone, goal: Optional[np.ndarray], neighbors: List[Drone]
    ) -> float:
        if goal is not None:
            d_goal = np.linalg.norm(drone.position - goal)
            r_goal = 1.0 - min(1.0, d_goal / 80.0)
        else:
            r_goal = 0.5
        n_close = sum(
            1
            for n in neighbors
            if np.linalg.norm(drone.position - n.position) < self.neighbor_radius * 0.4
        )
        r_coll = 1.0 - min(1.0, n_close / 3.0)
        r_energy = 1.0 - min(1.0, np.linalg.norm(drone.velocity) / V_MAX)
        return W_G * r_goal + W_C * r_coll + W_E * r_energy

    def group_score(
        self,
        neighbors: List[Drone],
        active_count: int,
        formation_center: Optional[np.ndarray],
    ) -> float:
        N = max(1, active_count)
        r_neighbors = len(neighbors) / N
        if neighbors and formation_center is not None:
            dists = [np.linalg.norm(n.position - formation_center) for n in neighbors]
            sigma = float(np.std(dists)) if len(dists) > 1 else 0.0
            r_form = 1.0 - min(1.0, sigma / 20.0)
        else:
            r_form = 0.5
        return W_F * r_form + W_N * r_neighbors

    def adaptive_gains(self, r_local: float, r_group: float):
        k_rep = K_REP0 * (1.0 + GAMMA_R * (1.0 - r_local))
        k_coh = K_COH0 * (1.0 + GAMMA_C * (1.0 - r_group))
        k_goal = K_GOAL0 * (1.0 + GAMMA_G * r_local)
        return k_rep, k_coh, k_goal

    def update(self, dt: float = 0.5, goal: Optional[np.ndarray] = None):
        new_velocities: List[np.ndarray] = []
        step_scores = []

        active = [d for d in self.drones if d.active]
        active_count = len(active)
        center = (
            np.mean([d.position for d in active], axis=0) if active_count else None
        )

        for drone in self.drones:
            if not drone.active:
                new_velocities.append(np.zeros(2))
                continue

            neighbors = self.get_neighbors(drone)
            r_loc = self.local_score(drone, goal, neighbors)
            r_grp = self.group_score(neighbors, active_count, center)
            step_scores.append(
                {"local": r_loc, "group": r_grp, "total": ALPHA * r_loc + BETA * r_grp}
            )
            k_rep, k_coh, k_goal = self.adaptive_gains(r_loc, r_grp)

            sep = self.separation(drone, neighbors)
            ali = self.alignment(drone, neighbors)
            coh = self.cohesion(drone, neighbors)
            slot = self.slot_force(drone)
            g = self.goal_force(drone, goal)
            heal = self.self_healing(drone)

            # Local rules only — no central orders
            total_force = (
                k_rep * sep
                + 0.7 * ali
                + k_coh * coh
                + 1.0 * slot
                + k_goal * g
                + 0.4 * heal
            )

            new_vel = np.clip(drone.velocity + total_force * dt, -V_MAX, V_MAX)
            new_velocities.append(new_vel)

        for i, drone in enumerate(self.drones):
            if drone.active:
                drone.velocity = new_velocities[i]
                drone.position = drone.position + drone.velocity * dt
                drone.position = np.clip(
                    drone.position, -self.world_size / 2, self.world_size / 2
                )

        self.history.append([d.position.copy() for d in self.drones])
        if step_scores:
            self.score_log.append(
                {
                    "mean_local": float(np.mean([s["local"] for s in step_scores])),
                    "mean_group": float(np.mean([s["group"] for s in step_scores])),
                    "mean_total": float(np.mean([s["total"] for s in step_scores])),
                }
            )

    def simulate_drone_loss(self, drone_id: int):
        for drone in self.drones:
            if drone.id == drone_id:
                drone.active = False
                print(f"⚠️  Drone {drone_id} disabled (Self-Healing test)")
                break

    def plot(self, step: int, goal: Optional[np.ndarray] = None):
        plt.figure(figsize=(10, 10))

        for drone in self.drones:
            if drone.active:
                color = "orange" if drone.id == self.ref_id else "blue"
                plt.scatter(
                    drone.position[0],
                    drone.position[1],
                    c=color,
                    s=200,
                    marker="o",
                    edgecolors="black",
                    label="temp ref (init only)" if drone.id == self.ref_id and step == 0 else None,
                )
                plt.text(
                    drone.position[0],
                    drone.position[1] + 2.5,
                    str(drone.id),
                    ha="center",
                    fontsize=9,
                )
                if drone.slot is not None:
                    plt.plot(
                        [drone.position[0], drone.slot[0]],
                        [drone.position[1], drone.slot[1]],
                        "b:",
                        alpha=0.25,
                        linewidth=1,
                    )
            else:
                plt.scatter(
                    drone.position[0],
                    drone.position[1],
                    c="red",
                    s=200,
                    marker="x",
                    linewidths=3,
                )

        for drone in self.drones:
            if not drone.active:
                continue
            for n in self.get_neighbors(drone):
                plt.plot(
                    [drone.position[0], n.position[0]],
                    [drone.position[1], n.position[1]],
                    "g--",
                    alpha=0.25,
                    linewidth=1,
                )

        if goal is not None:
            plt.scatter(
                goal[0],
                goal[1],
                c="green",
                s=300,
                marker="*",
                edgecolors="black",
                linewidths=2,
                label="Goal",
            )

        active_n = sum(d.active for d in self.drones)
        score_txt = ""
        if self.score_log:
            last = self.score_log[-1]
            score_txt = (
                f" | R_loc={last['mean_local']:.2f} R_grp={last['mean_group']:.2f}"
            )

        plt.xlim(-self.world_size / 2, self.world_size / 2)
        plt.ylim(-self.world_size / 2, self.world_size / 2)
        plt.grid(True, alpha=0.3)
        plt.title(
            f"EDCS — step {step} | Active {active_n}/{self.n_drones}"
            f"{' | formation ready' if self.formation_ready else ''}"
            f"{score_txt}\n"
            f"GPS one-shot ref was #{self.ref_id}; no permanent leader"
        )
        plt.legend(loc="upper right")
        plt.tight_layout()
        plt.savefig(f"edcs_step_{step:04d}.png", dpi=150, bbox_inches="tight")
        plt.close()


def main():
    parser = argparse.ArgumentParser(description="EDCS Swarm Simulation")
    parser.add_argument("--drones", type=int, default=15)
    parser.add_argument(
        "--formation", type=str, default="grid", choices=["grid", "circle", "random"]
    )
    parser.add_argument("--steps", type=int, default=250)
    parser.add_argument("--loss", type=int, default=None)
    parser.add_argument("--loss_step", type=int, default=80)
    parser.add_argument("--plot_every", type=int, default=25)
    args = parser.parse_args()

    print("=" * 60)
    print("EDCS — Emergent Drone Coordination System")
    print("1) Scatter  2) GPS one-shot ref  3) Signal chain  4) Local rules only")
    print("=" * 60)

    swarm = EDCSSwarm(n_drones=args.drones, formation=args.formation)
    goal = np.array([0.0, 40.0])

    print(f"\nDrones: {args.drones} | Formation pattern: {args.formation}")
    print(f"Steps: {args.steps}")
    if args.loss is not None:
        print(f"Loss test: drone {args.loss} at step {args.loss_step}")

    print("\n--- Reference signal initialization ---")
    swarm.run_reference_signal_init()
    print("--- Init done; temporary reference role cleared ---
")

    swarm.plot(0, goal=goal)
    print(f"Step    0 | snapshot after chain (ref was #{swarm.ref_id})")

    for step in range(1, args.steps + 1):
        if args.loss is not None and step == args.loss_step:
            swarm.simulate_drone_loss(args.loss)

        swarm.update(goal=goal)

        if step % args.plot_every == 0 or step == args.steps:
            swarm.plot(step, goal=goal)
            active_n = sum(d.active for d in swarm.drones)
            msg = f"Step {step:4d} | Active: {active_n}/{args.drones}"
            if swarm.score_log:
                s = swarm.score_log[-1]
                msg += (
                    f" | R_loc={s['mean_local']:.2f}"
                    f" R_grp={s['mean_group']:.2f}"
                    f" R={s['mean_total']:.2f}"
                )
            print(msg)

    print("\n" + "=" * 60)
    print("Done. Frames: edcs_step_*.png")
    print("=" * 60)


if __name__ == "__main__":
    main()
