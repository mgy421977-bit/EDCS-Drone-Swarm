#!/usr/bin/env python3
"""
EDCS - Emergent Drone Coordination System (prototype simulation)

Pipeline:
  1) Scatter drones (no prior formation)
  2) One-shot GPS: pick temporary reference
  3) Reference signal chains nearest-neighbor → assign formation slots
  4) Temporary reference role ends
  5) Motion = local rules only (potential field + self-healing + score gains)

Metrics:
  - mean formation error (distance to assigned slots)
  - near-collision count
  - self-healing recovery steps after loss
  - score log → edcs_metrics.csv

Usage:
    python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250
    python src/edcs_swarm_sim.py --drones 15 --loss 3 --loss_step 80 --steps 250
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from typing import List, Optional, Set

import matplotlib.pyplot as plt
import numpy as np

ALPHA = 0.6
BETA = 0.4
W_G, W_C, W_E = 0.5, 0.3, 0.2
W_F, W_N = 0.6, 0.4
K_REP0, K_COH0, K_GOAL0 = 1.5, 0.6, 0.8
GAMMA_R, GAMMA_C, GAMMA_G = 0.5, 0.7, 0.3
V_MAX = 3.0
SLOT_PULL = 1.1
NEAR_COLLISION_DIST = 3.0
RECOVERY_ERROR_THRESHOLD = 6.0


@dataclass
class Drone:
    position: np.ndarray
    velocity: np.ndarray
    id: int
    active: bool = True
    has_ref: bool = False
    slot: Optional[np.ndarray] = None


class EDCSSwarm:
    def __init__(
        self,
        n_drones: int = 15,
        formation: str = "grid",
        world_size: float = 100.0,
        neighbor_radius: float = 18.0,
        slot_spacing: float = 8.0,
        seed: Optional[int] = None,
    ):
        self.n_drones = n_drones
        self.world_size = world_size
        self.neighbor_radius = neighbor_radius
        self.formation = formation
        self.slot_spacing = slot_spacing
        self.rng = np.random.default_rng(seed)
        self.drones: List[Drone] = []
        self.history: List[List[np.ndarray]] = []
        self.score_log: List[dict] = []
        self.metrics_log: List[dict] = []
        self.ref_id: Optional[int] = None
        self.ref_active: bool = False
        self.chain_log: List[str] = []
        self.formation_ready: bool = False

        # Loss / recovery tracking
        self.loss_step: Optional[int] = None
        self.recovery_step: Optional[int] = None
        self.pre_loss_error: Optional[float] = None

        self._scatter_drones()

    def _scatter_drones(self):
        for i in range(self.n_drones):
            pos = self.rng.uniform(-35, 35, 2).astype(float)
            vel = self.rng.uniform(-0.5, 0.5, 2).astype(float)
            self.drones.append(Drone(position=pos, velocity=vel, id=i))

    def _build_slot_pattern(self) -> List[np.ndarray]:
        n = self.n_drones
        s = self.slot_spacing
        if self.formation == "circle":
            angles = np.linspace(0, 2 * np.pi, n, endpoint=False)
            r = max(12.0, s * n / (2 * np.pi))
            return [
                np.array([r * np.cos(a), r * np.sin(a)], dtype=float) for a in angles
            ]
        if self.formation == "random":
            # Reproducible random slot coordinates within the formation area.
            half_width = max(s, s * np.sqrt(n) / 2)
            return [
                self.rng.uniform(-half_width, half_width, 2).astype(float)
                for _ in range(n)
            ]
        side = int(np.ceil(np.sqrt(n)))
        slots = []
        for i in range(n):
            x = (i % side) * s - (side - 1) * s / 2
            y = (i // side) * s - (side - 1) * s / 2
            slots.append(np.array([x, y], dtype=float))
        return slots

    def run_reference_signal_init(self) -> None:
        active = [d for d in self.drones if d.active]
        if not active:
            return

        ref = min(active, key=lambda d: d.id)
        self.ref_id = ref.id
        self.ref_active = True
        ref.has_ref = True

        pattern = self._build_slot_pattern()
        origin = ref.position.copy()
        absolute_slots = [origin + p for p in pattern]
        ref.slot = absolute_slots[0].copy()

        self.chain_log.append(
            f"GPS one-shot: drone {ref.id} is temporary reference at {origin}"
        )

        informed: Set[int] = {ref.id}
        slot_queue = list(range(1, len(absolute_slots)))

        safety = 0
        while len(informed) < len(active) and slot_queue and safety < self.n_drones * 3:
            safety += 1
            progressed = False
            for carrier_id in list(informed):
                carrier = self.drones[carrier_id]
                if not carrier.active:
                    continue
                candidates = []
                for d in active:
                    if d.id in informed:
                        continue
                    dist = np.linalg.norm(carrier.position - d.position)
                    if dist < self.neighbor_radius * 1.5:
                        candidates.append((dist, d))
                if not candidates:
                    continue
                candidates.sort(key=lambda x: x[0])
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

        self.ref_active = False
        self.formation_ready = True
        self.chain_log.append(
            f"Reference role ended. Formation signal delivered to {len(informed)}/{len(active)} drones."
        )
        for line in self.chain_log:
            print(line)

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

    def self_healing(self, drone: Drone, neighbors: List[Drone]) -> np.ndarray:
        """Apply the healing pull using only the caller's current local neighbors."""
        if not drone.active or not neighbors:
            return np.zeros(2)
        closest = min(neighbors, key=lambda n: np.linalg.norm(drone.position - n.position))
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

    # ------------------------------------------------------------------
    # Metrics
    # ------------------------------------------------------------------
    def formation_error(self, exclude_ids: Optional[Set[int]] = None) -> float:
        """Mean slot error for active drones, optionally excluding selected IDs."""
        excluded = exclude_ids or set()
        errs = [
            float(np.linalg.norm(d.position - d.slot))
            for d in self.drones
            if d.active and d.id not in excluded and d.slot is not None
        ]
        return float(np.mean(errs)) if errs else 0.0

    def near_collision_count(self) -> int:
        active = [d for d in self.drones if d.active]
        count = 0
        for i, a in enumerate(active):
            for b in active[i + 1 :]:
                if np.linalg.norm(a.position - b.position) < NEAR_COLLISION_DIST:
                    count += 1
        return count

    def update(self, dt: float = 0.5, goal: Optional[np.ndarray] = None, step: int = 0):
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
            heal = self.self_healing(drone, neighbors)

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

        ferr = self.formation_error()
        ncoll = self.near_collision_count()

        if step_scores:
            entry = {
                "step": step,
                "mean_local": float(np.mean([s["local"] for s in step_scores])),
                "mean_group": float(np.mean([s["group"] for s in step_scores])),
                "mean_total": float(np.mean([s["total"] for s in step_scores])),
                "formation_error": ferr,
                "near_collisions": ncoll,
                "active": active_count,
            }
            self.score_log.append(entry)
            self.metrics_log.append(entry)

        # Recovery: after loss, when formation error falls back near pre-loss level
        if (
            self.loss_step is not None
            and self.recovery_step is None
            and step > self.loss_step
            and self.pre_loss_error is not None
        ):
            if ferr <= max(RECOVERY_ERROR_THRESHOLD, self.pre_loss_error * 1.15):
                self.recovery_step = step

    def simulate_drone_loss(self, drone_id: int, step: int):
        if not 0 <= drone_id < self.n_drones:
            raise ValueError(f"drone_id must be between 0 and {self.n_drones - 1}")
        target = self.drones[drone_id]
        if not target.active:
            raise ValueError(f"drone {drone_id} is already inactive")

        # Compare the same surviving cohort before and after the loss.
        self.pre_loss_error = self.formation_error(exclude_ids={drone_id})
        self.loss_step = step
        target.active = False
        print(
            f"⚠️  Drone {drone_id} disabled at step {step} "
            f"(survivor baseline formation error={self.pre_loss_error:.2f})"
        )

    def export_csv(self, path: str = "edcs_metrics.csv"):
        if not self.metrics_log:
            return
        keys = [
            "step",
            "mean_local",
            "mean_group",
            "mean_total",
            "formation_error",
            "near_collisions",
            "active",
        ]
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            for row in self.metrics_log:
                w.writerow({k: row.get(k) for k in keys})
        print(f"Metrics written: {path}")

    def summary_report(self) -> str:
        lines = []
        lines.append("=" * 60)
        lines.append("EDCS PROTOTYPE SUMMARY")
        lines.append("=" * 60)
        lines.append(f"Drones (start):     {self.n_drones}")
        lines.append(f"Formation pattern:  {self.formation}")
        lines.append(f"Temp GPS reference: #{self.ref_id} (role cleared after chain)")
        lines.append(f"Formation ready:    {self.formation_ready}")

        if self.metrics_log:
            final = self.metrics_log[-1]
            ferrs = [m["formation_error"] for m in self.metrics_log]
            colls = [m["near_collisions"] for m in self.metrics_log]
            lines.append(f"Final formation error: {final['formation_error']:.2f}")
            lines.append(f"Mean formation error:  {float(np.mean(ferrs)):.2f}")
            lines.append(f"Min formation error:   {float(np.min(ferrs)):.2f}")
            lines.append(f"Total near-collision events (sum): {int(np.sum(colls))}")
            lines.append(f"Final active drones:   {final['active']}")

        if self.loss_step is not None:
            lines.append(f"Loss step:             {self.loss_step}")
            lines.append(f"Survivor baseline error: {self.pre_loss_error:.2f}")
            if self.recovery_step is not None:
                lines.append(
                    f"Recovery step:         {self.recovery_step} "
                    f"(+{self.recovery_step - self.loss_step} steps)"
                )
            else:
                lines.append("Recovery step:         not reached within run")

        lines.append("Core: deterministic local rules — no AI learning, no permanent leader")
        lines.append("=" * 60)
        return "\n".join(lines)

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
                    label=(
                        "temp ref (init only)"
                        if drone.id == self.ref_id and step == 0
                        else None
                    ),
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
        ferr = self.formation_error()
        score_txt = ""
        if self.score_log:
            last = self.score_log[-1]
            score_txt = (
                f" | R={last['mean_total']:.2f} | form_err={ferr:.1f}"
            )

        plt.xlim(-self.world_size / 2, self.world_size / 2)
        plt.ylim(-self.world_size / 2, self.world_size / 2)
        plt.grid(True, alpha=0.3)
        plt.title(
            f"EDCS prototype — step {step} | Active {active_n}/{self.n_drones}"
            f"{score_txt}\n"
            f"GPS one-shot ref was #{self.ref_id}; no permanent leader"
        )
        plt.legend(loc="upper right")
        plt.tight_layout()
        plt.savefig(f"edcs_step_{step:04d}.png", dpi=150, bbox_inches="tight")
        plt.close()


def main():
    parser = argparse.ArgumentParser(description="EDCS Swarm Prototype")
    parser.add_argument("--drones", type=int, default=15)
    parser.add_argument(
        "--formation", type=str, default="grid", choices=["grid", "circle", "random"]
    )
    parser.add_argument("--steps", type=int, default=250)
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducible runs")
    parser.add_argument("--loss", type=int, default=None)
    parser.add_argument("--loss_step", type=int, default=80)
    parser.add_argument("--plot_every", type=int, default=25)
    parser.add_argument("--csv", type=str, default="edcs_metrics.csv")
    args = parser.parse_args()
    if args.drones < 1:
        parser.error("--drones must be at least 1")
    if args.steps < 0:
        parser.error("--steps must be 0 or greater")
    if args.plot_every < 1:
        parser.error("--plot_every must be at least 1")
    if args.loss is not None and not 0 <= args.loss < args.drones:
        parser.error("--loss must identify an existing drone (0-based ID)")
    if args.loss is not None and not 1 <= args.loss_step <= args.steps:
        parser.error("--loss_step must be between 1 and --steps when --loss is set")

    print("=" * 60)
    print("EDCS — Emergent Drone Coordination System (prototype)")
    print("Scatter → GPS one-shot → signal chain → local rules only")
    print("=" * 60)

    swarm = EDCSSwarm(n_drones=args.drones, formation=args.formation, seed=args.seed)
    goal = np.array([0.0, 40.0])

    print(f"\nDrones: {args.drones} | Formation: {args.formation} | Steps: {args.steps} | Seed: {args.seed}")
    if args.loss is not None:
        print(f"Loss test: drone {args.loss} at step {args.loss_step}")

    print("\n--- Reference signal initialization ---")
    swarm.run_reference_signal_init()
    print("--- Init done; temporary reference role cleared ---\n")

    swarm.plot(0, goal=goal)
    print(f"Step    0 | after chain (ref was #{swarm.ref_id}) | form_err={swarm.formation_error():.2f}")

    for step in range(1, args.steps + 1):
        if args.loss is not None and step == args.loss_step:
            swarm.simulate_drone_loss(args.loss, step)

        swarm.update(goal=goal, step=step)

        if step % args.plot_every == 0 or step == args.steps:
            swarm.plot(step, goal=goal)
            active_n = sum(d.active for d in swarm.drones)
            ferr = swarm.formation_error()
            msg = f"Step {step:4d} | Active: {active_n}/{args.drones} | form_err={ferr:.2f}"
            if swarm.score_log:
                s = swarm.score_log[-1]
                msg += f" | R={s['mean_total']:.2f} | near_coll={s['near_collisions']}"
            if swarm.recovery_step == step:
                msg += " | RECOVERED"
            print(msg)

    swarm.export_csv(args.csv)
    print("\n" + swarm.summary_report())
    print("Frames: edcs_step_*.png")


if __name__ == "__main__":
    main()
