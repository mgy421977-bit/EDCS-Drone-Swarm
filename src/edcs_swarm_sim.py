#!/usr/bin/env python3
"""
EDCS - Emergent Drone Coordination System
Swarm simulation: Boids + Adaptive Potential Field + Self-Healing
+ Score-based adaptive gains (local + group incentives)

Requirements:
    pip install numpy matplotlib

Usage:
    python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 300
    python src/edcs_swarm_sim.py --drones 15 --loss 3 --loss_step 50 --steps 200
"""

import numpy as np
import matplotlib.pyplot as plt
import argparse
from dataclasses import dataclass
from typing import List, Optional


# ---------------------------------------------------------------------------
# Score / adaptation parameters (potential-game inspired, learning-free)
# ---------------------------------------------------------------------------
ALPHA = 0.6
BETA = 0.4

W_G, W_C, W_E = 0.5, 0.3, 0.2   # local: goal, collision, energy
W_F, W_N = 0.6, 0.4             # group: formation, neighbor ratio

K_REP0, K_COH0, K_GOAL0 = 1.5, 0.6, 0.8
GAMMA_R, GAMMA_C, GAMMA_G = 0.5, 0.7, 0.3

V_MAX = 3.0


@dataclass
class Drone:
    position: np.ndarray
    velocity: np.ndarray
    id: int
    active: bool = True


class EDCSSwarm:
    def __init__(
        self,
        n_drones: int = 15,
        formation: str = "grid",
        world_size: float = 100.0,
        neighbor_radius: float = 15.0,
    ):
        self.n_drones = n_drones
        self.world_size = world_size
        self.neighbor_radius = neighbor_radius
        self.formation = formation
        self.drones: List[Drone] = []
        self.history: List[List[np.ndarray]] = []
        self.score_log: List[dict] = []

        self._init_swarm()

    def _init_swarm(self):
        if self.formation == "grid":
            side = int(np.ceil(np.sqrt(self.n_drones)))
            positions = []
            for i in range(self.n_drones):
                x = (i % side) * 8 - (side * 4) / 2
                y = (i // side) * 8 - (side * 4) / 2
                positions.append(np.array([x, y], dtype=float))
        elif self.formation == "circle":
            angles = np.linspace(0, 2 * np.pi, self.n_drones, endpoint=False)
            radius = 20.0
            positions = [
                np.array([radius * np.cos(a), radius * np.sin(a)], dtype=float)
                for a in angles
            ]
        else:
            positions = [
                np.random.uniform(-30, 30, 2).astype(float) for _ in range(self.n_drones)
            ]

        for i, pos in enumerate(positions):
            vel = np.random.uniform(-1, 1, 2).astype(float)
            self.drones.append(Drone(position=pos, velocity=vel, id=i))

    def get_neighbors(self, drone: Drone) -> List[Drone]:
        neighbors = []
        for other in self.drones:
            if other.id != drone.id and other.active:
                dist = np.linalg.norm(drone.position - other.position)
                if dist < self.neighbor_radius:
                    neighbors.append(other)
        return neighbors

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
        avg_vel = np.mean([n.velocity for n in neighbors], axis=0)
        return avg_vel - drone.velocity

    def cohesion(self, drone: Drone, neighbors: List[Drone]) -> np.ndarray:
        if not neighbors:
            return np.zeros(2)
        center = np.mean([n.position for n in neighbors], axis=0)
        return center - drone.position

    def adaptive_potential_field(
        self,
        drone: Drone,
        neighbors: List[Drone],
        goal: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        force = np.zeros(2)
        if goal is not None:
            to_goal = goal - drone.position
            dist = np.linalg.norm(to_goal)
            if dist > 0:
                force += 0.8 * to_goal / dist
        for n in neighbors:
            diff = drone.position - n.position
            dist = np.linalg.norm(diff)
            if 0 < dist < self.neighbor_radius:
                force += 1.5 * diff / (dist ** 2)
        return force

    def self_healing(self, drone: Drone) -> np.ndarray:
        if not drone.active:
            return np.zeros(2)
        active_neighbors = [
            d for d in self.drones if d.id != drone.id and d.active
        ]
        if not active_neighbors:
            return np.zeros(2)
        distances = [
            np.linalg.norm(drone.position - n.position) for n in active_neighbors
        ]
        closest = active_neighbors[int(np.argmin(distances))]
        return 0.3 * (closest.position - drone.position)

    # ------------------------------------------------------------------
    # Score layer (local + group)
    # ------------------------------------------------------------------
    def local_score(
        self,
        drone: Drone,
        goal: Optional[np.ndarray],
        neighbors: List[Drone],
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

        speed = np.linalg.norm(drone.velocity)
        r_energy = 1.0 - min(1.0, speed / V_MAX)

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
        new_velocities = []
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
            r_total = ALPHA * r_loc + BETA * r_grp
            step_scores.append({"local": r_loc, "group": r_grp, "total": r_total})

            k_rep, k_coh, k_goal = self.adaptive_gains(r_loc, r_grp)

            sep = self.separation(drone, neighbors)
            ali = self.alignment(drone, neighbors)
            coh = self.cohesion(drone, neighbors)
            pot = self.adaptive_potential_field(drone, neighbors, goal)
            heal = self.self_healing(drone)

            total_force = (
                k_rep * sep
                + 0.8 * ali
                + k_coh * coh
                + k_goal * pot
                + 0.4 * heal
            )

            new_vel = drone.velocity + total_force * dt
            new_vel = np.clip(new_vel, -V_MAX, V_MAX)
            new_velocities.append(new_vel)

        for i, drone in enumerate(self.drones):
            if drone.active:
                drone.velocity = new_velocities[i]
                drone.position = drone.position + drone.velocity * dt
                drone.position = np.clip(
                    drone.position,
                    -self.world_size / 2,
                    self.world_size / 2,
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
                plt.scatter(
                    drone.position[0],
                    drone.position[1],
                    c="blue",
                    s=200,
                    marker="o",
                    edgecolors="black",
                )
                plt.text(
                    drone.position[0],
                    drone.position[1] + 3,
                    str(drone.id),
                    ha="center",
                    fontsize=9,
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
                    alpha=0.3,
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
                f" | R_loc={last['mean_local']:.2f}"
                f" R_grp={last['mean_group']:.2f}"
            )

        plt.xlim(-self.world_size / 2, self.world_size / 2)
        plt.ylim(-self.world_size / 2, self.world_size / 2)
        plt.grid(True, alpha=0.3)
        plt.title(
            f"EDCS Swarm — step {step}\n"
            f"Active: {active_n}/{self.n_drones}{score_txt}"
        )
        plt.legend()
        plt.tight_layout()
        plt.savefig(f"edcs_step_{step:04d}.png", dpi=150, bbox_inches="tight")
        plt.close()


def main():
    parser = argparse.ArgumentParser(description="EDCS Swarm Simulation")
    parser.add_argument("--drones", type=int, default=15)
    parser.add_argument(
        "--formation", type=str, default="grid", choices=["grid", "circle", "random"]
    )
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--loss", type=int, default=None)
    parser.add_argument("--loss_step", type=int, default=50)
    parser.add_argument("--plot_every", type=int, default=20)
    args = parser.parse_args()

    print("=" * 60)
    print("EDCS - Emergent Drone Coordination System")
    print("Boids + Potential Field + Self-Healing + Score-adaptive gains")
    print("=" * 60)

    swarm = EDCSSwarm(n_drones=args.drones, formation=args.formation)
    goal = np.array([0.0, 40.0])

    print(f"\nDrones: {args.drones}")
    print(f"Formation: {args.formation}")
    print(f"Steps: {args.steps}")
    if args.loss is not None:
        print(f"Drone {args.loss} will be disabled at step {args.loss_step}")
    print("\nSimulation starting...\n")

    for step in range(args.steps):
        if args.loss is not None and step == args.loss_step:
            swarm.simulate_drone_loss(args.loss)

        swarm.update(goal=goal)

        if step % args.plot_every == 0:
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
