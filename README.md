# EDCS – Emergent Drone Coordination System

**Fully Decentralized, Self-Healing Drone Swarm Architecture**  
**Vitavolt Global Enerji | Technology Portfolio**

EDCS is a research architecture for completely decentralized drone swarm coordination. The design aims to support autonomous formation, resilient operation, and automatic recovery without a permanent central command node.

It is intended for environments where GPS may be intermittent or denied, communication may be degraded, and individual drones may be lost. These conditions are treated as **design objectives** evaluated in simulation; they are not presented as field-proven operational results.

**Software prototype status (17 December 2026):** ready for demo runs.  
Pipeline: scatter → one-shot GPS reference → nearest-neighbor signal chain → local rules only.  
Metrics: formation error, near-collisions, recovery time after loss, CSV export.

---

## Design principle (commands & GPS)

EDCS does **not** issue complex per-drone orders (“you are #3, go to this coordinate”).
Each unit follows only local deterministic rules: separation, cohesion, goal pull, and self-healing.

**GPS is used once:**
1. The first unit with a reliable fix becomes a **temporary reference**.
2. It broadcasts formation pattern + scale to the nearest neighbor (highest RSSI).
3. The signal chains through the swarm and initializes the formation.
4. After that, **no permanent leader, no central beacon, and no continuous GPS** are required for motion or coordination.

Everything after initialization is local math. No AI learning in the core loop.

---

## IMU + RSSI Fusion (New – AirPods-inspired)

Inspired by the low-latency IMU-based head tracking in Apple AirPods (accelerometer + gyroscope + sensor fusion), EDCS can be extended with onboard MEMS IMU data for better relative state estimation.

**Key idea:**
- Each drone runs short-term inertial odometry (1–3 s horizon).
- Neighbors exchange compact IMU packets (~20–40 bytes @ 10–20 Hz): orientation (quaternion or yaw) + velocity delta.
- Local EKF / complementary filter fuses **RSSI distance** + **IMU relative motion**.
- Reference Signal periodically resets accumulated drift (yaw + position offset).

**Benefits:**
- Tighter formation holding (especially under wind).
- Faster and more accurate self-healing (direction-aware).
- Better APF force computation (distance + bearing).
- Still fully decentralized and low-bandwidth.

Detailed mathematical model and integration pseudo-code: see `docs/IMU_RSSI_Fusion.md`.

---

## Quick Start

```bash
git clone https://github.com/mgy421977-bit/EDCS-Drone-Swarm.git
cd EDCS-Drone-Swarm
pip install -r requirements.txt
python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 250
```

### Useful options

```bash
# Self-healing test + metrics
python src/edcs_swarm_sim.py --drones 15 --loss 3 --loss_step 80 --steps 250

# Circle pattern
python src/edcs_swarm_sim.py --drones 12 --formation circle --steps 200

# Custom metrics file
python src/edcs_swarm_sim.py --drones 15 --steps 250 --csv edcs_metrics.csv
```

**Outputs**
- `edcs_step_XXXX.png` — frames  
- `edcs_metrics.csv` — step, scores, formation error, near-collisions, active count  
- Console end summary — recovery time if `--loss` was used  

---

## Research Identity & Links

EDCS is a **research / simulation prototype**. It is **not** an operational or certified military/defense system.

| Resource | URL |
|----------|-----|
| EDCS project page | https://vitavoltglobal.com/edcs.html |
| EDCS research page | https://vitavoltglobal.com/research/edcs.html |
| Vitavolt Research | https://vitavoltglobal.com/research/ |
| This repository | https://github.com/mgy421977-bit/EDCS-Drone-Swarm |

---

## Investor Materials

Investor briefing materials (technical dossier and overview video) for EDCS 2.0 are available on request.  
These materials describe the intended architecture and research targets. Performance figures in external briefings are design objectives under evaluation; they are not field-proven results of this repository.

Contact: info@vitavoltglobal.com

Highway / autonomous road research remains a separate algorithm study (see issue #3). No vehicle control integration is present in this codebase.

---

## Core Value Proposition

Most existing drone swarm systems rely on centralized command-and-control. This creates critical weaknesses:

- Single point of failure
- High communication overhead
- Limited scalability
- Vulnerability to GPS jamming and spoofing

**EDCS addresses these as design objectives** (evaluated in 2D simulation):

1. **Reference Signal Propagation** – One-shot GPS + nearest-neighbor chain to initialize formation  
2. **Adaptive Artificial Potential Fields** – Collision-avoiding local motion  
3. **Distributed Self-Healing** – Recovery after unit loss without a central replan  
4. **Score-based adaptive gains** – Local + group incentives adjust force weights (learning-free)

---

## Key Technical Features (Design / Simulation)

| Feature | Description |
|--------|-------------|
| Fully Decentralized | No permanent central command or leader |
| GPS one-shot only | Temporary reference for initial formation only |
| No central beacon | After init, motion is local rules only |
| Self-Healing (sim) | Reformation after simulated drone loss |
| Score-adaptive gains | Local/group scores modulate force weights |
| Prototype metrics | Formation error, near-collisions, recovery steps, CSV |
| Deterministic core | No neural net / MARL required |

---

## Core Algorithms

### 1. Reference Signal Propagation (GPS once)
Temporary reference → nearest-neighbor chain → slot assignment → reference role ends.

### 2. Adaptive Artificial Potential Fields

```text
F = F_rep + F_coh + F_goal (+ slot pull after init)
```

### 3. Distributed Self-Healing
Missing neighbor → local response → swarm reforms without central command.

### 4. Score-based Adaptive Gains

```text
R_i = α · R_local + β · R_group
K_rep  = K_rep0  · (1 + γ_r · (1 − R_local))
K_coh  = K_coh0  · (1 + γ_c · (1 − R_group))
K_goal = K_goal0 · (1 + γ_g · R_local)
```

---

## Intended Application Domains (Research Targets)

- Agricultural spraying  
- Disaster response & search-and-rescue  
- Area scanning & security  
- UAV coordination research  
- Corridor / infrastructure monitoring concepts  

Candidate domains only — not field-validated deployments.

---

## Development Status

| Stage | Status |
|------|--------|
| Conceptual architecture | Completed |
| Mathematical model | Defined |
| 2D software prototype | **Ready** (2026-12-17) |
| Reference-signal init in code | Implemented |
| Score-based adaptive gains | Implemented |
| Metrics + CSV + recovery report | Implemented |
| Hardware prototype | Planned |
| UWB integration | Planned |
| Field trials | Planned |
| IMU + RSSI fusion | Conceptual (docs added) |

---

## Repository Structure

```text
EDCS-Drone-Swarm/
├── src/
│   └── edcs_swarm_sim.py      # Full prototype simulation
├── docs/
│   └── IMU_RSSI_Fusion.md     # IMU fusion model & pseudo-code
├── EDCS_Makale.pdf
├── EDCS_Technical_Presentation.pptx
├── requirements.txt
├── LICENSE
└── README.md
```

---

## Anne AI Context

EDCS is part of Vitavolt’s broader portfolio that also includes **ANNE**. Long-term research may explore links between ethical multi-agent principles and physical swarms. EDCS core coordination does **not** depend on AI learning.

---

## Collaboration & Funding

Open to technical collaboration, research partnerships, pilot projects, and funding discussions.

---

## Contact

**Mustafa Gökhan Yılmaz**  
Co-founder & Technology Lead  
Vitavolt Global Enerji İnşaat Taahüt Ltd. Şti.  
İzmir, Türkiye  

GitHub: [github.com/mgy421977-bit/EDCS-Drone-Swarm](https://github.com/mgy421977-bit/EDCS-Drone-Swarm)

---

*EDCS — research architecture for resilient decentralized swarm coordination (simulation prototype).*
