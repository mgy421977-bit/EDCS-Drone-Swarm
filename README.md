# EDCS – Emergent Drone Coordination System

**Fully Decentralized, Self-Healing Drone Swarm Architecture**  
**Vitavolt Global Enerji | Technology Portfolio**

EDCS is a research architecture for completely decentralized drone swarm coordination. The design aims to support autonomous formation, resilient operation, and automatic recovery without a permanent central command node.

It is intended for environments where GPS may be intermittent or denied, communication may be degraded, and individual drones may be lost. These conditions are treated as **design objectives** evaluated in simulation; they are not presented as field-proven operational results.

**Last simulation update:** 17 December 2026 — score-based adaptive gains (local + group incentives).

---

## Design principle (commands & GPS)

EDCS does **not** issue complex per-drone orders (“you are #3, go to this coordinate”).
Each unit follows only local deterministic rules: separation, cohesion, goal pull, and self-healing.

**GPS is used once:**
1. The first unit with a reliable fix becomes a **temporary reference**.
2. It broadcasts formation pattern + scale to the nearest neighbor (highest RSSI).
3. The signal chains through the swarm and initializes the formation.
4. After that, **no permanent leader, no central beacon, and no continuous GPS** are required for motion or coordination.

Everything after initialization is local math.

---

## Quick Start

```bash
git clone https://github.com/mgy421977-bit/EDCS-Drone-Swarm.git
cd EDCS-Drone-Swarm
pip install -r requirements.txt
python src/edcs_swarm_sim.py --drones 15 --formation grid --steps 200
```

### Useful options

```bash
# Self-healing test (disable drone 3 at step 50)
python src/edcs_swarm_sim.py --drones 15 --loss 3 --loss_step 50 --steps 200

# Circle formation
python src/edcs_swarm_sim.py --drones 12 --formation circle --steps 150
```

Output frames are saved as `edcs_step_XXXX.png`. Console logs include mean local/group scores when the adaptive layer is active.

---

## Research Identity & Links

EDCS is a **research / simulation prototype**. It is **not** an operational or certified military/defense system. Current results come from architecture definition and a Python 2D simulation.

| Resource | URL |
|----------|-----|
| EDCS project page | https://vitavoltglobal.com/edcs.html |
| EDCS research page | https://vitavoltglobal.com/research/edcs.html |
| Vitavolt Research | https://vitavoltglobal.com/research/ |
| This repository | https://github.com/mgy421977-bit/EDCS-Drone-Swarm |

---

## Core Value Proposition

Most existing drone swarm systems rely on centralized command-and-control. This creates critical weaknesses:

- Single point of failure
- High communication overhead
- Limited scalability
- Vulnerability to GPS jamming and spoofing

**EDCS is designed to address these weaknesses** through core architectural ideas (evaluated in the current 2D simulation):

1. **Reference Signal Propagation** – One-shot GPS + nearest-neighbor chain to initialize formation  
2. **Adaptive Artificial Potential Fields** – Smooth, collision-avoiding motion control  
3. **Distributed Self-Healing** – Detection and recovery from simulated drone loss while preserving formation shape  
4. **Score-based adaptive gains** – Local + group incentives that adjust force weights without a permanent leader (learning-free)

No AI/learning is required for the core loop. All updates are deterministic math.

---

## Key Technical Features (Design / Simulation)

| Feature | Description |
|--------|-------------|
| Fully Decentralized | No permanent central command or leader drone |
| GPS one-shot only | Used only to pick a temporary reference for initial formation |
| No central beacon | After init, motion is local rules only |
| Self-Healing (sim) | Automatic reformation after simulated drone loss |
| Score-adaptive gains | Local and group scores modulate force weights |
| Low Communication Load | Design preference for passive Bluetooth RSSI |
| Deterministic core | No neural net / MARL required for base behavior |
| Adaptive Motion | Potential-field based trajectories |

---

## Core Algorithms

### 1. Reference Signal Propagation (GPS once)
The first drone that obtains a reliable position fix becomes a **temporary** Reference Drone and broadcasts a Reference Signal (formation pattern + scale). The signal propagates only to the nearest neighbor (highest RSSI). After the chain completes, the temporary role ends. There is no permanent leader and no ongoing GPS requirement for coordination.

### 2. Adaptive Artificial Potential Fields

```text
F = F_rep + F_coh + F_goal
```

- **F_rep** – Collision avoidance  
- **F_coh** – Swarm integrity  
- **F_goal** – Mission objective  

### 3. Distributed Self-Healing
Each drone monitors neighbors via RSSI. When a missing neighbor is detected, a local query is initiated. If no response is received, the swarm reforms while preserving overall formation shape.

### 4. Score-based Adaptive Gains (added 2026-12-17)

Each drone computes a local score and a group score:

```text
R_i = α · R_local + β · R_group
```

- **R_local** – goal proximity, collision risk, energy proxy  
- **R_group** – formation spread, active-neighbor ratio  

Force gains are then adjusted (no learning):

```text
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

These are candidate domains for future evaluation — not proven operational deployments.

---

## Development Status

| Stage | Status |
|------|--------|
| Conceptual architecture | Completed |
| Mathematical model | Defined |
| 2D simulation prototype | Implemented |
| Score-based adaptive gains | Implemented (2026-12-17) |
| GPS one-shot / no permanent leader clarified | Documented (2026-12-17) |
| Technical documentation | Available |
| Hardware prototype | Planned |
| UWB integration | Planned |
| Field trials | Planned |

---

## Repository Structure

```text
EDCS-Drone-Swarm/
├── src/
│   └── edcs_swarm_sim.py      # Core 2D simulation (+ score layer)
├── EDCS_Makale.pdf            # Technical paper
├── EDCS_Technical_Presentation.pptx
├── requirements.txt
├── LICENSE
└── README.md
```

---

## Anne AI Context

EDCS is developed within Vitavolt’s broader technology vision that also includes **ANNE** (AGI-Oriented Open Cognitive Architecture). Long-term research interest includes exploring whether ethical multi-agent coordination principles can inform physical swarm systems. This remains a research direction, not an integrated product claim. EDCS core coordination itself does not depend on AI learning.

---

## Collaboration & Funding

EDCS is positioned as a strategic research technology within **Vitavolt Global Enerji**.

Open to:
- Technical collaboration
- Research partnerships
- Pilot projects
- Investment and funding discussions

---

## Contact

**Mustafa Gökhan Yılmaz**  
Co-founder & Technology Lead  
Vitavolt Global Enerji İnşaat Taahüt Ltd. Şti.  
İzmir, Türkiye  

GitHub: [github.com/mgy421977-bit/EDCS-Drone-Swarm](https://github.com/mgy421977-bit/EDCS-Drone-Swarm)

---

*EDCS — research architecture for resilient decentralized swarm coordination (simulation prototype).*
