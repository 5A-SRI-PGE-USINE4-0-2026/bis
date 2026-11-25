# Usine 4.0 Collaborative (MFJA Salle 315) — Onboarding & Architecture Guide

> **Programme :** UPSSITECH — Département Systèmes Robotiques Interactifs (SRI), Projet de Grande Envergure (PGE)
> **Socle technique :** ROS 2 Jazzy Jalisco · Gazebo Harmonic · Ubuntu 24.04 · Python 3.12 · Extension de `mfja_3rd_floor_gz` (`INTERNSHIP-ALI-2026`) et `ros_yaskawa_hc10` (ROS 1 Noetic)
> **Exigence CDC (§2.3 & §7) :** Kit de réutilisation permettant à toute future promotion de reprendre, compiler, exécuter et étendre chaque sous-système (Lots L1 à L8) de manière autonome.

---

## 1. Quick-Start Onboarding (10 Minutes)

### 1.1 Prerequisites
- **OS:** Ubuntu 24.04 LTS (Noble Numbat)
- **ROS 2:** ROS 2 Jazzy Desktop (`ros-jazzy-desktop`, `ros-jazzy-ros-gz`, `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-ros-gz-interfaces`)
- **Python 3.12 packages:** `python3-opencv`, `python3-numpy`, `python3-pil`, `python3-yaml`, `python3-pytest`
- **Optional symbolic planner:** `plansys2` / `popf` (automatic built-in deterministic PDDL fallback is included if `popf` is absent)

### 1.2 Workspace Layout
```text
mfja_3rd_floor_ros2_ws/
├── docs/
│   ├── INTERFACE_CONTRACT.md           # Authoritative coordinates, topics, services, actions
│   ├── ONBOARDING_AND_ARCHITECTURE.md  # This document (setup + ADRs)
│   ├── SAFETY_ANALYSIS.md              # ISO 10218-1/2 & ISO/TS 15066 collaborative risk analysis
│   ├── ROS1_ROS2_BRIDGE_GUIDE.md       # Sim-to-real Yaskawa HC10/HC10DT ROS 1 Noetic <-> ROS 2 Jazzy
│   └── SUBSYSTEM_GUIDES.md             # Autonomous per-lot operator manuals (L1–L8 + MVP)
├── scripts/
│   ├── build_workspace.sh              # Reproducible colcon build (upstream + usine40_* + mfja_orchestrator)
│   ├── run_tests.sh                    # Offline pytest suite across all packages + mfja_orchestrator
│   ├── run_orchestrator.py             # Direct launcher for mfja_orchestrator + WS bridge (:9090)
│   └── run_e2e_demo.py                 # Automated E2E production, TIAGo A->B, QC, rework, ISO 15066 & E-Stop verifier
├── ros2_ws/src/
│   └── mfja_orchestrator/              # Merged L1 supervisor & bidirectional rosbridge v2 WS server (:9090)
└── src/
    ├── App.tsx, components/, services/ # Merged React/TypeScript Room 315 supervision frontend (:5173 / :8080/ihm/)
    ├── mfja_3rd_floor_gz -> ../mfja_3rd_floor_gz   # Upstream MFJA Room 315 digital twin (untouched)
    ├── usine40_interfaces/             # Shared ROS 2 msgs, srvs, actions
    ├── usine40_description/            # Extended world `usine40_room315.world`, models, robot spawn YAMLs
    ├── usine40_supervision/            # Lot 1 (Safety, Twin, PlanSys2 Orchestrator) + Lot 8 (NL Gateway)
    ├── usine40_perception/             # Lot 2 (ZED 2 RGB-D HSV+Depth OpenCV QC & annotated overlays)
    ├── usine40_manipulation/           # Lot 3 (HC10DT Poste A, HC10 Poste B, Stäubli TX2 + ROS1 parity)
    ├── usine40_montrac/                # Lot 4 (Independent intra-bloc Montrac loops for Zone A & Zone B)
    ├── usine40_tiago/                  # Lot 5 (TIAGo north-corridor autonomous logistics & exclusive Bloc A -> B transfer)
    ├── usine40_hmi/                    # Lot 7 (HTTP :8080 SCADA API, MJPEG feeds & static /ihm/ React bundle)
    └── usine40_bringup/                # Lot 6 (Modular per-lot, MVP & full digital twin launch files)
```

### 1.3 Build, Test & Launch Commands
```bash
# 1. Build entire workspace (upstream mfja_3rd_floor_gz + all usine40_* packages)
./scripts/build_workspace.sh

# 2. Run all pure-Python unit tests (works offline without Gazebo)
./scripts/run_tests.sh

# 3. Source workspace and launch the full Usine 4.0 Digital Twin
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch usine40_bringup full_usine40_sim.launch.py gui:=true enable_hmi:=true enable_l8:=true

# 4. Open Industry 4.0 Web HMI Dashboard in a browser
#    http://localhost:8080

# 5. In a second terminal, run the automated E2E verification scenario
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/run_e2e_demo.py
```

---

## 2. System Architecture Diagram

```mermaid
flowchart TB
    subgraph L7_L8["Interface Opérateur & IA Neuro-Symbolique"]
        HMI["Lot 7: React IHM (:5173 / :8080/ihm/)<br/>+ usine40_hmi (:8080) & mfja_orchestrator (:9090)<br/>(Synoptique Salle 315, OEE/TRS, MJPEG, WS)"]
        L8["Lot 8: nl_planner_gateway_node<br/>FR/EN NL + Ancrage ZED 2 -> PDDL<br/>(Propose uniquement)"]
    end

    subgraph L1["Lot 1: Supervision & Sécurité Déterministe (usine40_supervision)"]
        SAFE["cell_safety_supervisor_node<br/>Fail-Closed Gate · E-Stop · Interlocks<br/>ISO/TS 15066 (2.2m / 1.1m)"]
        ORCH["production_orchestrator_node<br/>PlanSys2/POPF · KPIs OEE/TRS<br/>Traçabilité · Replanification Reprise"]
        TWIN["workpiece_twin_manager_node<br/>Variantes Visuelles Gazebo<br/>(raw / op1_ok / ok / defect)"]
    end

    subgraph EXEC["Sous-Systèmes d'Exécution (Lots L2–L5)"]
        L2["Lot 2: usine40_perception<br/>zed2_inspection_node<br/>OpenCV HSV + Depth QC"]
        L3["Lot 3: usine40_manipulation<br/>Poste A (HC10DT) · Poste B (HC10)<br/>Stäubli TX2 · ROS1 Parity Adapter"]
        L4["Lot 4: usine40_montrac<br/>montrac_sequencer_node<br/>Boucles Intra-Bloc Indépendantes (A / B)"]
        L5["Lot 5: usine40_tiago<br/>tiago_logistics_node<br/>Corridor Nord & Transfert Exclusif A -> B"]
    end

    subgraph SIM["Lot 6: Jumeau Numérique (Gazebo Harmonic + mfja_3rd_floor_gz)"]
        GZ["usine40_room315.world<br/>Ogre2 ZED 2 A/B · 5 Robots · Rails Locaux A/B<br/>Corridor Central Libre · Opérateur Humain"]
        REAL["Plateau Physique MFJA Salle 315<br/>YRC1000 MotoROS (ROS 1 Noetic via ros1_bridge)"]
    end

    HMI <-->|"WS :9090 / REST :8080 / Topics"| ORCH
    HMI <-->|"E-Stop / Humain"| SAFE
    HMI <-->|"/usine40/nl/*"| L8
    L8 -->|"Validation obligatoire<br/>/usine40/safety/authorize"| SAFE
    L8 -->|"Si approuvé"| ORCH

    ORCH -->|"AuthorizeAction"| SAFE
    ORCH <-->|"AttachWorkpiece"| TWIN
    ORCH -->|"InspectPart"| L2
    ORCH -->|"ExecuteManipulation"| L3
    ORCH -->|"ConveyPart (intra-bloc B)"| L4
    ORCH -->|"TiagoTransport (Stock->A, A->B, B->Exp)"| L5

    SAFE -->|"Veto E-Stop / Speed Scale"| L3
    SAFE -->|"Rail E-Stop"| L4
    SAFE -->|"tiago_speed_scale"| L5

    TWIN -->|"set_pose"| GZ
    L2 <-->|"ros_gz_bridge RGB-D"| GZ
    L3 <-->|"joint_trajectory / states"| GZ
    L3 -.->|"ros1_bridge (sim-to-real)"| REAL
    L4 <-->|"ShuttleCommand"| GZ
    L5 <-->|"cmd_vel / odom / joint_trajectory"| GZ
```

---

## 3. End-to-End Nominal & Rework Production Flow

1. **Order Entry (HMI or Lot 8 NL):** An operator launches a batch via `POST /api/order` or writes a French/English instruction (`"Assemble 2 pièces et vérifie leur conformité avec 1 défaut et reprise Stäubli"`). Lot 8 grounds the instruction against live ZED 2 perception, synthesizes a PDDL plan, validates it through `cell_safety_supervisor_node`, and waits for explicit operator approval.
2. **Inbound Logistics (L5 TIAGo):** TIAGo fetches a blue raw workpiece (`usine40_part_raw`) from `Zone de Stock (-9.00, -1.02)` along the collision-free north corridor + central collaborative bay (`bay_center = (-12.80, -3.05)`) via `/tiago1/cmd_vel` (`DiffDrive`) and places it on `yaskawa_table_1`'s open West collaborative wing at `poste_a_in (-11.08, -2.98)` with `>= 22.2 cm` 3D clearance from `room315_carter_gauche_1`.
3. **Poste A Op1 & Pre/Post Vision (L2 + L3):** `zed2_poste_a` verifies part arrival (`pre_op1`). Yaskawa `HC10DT` (`yaskawa_hc10dt_1`) picks the part via closed-loop `/yaskawa_hc10dt_1/joint_trajectory` <-> `/yaskawa_hc10dt_1/joint_states`, performs Op1 assembly at `poste_a_fixture (-10.85, -2.95)`, stages the sub-assembly at `poste_a_out (-11.08, -2.98)` (`OP1_ASSEMBLE_TO_HANDOFF`), and `zed2_poste_a` verifies `post_op1`.
4. **Exclusive Inter-Bloc TIAGo Transfer (L5 — No A-B Conveyor):** Because Bloc A and Bloc B Montrac loops are physically separate in Room 315, TIAGo executes `PICK_POSTE_A_DELIVER_POSTE_B`, picking up the Op1 sub-assembly at `poste_a_out (-11.08, -2.98)` with its PAL parallel-jaw gripper, crossing the `3.29 m` wide central collaborative bay (`poste_a -> bay_center -> poste_b`) under ISO/TS 15066 speed & separation monitoring, and delivering it onto `yaskawa_table_2`'s open East collaborative wing at `poste_b_in (-14.54, -3.18)` with `>= 22.2 cm` 3D clearance from `room315_carter_droit_1`.
5. **Poste B Op2 & Real Ogre2 Quality Control (L2 + L3):** Yaskawa `HC10` (`yaskawa_hc10_1`) picks the part from `poste_b_in (-14.54, -3.18)` onto `poste_b_fixture (-14.75, -2.95)`. `zed2_poste_b` runs real OpenCV HSV + depth QC (`op2_qc`):
   - **CONFORMING (OK):** HC10 moves part to `poste_b_out (-14.54, -3.18)`; TIAGo transports it via `bay_center -> corridor_center -> corridor_west` to `Zone d'Expédition (-16.48 / -16.72, -1.02)`.
   - **NON_CONFORMING (NOK) with Rework Enabled:** Orchestrator dynamically replans via PDDL! HC10 loads intra-Bloc-B `right:slot_1` → Right Montrac conveys locally to `right:slot_3` (`DZI3R`) → **Stäubli TX2-60L** (`staubli1`) performs precision rework (restoring green aligned `usine40_part_ok`) → Right Montrac returns part to `right:slot_1` → Poste B restages (`OP2_RESTAGE_FROM_SHUTTLE`) and re-inspects with `zed2_poste_b` (`post_rework_qc` = **CONFORMING**) → HC10 places at `poste_b_out` → TIAGo delivers to Expedition!

---

## 4. Architecture Decision Records (ADRs)

### ADR-001 — Non-Invasive Extension of `mfja_3rd_floor_gz`
- **Context:** The upstream repository `mfja_3rd_floor_gz` (`INTERNSHIP-ALI-2026`) is actively maintained by the AIP-PRIMECA / LAAS-CNRS team.
- **Decision:** Keep `mfja_3rd_floor_gz` 100% unmodified via symlink inside `src/`. All Usine 4.0 assets, worlds, messages, and nodes live in dedicated `usine40_*` packages that include upstream launch files (`multi_robot_sim.launch.py`, `room_315_dual_kinematic_shuttles.launch.py`, `room_315_perception_and_safety.launch.py`).
- **Consequences:** Upstream bugfixes pull cleanly with zero merge conflicts; Room 315 kinematic rail calibration and robot SDFs remain authoritative.

### ADR-002 — Physical Separation of Bloc A / Bloc B Montrac Loops & Exclusive TIAGo Inter-Bloc Routing
- **Context:** In physical MFJA Room 315, the Left Montrac loop (Bloc A: Poste A / KUKA) and Right Montrac loop (Bloc B: Poste B / Stäubli) are two independent islands with no conveyor bridge connecting them.
- **Decision:** Model both Montrac rails as strictly intra-bloc loops (`usine40_montrac` rejects any inter-bloc A↔B route fail-closed, and `nl_parser.py` / `safety_logic.py` / `mfja_orchestrator` veto any request to convey parts between Bloc A and Bloc B on Montrac). Route all Bloc A → Bloc B transfers exclusively through TIAGo (`PICK_POSTE_A_DELIVER_POSTE_B` / `tiago_transfer_a_to_b`) between table handoffs `poste_a_out` and `poste_b_in`.
- **Consequences:** 100% topological fidelity to the physical Room 315 platform, collision-free central floor, and unified neuro-symbolic fail-closed validation across PDDL, simulation, and the React IHM.

### ADR-003 — Preloaded Visual Workpiece Variants for Real Ogre2 Vision QC
- **Context:** Dynamic SDF model spawning/deletion during active manipulation cycles can introduce Gazebo physics jitter and nondeterministic Ogre2 texture loading latencies.
- **Decision:** Preload four deterministic visual workpiece models (`usine40_part_raw` blue, `usine40_part_op1_ok` cyan/teal, `usine40_part_ok` bright green, `usine40_part_defect` crimson rotated `+0.45 rad`) parked below floor (`z = -5.0`) when inactive and posed instantaneously via `/world/usine40_room315/set_pose`.
- **Consequences:** Zero physics crashes, instant deterministic state transitions, and genuine end-to-end Ogre2 camera frames analyzed by OpenCV HSV + Depth algorithms in Lot 2 (`zed2_inspection_node`).

### ADR-004 — ROS 1 Noetic (`ros_yaskawa_hc10`) ↔ ROS 2 Jazzy Parity Adapter
- **Context:** The digital twin runs ROS 2 Jazzy / Gazebo Harmonic, while the physical Yaskawa HC10DT & HC10 YRC1000 cabinets run ROS 1 Noetic MotoROS (`ros_yaskawa_hc10`).
- **Decision:** Provide `yaskawa_ros1_bridge_adapter` in `usine40_manipulation` exposing the exact `/yaskawa_LEFT/*` and `/yaskawa_RIGHT/*` ROS 1 namespaces (`joint_states`, `joint_path_command`, `robot_enable`, `robot_disable`, `stop_motion`, `joint_trajectory_action`) alongside a parameterized `ros1_bridge_mapping.yaml`.
- **Consequences:** Identical higher-level supervision and manipulation interfaces in simulation and on real hardware (see `docs/ROS1_ROS2_BRIDGE_GUIDE.md`).

### ADR-005 — Fail-Closed Neuro-Symbolic Separation for Lot 8 (NL → PlanSys2)
- **Context:** Generative / NL parsing components (CDC §5, §10) must never hold direct actuation authority over industrial or collaborative robots.
- **Decision:** `nl_planner_gateway_node` operates strictly upstream of `cell_safety_supervisor_node`. Every parsed instruction is checked against deterministic safety policies (blocking E-Stop overrides, unsafe speed bypasses, out-of-range quantities, or execution during active E-Stop), returns an inspectable PDDL action sequence, and requires explicit operator approval (`/usine40/nl/approve`) before invoking `/usine40/supervision/start_order`.
- **Consequences:** Safe, auditable AI assistance that degrades cleanly and never blocks the core MVP.

### ADR-006 — Pure-Python Core Logic Separation & Zero-Dependency Web HMI
- **Context:** Continuous integration, student laptops, and grading reviews often verify code logic without a full GPU/Gazebo server.
- **Decision:** Separate pure-Python logic modules (`safety_logic.py`, `pddl_planner.py`, `vision_qc.py`, `trajectory_utils.py`, `bridge_kinematics.py`, `nav_controller.py`, `hmi_state.py`, `http_server.py`) from thin `rclpy` node wrappers. Build the Lot 7 Web HMI strictly on Python stdlib `ThreadingHTTPServer` + offline inline HTML/CSS/SVG/JS (zero external CDN or pip framework dependencies).
- **Consequences:** Fast offline `pytest` verification across all 7 software packages and guaranteed air-gapped operation on the MFJA lab VLAN.
