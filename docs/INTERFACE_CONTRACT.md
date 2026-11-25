# Usine 4.0 Collaborative (MFJA Room 315) — Master Architecture & Interface Contract

This document is the authoritative contract shared across all ROS 2 Jazzy packages (`usine40_*`) extending `mfja_3rd_floor_gz` (`INTERNSHIP-ALI-2026`) and `ros_yaskawa_hc10`.

## 1. World Geometry & Coordinates (`usine40_room315.world`, internal world name `usine40_room315`)

All coordinates are in the Gazebo world frame (meters, radians).

| Zone / Entity | Pose `(x, y, z, yaw)` | Role |
|---|---|---|
| **Room 315 interior floor** | `X ∈ [-17.92, -7.52]`, `Y ∈ [-7.41, +2.45]` | Collision-free north logistics corridor `Y ∈ [-2.25, +2.20]` |
| **Zone de Stock (table)** | `(-9.00, -0.80, 0.0, 0.0)` | Table footprint `0.80 × 0.80 × 0.72 m`; raw part anchor `(-9.00, -0.80, 0.76)` |
| **Zone d'Expédition (table)** | `(-16.60, -0.80, 0.0, 0.0)` | Table footprint `0.80 × 0.80 × 0.72 m`; finished part anchor `(-16.60, -0.80, 0.76)` |
| **TIAGo Home / Standby** | `(-12.80, -1.20, 0.0, -1.5708)` | Central safe standby in north corridor |
| **TIAGo Dock @ Stock** | `(-9.00, -1.60, 0.0, 1.5708)` | Facing Stock table (`handoff = (-9.00, -1.02, 0.72)`) |
| **TIAGo Dock @ Poste A** | `(-11.66, -2.98, 0.0, 0.0000)` | Inside central collaborative bay facing East onto `yaskawa_table_1`'s open West wing (`>= 22.2 cm` 3D clearance from `carter_gauche`) |
| **TIAGo Corridor / Bay Spine** | `(-12.80, -1.55)` & `(-12.80, -3.05)` | Collision-free North corridor & central collaborative bay spine (`X ∈ [-14.39, -11.10]`) |
| **TIAGo Dock @ Poste B** | `(-13.96, -3.18, 0.0, 3.1416)` | Inside central collaborative bay facing West onto `yaskawa_table_2`'s open East wing (`>= 22.2 cm` 3D clearance from `carter_droit`) |
| **TIAGo Dock @ Expedition** | `(-16.48 / -16.72, -1.60, 0.0, 1.5708)` | Side-by-side multi-part dropoff docks facing Expedition table |
| **Poste A (`yaskawa_hc10dt_1`)** | `(-10.4366, -3.00, 0.62, 1.57)` | Op1: pick from `poste_a_in` → `poste_a_fixture` → stage at `poste_a_out` for TIAGo (or intra-Bloc-A `left:slot_1`) |
| **Poste A Handoff (`poste_a_in` / `poste_a_out`)** | `(-11.08, -2.98, 0.6324)` | Handoff point between TIAGo and HC10DT on `yaskawa_table_1` open West collaborative wing |
| **Poste A Assembly Fixture (`poste_a_fixture`)** | `(-10.85, -2.95, 0.6324)` | Op1 assembly & ZED 2 Poste A inspection zone |
| **Left Rail `slot_1` (`DZI1L`)** | `(-10.3201, -3.8648, 0.8393, 3.1404)` | Intra-Bloc-A Montrac slot for Poste A (`dist = 0.87 m` from HC10DT; physically isolated from Bloc B) |
| **Left Rail `slot_3` (`DZI3L`)** | `(-10.6102, -5.5426, 0.8393, 0.0)` | Optional intra-Bloc-A KUKA KR6 station |
| **Right Rail `slot_1` (`DZI1R`)** | `(-14.9498, -3.8561, 0.8393, 3.1398)` | Intra-Bloc-B Montrac rework slot for Poste B (`dist = 0.88 m` from HC10; physically isolated from Bloc A) |
| **Right Rail `slot_3` (`DZI3R`)** | `(-15.2399, -5.5358, 0.8393, -0.0011)` | Intra-Bloc-B Montrac slot for Stäubli TX2 rework (`dist = 0.47 m` from `staubli1`) |
| **Poste B (`yaskawa_hc10_1`)** | `(-15.1622, -3.00, 0.62, 1.57)` | Op2: pick from `poste_b_in` (TIAGo) → `poste_b_fixture` (QC) → `poste_b_out` (OK) or `right:slot_1` (NOK rework) |
| **Poste B QC Fixture (`poste_b_fixture`)** | `(-14.75, -2.95, 0.6324)` | Op2 conditioning & ZED 2 Poste B visual quality control zone |
| **Poste B Handoff (`poste_b_in` / `poste_b_out`)** | `(-14.54, -3.18, 0.6324)` | Handoff point between TIAGo and HC10 on `yaskawa_table_2` open East collaborative wing |
| **Rework Station (`staubli1`)** | `(-15.1622, -6.00, 1.00, 1.57)` | Precision rework for NOK parts routed to `right:slot_3`; fixture `(-14.85, -5.90, 1.04)` |
| **ZED 2 Poste A (`zed2_poste_a`)** | `(-10.65, -2.95, 1.75, pitch=1.5708)` | RGB-D camera looking straight down at `yaskawa_table_1` (`poste_a_in` & `poste_a_fixture`) |
| **ZED 2 Poste B (`zed2_poste_b`)** | `(-14.85, -2.95, 1.75, pitch=1.5708)` | RGB-D camera looking straight down at `yaskawa_table_2` (`poste_b_fixture` & `poste_b_out`) |
| **Simulated Human Operator (`usine40_human_operator`)** | Parked `(-12.80, 2.00, 0.0)` / Collab test `(-12.80, -1.60, 0.0)` | Dynamic collaborative operator for ISO/TS 15066 speed & separation safety testing |

## 2. Workpiece Visual Encoding (for Real OpenCV Vision QC!)

Workpieces are real Gazebo models managed by `workpiece_twin_manager_node` via `/world/<world_name>/{create,set_pose,remove}` (preloaded or dynamically posed entities in `usine40_room315.world` to avoid physics instability):
- **Preloaded Workpiece Visual Variants** (placed below floor `z = -5.0` when inactive, swapped instantaneously at the active workpiece's pose via `/world/<world>/set_pose` so Gazebo Ogre2 cameras immediately see the true color/geometry change!):
  - `usine40_part_raw` — **Blue** metallic block (`0.12 × 0.08 × 0.06 m`, RGB `[0.15, 0.45, 0.90]`) — raw component from Stock
  - `usine40_part_op1_ok` — **Cyan/Teal** assembled sub-assembly (`0.12 × 0.08 × 0.075 m`, RGB `[0.10, 0.78, 0.75]`) — after Poste A Op1
  - `usine40_part_ok` — **Bright Green** finished conforming unit (`0.12 × 0.08 × 0.08 m`, RGB `[0.12, 0.88, 0.22]`) — after Poste B Op2 or Stäubli Rework (CONFORMING)
  - `usine40_part_defect` — **Bright Red / Crimson** misaligned defective unit (`0.12 × 0.08 × 0.08 m`, yaw offset `+0.45 rad`, RGB `[0.95, 0.12, 0.12]`) — simulated surface/alignment defect (NON_CONFORMING)
- **Why preloaded visual variants?** Calling `/world/<world>/set_pose` is deterministic, instantaneous, zero-crash in Gazebo Harmonic, and guarantees real RGB-D camera frames rendered by Ogre2 show the exact physical part at the exact fixture coordinates!

## 3. Authoritative ROS 2 Topics, Services & Actions

### 3.1 Existing Upstream `mfja_3rd_floor_gz` Interfaces (Preserved 100%)
- Robots:
  - `/yaskawa_hc10dt_1/{joint_trajectory,joint_states,gripper/position_command}` (joints: `joint_1_s`, `joint_2_l`, `joint_3_u`, `joint_4_r`, `joint_5_b`, `joint_6_t`)
  - `/yaskawa_hc10_1/{joint_trajectory,joint_states,gripper/position_command}` (joints: `joint_1_s`, `joint_2_l`, `joint_3_u`, `joint_4_r`, `joint_5_b`, `joint_6_t`)
  - `/staubli1/{joint_trajectory,joint_states,gripper/position_command}` (joints: `joint_1..joint_6`)
  - `/kuka1/{joint_trajectory,joint_states,gripper/position_command}` (joints: `joint_a1..joint_a6`)
  - `/tiago1/{cmd_vel,odom,joint_trajectory,joint_states}` (joints: `torso_lift_joint`, `arm_1_joint..arm_7_joint`, `head_1_joint`, `head_2_joint`)
- Montrac Rails:
  - `/room_315/rails/{left,right}/shuttles/{command,state,payload_command,payload_state}` (`mfja_rail_interfaces/msg/ShuttleCommand`, `ShuttleState`)
  - `/room_315/rails/{left,right}/switches/{command,state}`
  - `/room_315/rails/{left,right}/stoppers/{command,state}`
  - `/room_315/rails/{left,right}/sensors/feedback`
  - `/room_315/rail_safety/{primitive_command,status,emergency_stop}`
- Overhead Cameras:
  - `/room_315/perception/{right,left}_rail_rgbd/{image,depth_image,camera_info,points}`
- Gazebo World Services (for world name `usine40_room315` or configurable `world_name` parameter):
  - `/world/<world_name>/set_pose` (`ros_gz_interfaces/srv/SetEntityPose`)
  - `/world/<world_name>/create` (`ros_gz_interfaces/srv/SpawnEntity`)
  - `/world/<world_name>/remove` (`ros_gz_interfaces/srv/DeleteEntity`)

### 3.2 New `usine40_*` Interfaces

| Lot / Package | Interface | Type | Description |
|---|---|---|---|
| **L1+L6** `usine40_supervision` | `/usine40/workpieces/manage` | `srv/AttachWorkpiece` | Spawn/attach/stage/defect-toggle workpieces in Gazebo & twin state |
| **L1+L6** `usine40_supervision` | `/usine40/workpieces/states` | `std_msgs/msg/String` (JSON) | Live array of all workpiece states |
| **L1+L6** `usine40_supervision` | `/usine40/workpieces/active_state` | `msg/WorkpieceState` | Current active workpiece state |
| **L1** `usine40_supervision` | `/usine40/safety/authorize` | `srv/AuthorizeAction` | Fail-closed safety gate (interlocks + E-Stop + human zone) |
| **L1** `usine40_supervision` | `/usine40/safety/estop` | `std_srvs/srv/SetBool` | Global E-Stop toggle (cascades to Montrac rail supervisor + TIAGo + arms) |
| **L1** `usine40_supervision` | `/usine40/safety/set_human_presence` | `std_srvs/srv/SetBool` | Move simulated human operator into/out of collaborative zone |
| **L1** `usine40_supervision` | `/usine40/safety/status` | `msg/SafetyStatus` | 5 Hz safety status + interlock flags + TIAGo speed scale |
| **L1** `usine40_supervision` | `/usine40/safety/human_pose` | `geometry_msgs/msg/PoseStamped` | Simulated human operator pose |
| **L1** `usine40_supervision` | `/usine40/supervision/start_order` | `srv/StartProductionOrder` | Trigger production batch |
| **L1** `usine40_supervision` | `/usine40/supervision/pause` | `std_srvs/srv/SetBool` | Pause/resume active batch |
| **L1** `usine40_supervision` | `/usine40/supervision/reset` | `std_srvs/srv/Trigger` | Reset cell KPIs and workpieces |
| **L1** `usine40_supervision` | `/usine40/kpi` | `msg/CellKpi` | 2 Hz Industry 4.0 KPIs (OEE/TRS, cadence, conformity, active PlanSys2 plan) |
| **L1** `usine40_supervision` | `/usine40/stations/status` | `msg/StationStatus` | Unified station status bus |
| **L1** `usine40_supervision` | `/usine40/traceability` | `std_msgs/msg/String` (JSON) | Timestamped audit trail of every step & inspection verdict |
| **L8** `usine40_supervision` | `/usine40/nl/parse` | `srv/ParseNaturalLanguage` | FR/EN NL instruction → grounded PlanSys2 candidate plan |
| **L8** `usine40_supervision` | `/usine40/nl/approve` | `srv/ApprovePlanProposal` | Operator/supervisor approval to execute candidate plan |
| **L8** `usine40_supervision` | `/usine40/nl/proposals` | `msg/NaturalLanguagePlanProposal` | Published proposals |
| **L2** `usine40_perception` | `/usine40/zed2_poste_a/rgb/image_raw` | `sensor_msgs/msg/Image` | Bridged Gazebo ZED 2 Poste A RGB image |
| **L2** `usine40_perception` | `/usine40/zed2_poste_a/depth/image_raw` | `sensor_msgs/msg/Image` | Bridged Gazebo ZED 2 Poste A depth image |
| **L2** `usine40_perception` | `/usine40/zed2_poste_b/rgb/image_raw` | `sensor_msgs/msg/Image` | Bridged Gazebo ZED 2 Poste B RGB image |
| **L2** `usine40_perception` | `/usine40/zed2_poste_b/depth/image_raw` | `sensor_msgs/msg/Image` | Bridged Gazebo ZED 2 Poste B depth image |
| **L2** `usine40_perception` | `/usine40/perception/inspect` | `srv/InspectPart` | On-demand visual inspection (`pre_op1`, `post_op1`, `op2_qc`, `post_rework_qc`) |
| **L2** `usine40_perception` | `/usine40/perception/poste_{a,b}/result` | `msg/InspectionResult` | Latest inspection result |
| **L2** `usine40_perception` | `/usine40/perception/poste_{a,b}/annotated_image` | `sensor_msgs/msg/Image` | Live annotated OpenCV overlay stream (ROI, bbox, angle, OK/NOK badge) |
| **L3** `usine40_manipulation` | `/usine40/manipulation/poste_a/execute` | `action/ExecuteManipulation` | Poste A (`yaskawa_hc10dt_1`) manipulation server |
| **L3** `usine40_manipulation` | `/usine40/manipulation/poste_b/execute` | `action/ExecuteManipulation` | Poste B (`yaskawa_hc10_1`) manipulation server |
| **L3** `usine40_manipulation` | `/usine40/manipulation/staubli/execute` | `action/ExecuteManipulation` | Rework (`staubli1`) manipulation server |
| **L3** `usine40_manipulation` | `/yaskawa_{LEFT,RIGHT}/{joint_states,joint_path_command,robot_enable,robot_disable,stop_motion,joint_trajectory_action}` | ROS 1 `ros_yaskawa_hc10` parity interfaces | Exact sim-to-real MotoROS / `ros1_bridge` compatibility adapter |
| **L4** `usine40_montrac` | `/usine40/montrac/convey` | `action/ConveyPart` | Intra-bloc Montrac sequencer (Zone A left loop OR Zone B right loop; inter-bloc A↔B routes rejected fail-closed) |
| **L4** `usine40_montrac` | `/usine40/montrac/status` | `msg/StationStatus` | Montrac sequencer status |
| **L5** `usine40_tiago` | `/usine40/tiago/transport` | `action/TiagoTransport` | TIAGo autonomous navigation & pick/place (`PICK_STOCK_DELIVER_POSTE_A`, `PICK_POSTE_A_DELIVER_POSTE_B`, `PICK_POSTE_B_DELIVER_EXPEDITION`) |
| **L5** `usine40_tiago` | `/usine40/tiago/status` | `msg/StationStatus` | TIAGo mission status |
| **L5** `usine40_tiago` | `/usine40/tiago/world_pose` | `geometry_msgs/msg/PoseStamped` | TIAGo pose in world frame (from `/usine40/world/dynamic_poses` + odom fallback) |
| **L1+L7** `mfja_orchestrator` | `/mfja/supervisor/cell_state` & `ws://0.0.0.0:9090` | `std_msgs/msg/String` + rosbridge v2 WS | Live bidirectional IHM/orchestrator bridge synchronized with `/usine40/*` |
| **L7** `usine40_hmi` + React IHM | HTTP `0.0.0.0:8080` (`/`, `/ihm/`) & Vite `:5173` | HTTP + REST + MJPEG + WS `:9090` | Live Industry 4.0 SCADA dashboard, React Room 315 synoptic, and ZED 2 MJPEG feeds |
