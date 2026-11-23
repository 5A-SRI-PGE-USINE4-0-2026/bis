# Guide de Transition Sim-to-Real — Pont ROS 1 Noetic (`ros_yaskawa_hc10`) ↔ ROS 2 Jazzy

> **Objectif CDC (§10 — Hétérogénéité des piles logicielles) :** Assurer une bascule transparente entre le jumeau numérique (ROS 2 Jazzy / Gazebo Harmonic) et les robots collaboratifs physiques **Yaskawa HC10DT (Poste A, capots blancs)** et **Yaskawa HC10 (Poste B, capots bleus)** pilotés sous **ROS 1 Noetic + MotoROS (YRC1000)** via le dépôt `ros_yaskawa_hc10`.

---

## 1. Architecture de Parité Simulation ↔ Réel

Dans les deux modes (simulation et matériel réel), l'orchestrateur (`production_orchestrator_node`) et les serveurs de manipulation (`manipulation_station_node`) dialoguent exclusivement en ROS 2 Jazzy sur les actions typées `/usine40/manipulation/{poste_a,poste_b,staubli}/execute` et les interfaces canoniques `/yaskawa_{LEFT,RIGHT}/*` :

```mermaid
flowchart LR
    subgraph ROS2["ROS 2 Jazzy (Cellule Usine 4.0)"]
        ORCH["L1: production_orchestrator_node"]
        MANIP["L3: manipulation_station_node"]
        ADAPT["yaskawa_ros1_bridge_adapter<br/>(Mode Simulation uniquement)"]
    end

    subgraph SIM["Mode Simulation (Gazebo Harmonic)"]
        GZ["/yaskawa_hc10dt_1/joint_trajectory<br/>/yaskawa_hc10_1/joint_trajectory"]
    end

    subgraph REAL["Mode Matériel Réel (Plateau MFJA Salle 315)"]
        BRIDGE["ros1_bridge (parameter_bridge)<br/>config: ros1_bridge_mapping.yaml"]
        R1_L["ROS 1 Noetic: /yaskawa_LEFT/*<br/>HC10DT · YRC1000 · IP paramétrée"]
        R1_R["ROS 1 Noetic: /yaskawa_RIGHT/*<br/>HC10 · YRC1000 · IP paramétrée"]
    end

    ORCH -->|"ExecuteManipulation"| MANIP
    MANIP -->|"Mode SIM"| GZ
    ADAPT <-->|"/yaskawa_{LEFT,RIGHT}/* parité"| GZ
    MANIP -.->|"Mode RÉEL"| BRIDGE
    BRIDGE <--> R1_L
    BRIDGE <--> R1_R
```

### Cartographie des Robots Physiques (`ros1_bridge_mapping.yaml`)

> **Règle d'ingénierie :** Aucune adresse IP n'est codée en dur dans le code Python. Toutes les adresses YRC1000 sont paramétrées dans `src/usine40_manipulation/config/ros1_bridge_mapping.yaml` (ou surchargées via YAML de déploiement local).

| Poste Usine 4.0 | Robot Physique | Namespace ROS 1 (`ros_yaskawa_hc10`) | Modèle Gazebo | Contrôleur | Paramètre IP par défaut (YAML) |
|---|---|---|---|---|---|
| **Poste A (Op1)** | Yaskawa **HC10DT** (capots blancs) | `/yaskawa_LEFT` | `yaskawa_hc10dt_1` | YRC1000 (`left_robot:=true`) | `robots.yaskawa_LEFT.real_hardware.robot_ip` (`10.100.12.134`) |
| **Poste B (Op2)** | Yaskawa **HC10** (capots bleus) | `/yaskawa_RIGHT` | `yaskawa_hc10_1` | YRC1000 (`left_robot:=false`) | `robots.yaskawa_RIGHT.real_hardware.robot_ip` (`10.100.12.133`) |

---

## 2. Interfaces Pontées (`ros1_bridge_mapping.yaml`)

| Interface ROS 2 ↔ ROS 1 | Type ROS 2 | Type ROS 1 | Sens | Rôle MotoROS |
|---|---|---|---|---|
| `/yaskawa_{LEFT,RIGHT}/joint_states` | `sensor_msgs/msg/JointState` | `sensor_msgs/JointState` | ROS 1 → ROS 2 | Retour codeurs 6 axes (`joint_1_s`, `joint_2_l`, `joint_3_u`, `joint_4_r`, `joint_5_b`, `joint_6_t`) |
| `/yaskawa_{LEFT,RIGHT}/joint_path_command` | `trajectory_msgs/msg/JointTrajectory` | `trajectory_msgs/JointTrajectory` | ROS 2 → ROS 1 | Consigne de trajectoire articulaire validée |
| `/yaskawa_{LEFT,RIGHT}/robot_enable` | `std_srvs/srv/Trigger` | `std_srvs/Trigger` | ROS 2 → ROS 1 | Activation puissance moteurs (Servo ON) |
| `/yaskawa_{LEFT,RIGHT}/robot_disable` | `std_srvs/srv/Trigger` | `std_srvs/Trigger` | ROS 2 → ROS 1 | Coupure puissance moteurs (Servo OFF) |
| `/yaskawa_{LEFT,RIGHT}/stop_motion` | `std_srvs/srv/Trigger` | `std_srvs/Trigger` | ROS 2 → ROS 1 | Arrêt immédiat trajectoire (cascade E-Stop) |
| `/yaskawa_{LEFT,RIGHT}/joint_trajectory_action` | `control_msgs/action/FollowJointTrajectory` | `control_msgs/FollowJointTrajectoryAction` | ROS 2 → ROS 1 | Serveur d'action MoveIt / exécution suivie |

---

## 3. Validation en Simulation avec `yaskawa_ros1_bridge_adapter`

Avant d'accéder au plateau physique, chaque trajectoire et séquence d'activation est validée contre l'adaptateur de parité MotoROS en simulation (`yaskawa_ros1_bridge_adapter`), qui reproduit fidèlement les exigences strictes du driver MotoROS réel :
- Refus de toute trajectoire tant que `/yaskawa_{LEFT,RIGHT}/robot_enable` n'a pas été appelé (`auto_enable:=false`),
- Vérification de la tolérance de position de départ (`start_position_tolerance_rad: 0.05 rad`),
- Chien de garde sur la fraîcheur des `joint_states` (`joint_state_stale_sec: 2.0 s`),
- Respect strict des butées articulaires et vitesses maximales YRC1000,
- Blocage immédiat dès que `/usine40/safety/status` signale `estop_active == true`.

```bash
# Terminal 1 — Simulation + Lot 3 avec adaptateur de parité MotoROS
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch usine40_bringup lot3_manipulation_yaskawa.launch.py \
  station_id:=all enable_ros1_bridge_adapter:=true auto_enable_yaskawa_adapter:=false

# Terminal 2 — Tester le cycle exact d'activation MotoROS (identique au réel)
ros2 service call /yaskawa_LEFT/robot_enable std_srvs/srv/Trigger "{}"
ros2 service call /yaskawa_RIGHT/robot_enable std_srvs/srv/Trigger "{}"
ros2 topic echo --once /yaskawa_LEFT/joint_states
```

---

## 4. Procédure de Bascule sur le Plateau Physique (MFJA Salle 315)

### Prérequis Réseau & Sécurité
1. Vérifier que le poste ROS 1 Noetic (`ros_yaskawa_hc10`) et le poste ROS 2 Jazzy (ou le conteneur Docker pont) sont sur le même sous-réseau que les baies YRC1000.
2. Vérifier le mode **REMOTE** sur le Teach Pendant YRC1000, zone libre de tout obstacle, et un opérateur à portée immédiate du coup-de-poing d'arrêt d'urgence physique.
3. Renseigner les IPs réelles dans votre fichier YAML de déploiement (ne pas modifier les sources Python).

### Étape 1 — Côté ROS 1 Noetic (Baies YRC1000)
```bash
# Terminal ROS 1 (Poste A — HC10DT, capots blancs)
source ~/catkin_ws/devel/setup.bash
roslaunch motoman_hc10_moveit_config moveit_planning_execution.launch \
  sim:=false left_robot:=true robot_ip:=<IP_YRC1000_LEFT> controller:=yrc1000

# Terminal ROS 1 (Poste B — HC10, capots bleus)
source ~/catkin_ws/devel/setup.bash
roslaunch motoman_hc10_moveit_config moveit_planning_execution.launch \
  sim:=false left_robot:=false robot_ip:=<IP_YRC1000_RIGHT> controller:=yrc1000
```

### Étape 2 — Lancement du Pont `ros1_bridge` (Conteneur Ubuntu 20.04/24.04 ou Hôte Dual-ROS)
```bash
# Charger le mapping YAML dans le roscore ROS 1
source /opt/ros/noetic/setup.bash
rosparam load $(pwd)/src/usine40_manipulation/config/ros1_bridge_mapping.yaml

# Démarrer le parameter_bridge (pont strictement limité aux topics/services déclarés)
source /opt/ros/jazzy/setup.bash
ros2 run ros1_bridge parameter_bridge
```

### Étape 3 — Côté ROS 2 Jazzy (Sans Gazebo, avec matériel réel)
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Lancer Supervision + Perception ZED 2 réelle + Manipulation sans adaptateur simulé + IHM
ros2 launch usine40_bringup full_usine40_sim.launch.py \
  enable_gazebo:=false \
  use_sim_time:=false \
  enable_ros1_bridge_adapter:=false \
  allow_synthetic_fallback:=false \
  enable_hmi:=true
```

### Étape 4 — Armement Progressif & Tests à Vitesse Réduite
1. Vérifier la réception des états articulaires réels :
   ```bash
   ros2 topic hz /yaskawa_LEFT/joint_states /yaskawa_RIGHT/joint_states
   ```
2. Armer les moteurs à distance :
   ```bash
   ros2 service call /yaskawa_LEFT/robot_enable std_srvs/srv/Trigger "{}"
   ```
3. Tester une trajectoire unitaire à **20 % de vitesse (`speed_scale: 0.2`)** avant tout passage en cadence nominale :
   ```bash
   ros2 action send_goal /usine40/manipulation/poste_a/execute \
     usine40_interfaces/action/ExecuteManipulation \
     "{station_id: 'poste_a', operation: 'home', part_id: 'TEST_REAL', speed_scale: 0.2}"
   ```
4. Vérifier que le bouton **ARRÊT D'URGENCE** de l'IHM déclenche bien `/yaskawa_LEFT/stop_motion` et `/yaskawa_RIGHT/stop_motion` avant de lancer un lot complet.
