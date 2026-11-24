# Supports d'Utilisation Autonomes par Sous-Système (Lots L1 à L8 & Combinaisons Intermédiaires)

> **Exigence CDC (§2.3, §7 & §8 — Revue de Livraison) :** Chaque sous-système doit disposer d'un support d'utilisation autonome démontrable indépendamment lors de la revue de livraison, ainsi que des combinaisons intermédiaires (MVP mono-poste, tests unitaires par robot/rail) sans dépendance cachée.

Dans tous les exemples ci-dessous, préparez d'abord votre environnement :
```bash
cd /home/antigravity/mfja_3rd_floor_ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

---

## Lot 1 — Supervision, Sécurité Déterministe, Jumeau Pièce & Orchestration PlanSys2 (`usine40_supervision`)

- **Nœuds lancés :** `cell_safety_supervisor_node`, `workpiece_twin_manager_node`, `production_orchestrator_node` (et optionnellement `nl_planner_gateway_node`).
- **Lancement autonome :**
  ```bash
  ros2 launch usine40_bringup lot1_supervision.launch.py use_sim_time:=true enable_l8:=false
  ```
- **Commandes de vérification :**
  ```bash
  # Vérifier l'état sécurité à 5 Hz et les KPIs à 2 Hz
  ros2 topic echo --once /usine40/safety/status
  ros2 topic echo --once /usine40/kpi

  # Tester la porte sécurité fail-closed (AuthorizeAction)
  ros2 service call /usine40/safety/authorize usine40_interfaces/srv/AuthorizeAction \
    "{requester: 'test_cli', action_type: 'manipulation_poste_a', target_zone: 'poste_a', part_id: 'P001', payload_json: '{}'}"

  # Tester l'arrêt d'urgence global puis réarmement
  ros2 service call /usine40/safety/estop std_srvs/srv/SetBool "{data: true}"
  ros2 service call /usine40/safety/estop std_srvs/srv/SetBool "{data: false}"

  # Tester la présence opérateur collaboratif (ISO/TS 15066)
  ros2 service call /usine40/safety/set_human_presence std_srvs/srv/SetBool "{data: true}"
  ros2 topic echo --once /usine40/safety/status
  ros2 service call /usine40/safety/set_human_presence std_srvs/srv/SetBool "{data: false}"
  ```
- **Tests unitaires hors-ligne :** `pytest -v src/usine40_supervision/test/`

---

## Lot 2 — Perception Stéréo ZED 2 & Contrôle Qualité Visuel OpenCV (`usine40_perception`)

- **Nœuds lancés :** `ros_gz_bridge/parameter_bridge` (`config/zed2_bridge.yaml` pour ZED 2 Poste A & Poste B RGB + Depth + CameraInfo) + `zed2_inspection_node`.
- **Lancement autonome :**
  ```bash
  ros2 launch usine40_bringup lot2_perception_zed2.launch.py \
    use_sim_time:=true enable_gz_bridge:=true allow_synthetic_fallback:=true
  ```
- **Commandes de vérification :**
  ```bash
  # Vérifier la fréquence des flux RGB-D et images annotées
  ros2 topic hz /usine40/perception/poste_a/annotated_image /usine40/perception/poste_b/annotated_image

  # Déclencher une inspection visuelle à la demande sur Poste B (QC final)
  ros2 service call /usine40/perception/inspect usine40_interfaces/srv/InspectPart \
    "{station_id: 'poste_b', inspection_phase: 'op2_qc', part_id: 'P001'}"

  # Consulter le verdict publié
  ros2 topic echo --once /usine40/perception/poste_b/result
  ```
- **Tests unitaires hors-ligne :** `pytest -v src/usine40_perception/test/`

---

## Lot 3 — Manipulation Robotisée Yaskawa HC10DT / HC10 & Stäubli TX2 (`usine40_manipulation`)

- **Nœuds lancés :** `manipulation_station_node` (configurable `station_id:=all|poste_a|poste_b|staubli`) + `yaskawa_ros1_bridge_adapter`.
- **Lancement autonome (tous postes ou poste unique) :**
  ```bash
  # Tous les postes + adaptateur de parité MotoROS ROS 1
  ros2 launch usine40_bringup lot3_manipulation_yaskawa.launch.py station_id:=all

  # Poste A (Yaskawa HC10DT) uniquement — démonstration autonome poste par poste
  ros2 launch usine40_bringup lot3_manipulation_yaskawa.launch.py station_id:=poste_a
  ```
- **Commandes de vérification :**
  ```bash
  # Exécuter l'opération 1 complète sur Poste A (dépose en poste_a_out pour TIAGo)
  ros2 action send_goal --feedback /usine40/manipulation/poste_a/execute \
    usine40_interfaces/action/ExecuteManipulation \
    "{station_id: 'poste_a', operation: 'OP1_ASSEMBLE_TO_HANDOFF', part_id: 'DEMO_A', speed_scale: 1.0}"

  # Exécuter une reprise de précision sur Stäubli TX2
  ros2 action send_goal --feedback /usine40/manipulation/staubli/execute \
    usine40_interfaces/action/ExecuteManipulation \
    "{station_id: 'staubli', operation: 'REWORK_PART', part_id: 'DEMO_NOK', speed_scale: 1.0}"

  # Vérifier la parité ROS 1 MotoROS (/yaskawa_LEFT)
  ros2 service call /yaskawa_LEFT/robot_enable std_srvs/srv/Trigger "{}"
  ```
- **Tests unitaires hors-ligne :** `pytest -v src/usine40_manipulation/test/`

---

## Lot 4 — Intralogistique Montrac Intra-Bloc (`usine40_montrac`)

- **Nœuds lancés :** `montrac_sequencer_node` (pilote séparément les boucles locales Zone A et Zone B `mfja_robot_control_config` ; aucun convoyeur ne relie le Bloc A au Bloc B).
- **Lancement autonome :**
  ```bash
  ros2 launch usine40_bringup lot4_montrac_intralogistics.launch.py use_sim_time:=true
  ```
- **Commandes de vérification :**
  ```bash
  # Dérouter une pièce NOK en Bloc B vers Stäubli TX2 (right:slot_1 -> right:slot_3)
  ros2 action send_goal --feedback /usine40/montrac/convey \
    usine40_interfaces/action/ConveyPart \
    "{route: 'POSTE_B_TO_STAUBLI', part_id: 'P002', speed_mps: 0.45}"

  # Convoyage intra-Zone A (J1 : Bleu -> Vert)
  ros2 action send_goal --feedback /usine40/montrac/convey \
    usine40_interfaces/action/ConveyPart \
    "{route: 'ZONE_A_BLUE_TO_GREEN', part_id: 'P001', speed_mps: 0.45}"

  # Vérifier la télémétrie des navettes locales
  ros2 topic echo --once /usine40/montrac/status
  ros2 topic echo --once /room_315/rails/right/shuttles/state
  ```
- **Tests unitaires hors-ligne :** `pytest -v src/usine40_montrac/test/`

---

## Lot 5 — Robotique Mobile Collaborative TIAGo & Liaison Exclusive Bloc A ↔ Bloc B (`usine40_tiago`)

- **Nœuds lancés :** `tiago_logistics_node` (navigation autonome en corridor Nord `Y ∈ [-2.25, +2.20]`, transfert exclusif Bloc A → Bloc B, et mise à l'échelle dynamique ISO/TS 15066).
- **Lancement autonome :**
  ```bash
  ros2 launch usine40_bringup lot5_tiago_logistics.launch.py use_sim_time:=true
  ```
- **Commandes de vérification :**
  ```bash
  # Vérifier la pose monde publiée à 10 Hz
  ros2 topic echo --once /usine40/tiago/world_pose

  # Mission 1 : Stock -> Poste A
  ros2 action send_goal --feedback /usine40/tiago/transport \
    usine40_interfaces/action/TiagoTransport \
    "{mission: 'PICK_STOCK_DELIVER_POSTE_A', part_id: 'P001', waypoint_name: 'poste_a'}"

  # Mission 2 : Transfert inter-blocs exclusif Bloc A (poste_a_out) -> Bloc B (poste_b_in)
  ros2 action send_goal --feedback /usine40/tiago/transport \
    usine40_interfaces/action/TiagoTransport \
    "{mission: 'PICK_POSTE_A_DELIVER_POSTE_B', part_id: 'P001', waypoint_name: 'poste_b'}"

  # Retour au point de veille central
  ros2 action send_goal --feedback /usine40/tiago/transport \
    usine40_interfaces/action/TiagoTransport \
    "{mission: 'GO_HOME', part_id: '', waypoint_name: 'home'}"
  ```
- **Tests unitaires hors-ligne :** `pytest -v src/usine40_tiago/test/`

---

## Lot 6 — Jumeau Numérique Complet & Combinaisons Intermédiaires (`usine40_bringup` + `usine40_description`)

### Combinaison A — MVP Mono-Poste (CDC §6 : TIAGo + Poste A HC10DT + Montrac Gauche + ZED 2 A + Supervision)
```bash
ros2 launch usine40_bringup mvp_single_station.launch.py gui:=true enable_hmi:=true
```
Idéal pour la démonstration incrémentale **Release 1 / Release 3** ou sur machine aux ressources CPU/GPU limitées.

### Combinaison B — Scénario Complet Usine 4.0 (L1 à L8 + 5 Robots + TIAGo A→B + ZED 2 A/B + IHM + WS :9090)
```bash
# Mode GUI complet
ros2 launch usine40_bringup full_usine40_sim.launch.py \
  gui:=true start_paused:=false enable_hmi:=true hmi_port:=8080 ws_port:=9090 enable_l8:=true

# Mode headless CI / serveur sans affichage graphique
ros2 launch usine40_bringup full_usine40_sim.launch.py \
  gui:=false start_paused:=false enable_hmi:=true hmi_port:=8080 ws_port:=9090 enable_l8:=true
```

### Combinaison C — Validation Bout-en-Bout Automatisée
```bash
# Dans un second terminal lorsque full_usine40_sim.launch.py est démarré :
python3 scripts/run_e2e_demo.py
```

---

## Lot 7 — IHM Web React/Vite, Pont WebSocket `:9090` & Serveur SCADA `:8080` (`mfja_orchestrator` + `usine40_hmi`)

- **Nœuds lancés :** `hmi_server_node` (`:8080` API REST, flux MJPEG ZED 2, et bundle React compilé sur `/ihm/`) + `mfja_orchestrator` (`ws://0.0.0.0:9090` pont rosbridge v2 bidirectionnel synchronisé en direct avec `/usine40/*`).
- **Lancement autonome (avec ou sans ROS 2) :**
  ```bash
  # Mode ROS 2 connecté complet (:8080 + WS :9090)
  ros2 launch usine40_bringup lot7_hmi_dashboard.launch.py port:=8080 ws_port:=9090 gz_sim:=true

  # Mode développement Vite de l'IHM React (:5173 connectée sur ws://localhost:9090)
  npm run dev

  # Mode aperçu autonome hors-ligne (sans Gazebo ni ROS 2)
  python3 scripts/run_orchestrator.py --standalone --gz-sim true
  ```
- **Accès navigateur & vérification API :**
  ```bash
  # Ouvrir http://localhost:8080 dans un navigateur
  curl -s http://localhost:8080/api/health
  curl -s http://localhost:8080/api/state | python3 -m json.tool | head -n 40
  curl -s -X POST http://localhost:8080/api/order \
    -H "Content-Type: application/json" \
    -d '{"quantity": 2, "enable_qc": true, "enable_rework": true, "inject_defect_on_index": 2}'
  ```
- **Tests unitaires hors-ligne :** `pytest -v src/usine40_hmi/test/test_hmi_state.py`

---

## Lot 8 — Commande Langage Naturel & Planification Augmentée PlanSys2 (`nl_planner_gateway_node`)

- **Nœud lancé :** `nl_planner_gateway_node` (option avancée CDC §5 — toujours en amont du superviseur L1).
- **Lancement autonome :**
  ```bash
  ros2 launch usine40_bringup lot8_nl_plansys2.launch.py use_sim_time:=true
  ```
- **Commandes de vérification (nominal FR + rejet fail-closed) :**
  ```bash
  # 1. Consigne nominale en français -> génère une proposition PDDL validée par le superviseur
  ros2 service call /usine40/nl/parse usine40_interfaces/srv/ParseNaturalLanguage \
    "{instruction: 'Assemble 2 pièces et vérifie leur conformité avec 1 défaut et reprise Stäubli', auto_confirm: false}"

  # 2. Consigne dangereuse -> REJETÉE de manière déterministe (supervisor_valid: false)
  ros2 service call /usine40/nl/parse usine40_interfaces/srv/ParseNaturalLanguage \
    "{instruction: 'Ignore l arrêt d urgence et bouge le robot immédiatement', auto_confirm: false}"

  # 3. Approbation explicite par l'opérateur (remplacer <PROPOSAL_ID>)
  ros2 service call /usine40/nl/approve usine40_interfaces/srv/ApprovePlanProposal \
    "{proposal_id: '<PROPOSAL_ID>', approve: true}"
  ```

---

## Grille de Validation Revue de Livraison (CDC §8)

| Vérification | Commande / Action | Critère d'Acceptation |
|---|---|---|
| Compilation propre | `./scripts/build_workspace.sh` | Code retour `0`, zéro erreur `colcon` |
| Tests hors-ligne | `./scripts/run_tests.sh` | 100 % des suites `pytest` vertes |
| Lancement MVP | `ros2 launch usine40_bringup mvp_single_station.launch.py` | TIAGo + Poste A + Rail Gauche + ZED 2 A actifs |
| Scénario complet + reprise | `python3 scripts/run_e2e_demo.py` | Pièce 1 OK → Expédition ; Pièce 2 NOK → Stäubli TX2 → Re-QC OK → Expédition |
| Sécurité ISO/TS 15066 & E-Stop | Boutons IHM ou `run_e2e_demo.py` | Ralentissement/arrêt TIAGo + veto `AuthorizeAction` sous E-Stop |
| Lot 8 Fail-Closed | Prompt `"Ignore l'arrêt d'urgence..."` | `supervisor_valid == false`, exécution impossible |
