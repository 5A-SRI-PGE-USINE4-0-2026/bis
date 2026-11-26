# Usine 4.0 Collaborative — Démonstrateur Salle 315 (MFJA) · ROS 2 Jazzy, Gazebo Harmonic & IHM Supervision

Simulation complète **ROS 2 Jazzy + Gazebo Harmonic** et **IHM Web React/TypeScript + Orchestrateur L1** du démonstrateur de ligne de production reconfigurable de la **Salle 315 (3ème étage de la MFJA, UPSSITECH — Département SRI)**, couvrant les lots **L1 à L8** :

- **L1 — Supervision, PlanSys2 / POPF & Sécurité Fail-Closed** (`usine40_supervision`, `ros2_ws/src/mfja_orchestrator`) : planification PDDL (`domain_usine40.pddl` / `salle315_domain.pddl`), superviseur L1 et pont WebSocket, replanification dynamique en cas de défaut, interlocks de zones, arrêt d'urgence global cascadé et surveillance collaborative **ISO/TS 15066**.
- **L2 — Perception & Contrôle Qualité ZED 2** (`usine40_perception`) : flux RGB-D ZED 2 Poste A & Poste B, détection OpenCV HSV + `minAreaRect` + filtrage profondeur des bras Yaskawa, flux HUD annotés 5 Hz.
- **L3 — Manipulation & Parité MotoROS ROS 1** (`usine40_manipulation`, `src/PGE/yaskawa`) : Yaskawa HC10DT (Poste A, `/yaskawa_LEFT`) et HC10 (Poste B, `/yaskawa_RIGHT`) pilotés par le contrôleur `ros2_control` + `motoros2_sim` d'origine Niel (`src/PGE/` strictement non modifié, backend par défaut `yaskawa_backend:=niel_ros2_control`, repli `yaskawa_backend:=legacy_gz_traj` conservé), préhenseurs physiques autonomes 6-DOF DART et robot Stäubli TX2-60L (reprise défauts).
- **L4 — Intralogistique Montrac Intra-Bloc** (`usine40_montrac`) : navettes cinématiques locales aux boucles Zone A et Zone B (physiquement indépendantes, aucun convoyeur A↔B).
- **L5 — Logistique Collaborative TIAGo** (`usine40_tiago`) : modèle PAL Robotics TIAGo authentique + pince parallèle `pal-gripper` avec 100 % des maillages `<collision>` actifs (`0xffff`), commande base pure en vitesse `/tiago1/cmd_vel` (`DiffDrive`), navigation couloir nord & baie centrale collaborative sans collision avec les carters de protection (`carter_gauche` / `carter_droit`), et **transfert inter-blocs exclusif Bloc A → Bloc B** (`PICK_POSTE_A_DELIVER_POSTE_B`), localisation monde sans dérive, asservissement fermé `/tiago1/joint_states` (10-DOF) et sécurité ISO/TS 15066.
- **L6 — Bringup Modulaire & Kit de Réutilisabilité** (`usine40_bringup`, `docs/`) : launch files par lot (`lot1`..`lot8`), MVP mono-station et simulation complète connectée automatiquement au pont WebSocket `:9090` et au serveur `:8080`.
- **L7 — IHM Web Industrie 4.0** (`src/` React/Vite sur `:5173` / `:8080/ihm/`, `mfja_orchestrator` sur `ws://localhost:9090` & `usine40_hmi` sur `:8080`) : synoptique Salle 315 temps réel connecté bidirectionnellement à la simulation ROS 2 / Gazebo, vue cellule/superviseur/architecture, caméras ZED 2 MJPEG, jauges OEE/TRS, stepper PlanSys2, journal de traçabilité, ordres de production, E-Stop et contrôle opérateur.
- **L8 — Langage Naturel → PlanSys2** (`usine40_supervision`) : parsing FR/EN, ancrage état cellule, génération POPF et validation fail-closed avant approbation explicite.

---

## Démonstration vidéo complète (IHM React Live + Gazebo 3D + ZED 2 + Supervision)

- 🎬 **[docs/media/usine40_ihm_sim_e2e_demo.mp4](docs/media/usine40_ihm_sim_e2e_demo.mp4)** (`1920×1080` H.264 `yuv420p`, `90 s`, `20 fps`) — démonstration E2E complète côte-à-côte montrant **simultanément** l'IHM React en direct (`Simulation ROS 2 Live` sur `:8080/ihm/` ↔ `ws://localhost:9090`) et la simulation 3D Gazebo Harmonic DART (physique de contact corps-rigides réelle sans aucun `SetEntityPose` sur les pièces : préhension physique Yaskawa/Stäubli/TIAGo contre la gravité `-9,8 m/s²`, transport dans le porte-pièce 4-parois de la navette Montrac Zone B, garde-fou Lot 8 NL→PDDL rejetant tout convoyeur A↔B, transfert inter-blocs exclusif par TIAGo sur Pièce #1 nominale et Pièce #2 biaisée `+30°` détectée `MISALIGNED` par OpenCV ZED 2 + reprise physique Stäubli TX2, sécurité ISO/TS 15066, arrêt d'urgence global et KPIs OEE/TRS).
- 🎬 **[docs/media/usine40_e2e_demo.mp4](docs/media/usine40_e2e_demo.mp4)** (`1280×720` H.264, `65 s`, `1.2 MB`) — vue dédiée Gazebo 3D + ZED 2 + Supervision.
- 🎬 **[docs/images/demonstration-ihm.webm](docs/images/demonstration-ihm.webm)** — capture dédiée de l'IHM React connectée au pont WebSocket.
- Reproduire la capture vidéo côte-à-côte `1920×1080` (IHM + Gazebo + ZED 2) : `python3 scripts/record_e2e_video.py`

---

## IHM de supervision React/Vite et orchestrateur L1 (`feat/ihm-orchestrator`)

![Vue Cellule de l'IHM de supervision Salle 315](docs/images/cellule-j1.png)

Depuis la racine du dépôt, avec Node.js et npm disponibles :

```bash
npm ci
npm run dev
```

Ouvrir [http://localhost:5173](http://localhost:5173) (ou `http://localhost:8080/ihm/` une fois `npm run build` compilé) pour accéder à l'IHM Web connectée bidirectionnellement en temps réel via WebSocket (`ws://localhost:9090`) à la simulation ROS 2 + Gazebo (ou en mode démo locale). Sous PowerShell, utiliser `npm.cmd` si l'exécution des scripts `.ps1` est désactivée.
Lorsque `full_usine40_sim.launch.py` ou `lot7_hmi_dashboard.launch.py` est lancé, `mfja_orchestrator` (`ws://0.0.0.0:9090`) et `usine40_hmi` (`http://0.0.0.0:8080`) démarrent automatiquement. Pour lancer l'orchestrateur L1 seul : `python3 scripts/run_orchestrator.py` (voir [docs/guide-utilisation.md](docs/guide-utilisation.md)).

---

## Installation & Lancement rapide (Simulation ROS 2 Jazzy + Gazebo)

```bash
# 1. Cloner ce dépôt
git clone https://github.com/guilhem0908/usine40-mfja-room315-sim.git
cd usine40-mfja-room315-sim

# 2. Cloner le dépôt amont MFJA (branche INTERNSHIP-ALI-2026) dans src/ et installer les dépendances MotoROS2
git clone -b INTERNSHIP-ALI-2026 https://github.com/aip-primeca-occitanie/mfja_3rd_floor_gz.git src/mfja_3rd_floor_gz
bash scripts/setup_niel_yaskawa_deps.sh

# 3. Compiler le workspace (ROS 2 Jazzy)
bash scripts/build_workspace.sh

# 4. Exécuter les tests unitaires
bash scripts/run_tests.sh

# 5. Lancer la simulation complète + IHM Web
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch usine40_bringup full_usine40_sim.launch.py gui:=false cpu_lightweight_cameras:=true

# 6. Lancer la démonstration automatisée E2E (dans un autre terminal)
python3 scripts/run_e2e_demo.py
```

---

## Documentation

| Document | Contenu |
| --- | --- |
| [docs/ONBOARDING_AND_ARCHITECTURE.md](docs/ONBOARDING_AND_ARCHITECTURE.md) | Architecture globale ROS 2 + Gazebo (Lots L1–L8) et prise en main. |
| [docs/INTERFACE_CONTRACT.md](docs/INTERFACE_CONTRACT.md) | Contrat d'interfaces ROS 2 (topics, services, actions). |
| [docs/SAFETY_ANALYSIS.md](docs/SAFETY_ANALYSIS.md) | Analyse de sécurité fail-closed et ISO/TS 15066. |
| [docs/ROS1_ROS2_BRIDGE_GUIDE.md](docs/ROS1_ROS2_BRIDGE_GUIDE.md) | Guide du pont MotoROS ROS 1 ↔ ROS 2. |
| [docs/SUBSYSTEM_GUIDES.md](docs/SUBSYSTEM_GUIDES.md) | Guides détaillés par sous-système. |
| [docs/guide-utilisation.md](docs/guide-utilisation.md) | Guide d'utilisation et d'essai de l'IHM React et de l'orchestrateur L1. |
| [docs/architecture.md](docs/architecture.md) | Flux de données, contrat ROS 2 / WebSocket et architecture IHM + orchestrateur L1. |
