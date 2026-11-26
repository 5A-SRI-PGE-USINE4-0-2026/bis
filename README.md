# Usine 4.0 — Salle 315 (MFJA)

Simulation ROS 2 Jazzy + Gazebo Harmonic et IHM Web de la cellule de production collaborative de la salle 315 (UPSSITECH — Département SRI).

![IHM de supervision — Vue Cellule](docs/images/ihm-cellule.png)

Démo vidéo complète (IHM + Gazebo 3D + ZED 2) : [docs/media/usine40_ihm_sim_e2e_demo.mp4](docs/media/usine40_ihm_sim_e2e_demo.mp4)

## Contenu du dépôt

- **Supervision & orchestrateur L1** (`usine40_supervision`, `ros2_ws/src/mfja_orchestrator`) : planification PDDL, sécurité ISO/TS 15066, arrêt d'urgence, pont WebSocket `:9090`.
- **Manipulation** (`usine40_manipulation`, `src/PGE/yaskawa`) : Yaskawa HC10DT (`/yaskawa_LEFT`) et HC10 (`/yaskawa_RIGHT`) pilotés par le contrôleur `ros2_control` + `motoros2_sim` de Niel (`src/PGE/` non modifié), Stäubli TX2-60L en reprise défauts.
- **Perception & logistique** (`usine40_perception`, `usine40_montrac`, `usine40_tiago`) : caméras ZED 2 Poste A/B (OpenCV), navettes Montrac intra-blocs, transfert inter-blocs par TIAGo.
- **IHM Web** (`src/`, `usine40_hmi`) : interface React/Vite (`:5173` ou `:8080/ihm/`).

## Lancer l'IHM seule (mode démo)

```bash
npm ci
npm run dev
```

Ouvrir [http://localhost:5173](http://localhost:5173) (sous PowerShell : `npm.cmd`).
Pour lancer l'orchestrateur L1 autonome en parallèle : `python3 scripts/run_orchestrator.py`.

## Lancer la simulation complète (ROS 2 Jazzy + Gazebo Harmonic)

```bash
git clone https://github.com/5A-SRI-PGE-USINE4-0-2026/bis.git
cd bis

# Dépendances amont (simu MFJA + interfaces MotoROS2)
git clone -b INTERNSHIP-ALI-2026 https://github.com/aip-primeca-occitanie/mfja_3rd_floor_gz.git src/mfja_3rd_floor_gz
bash scripts/setup_niel_yaskawa_deps.sh

# Build & tests
bash scripts/build_workspace.sh
bash scripts/run_tests.sh

# Lancement simulation + IHM
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch usine40_bringup full_usine40_sim.launch.py gui:=false cpu_lightweight_cameras:=true

# Scénario E2E (autre terminal)
python3 scripts/run_e2e_demo.py
```

## Documentation

- [Architecture globale (L1–L8)](docs/ONBOARDING_AND_ARCHITECTURE.md)
- [Contrat d'interfaces ROS 2](docs/INTERFACE_CONTRACT.md)
- [Analyse sécurité](docs/SAFETY_ANALYSIS.md)
- [Guides par sous-système](docs/SUBSYSTEM_GUIDES.md)
- [Guide IHM & orchestrateur L1](docs/guide-utilisation.md) · [Architecture IHM](docs/architecture.md)
