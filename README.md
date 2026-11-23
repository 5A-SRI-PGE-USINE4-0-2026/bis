# Usine 4.0 Collaborative — Démonstrateur Salle 315 (MFJA) · ROS 2 Jazzy & Gazebo Harmonic

Simulation complète **ROS 2 Jazzy + Gazebo Harmonic** du démonstrateur de ligne de production reconfigurable de la **Salle 315 (3ème étage de la MFJA, UPSSITECH — Département SRI)**, couvrant les lots **L1 à L8** :

- **L1 — Supervision, PlanSys2 / POPF & Sécurité Fail-Closed** (`usine40_supervision`) : planification PDDL (`domain_usine40.pddl`), replanification dynamique en cas de défaut, interlocks de zones, arrêt d'urgence global cascadé et surveillance collaborative **ISO/TS 15066**.
- **L2 — Perception & Contrôle Qualité ZED 2** (`usine40_perception`) : flux RGB-D ZED 2 Poste A & Poste B, détection OpenCV HSV + `minAreaRect` + filtrage profondeur des bras Yaskawa, flux HUD annotés 5 Hz.
- **L3 — Manipulation & Parité MotoROS ROS 1** (`usine40_manipulation`) : Yaskawa HC10DT (Poste A), Yaskawa HC10 (Poste B), Stäubli TX2-60L (reprise défauts), et couche de parité `/yaskawa_LEFT` & `/yaskawa_RIGHT`.
- **L4 — Intralogistique Montrac** (`usine40_montrac`) : navettes cinématiques boucles gauche/droite + pont de transfert inter-cellules trapézoïdal.
- **L5 — Logistique Collaborative TIAGo** (`usine40_tiago`) : navigation couloir nord Dijkstra, localisation monde sans dérive (`/usine40/world/dynamic_poses` + fallback odométrie SE(2)), postures 10-DOF et asservissement ISO/TS 15066.
- **L6 — Bringup Modulaire & Kit de Réutilisabilité** (`usine40_bringup`, `docs/`) : launch files par lot (`lot1`..`lot8`), MVP mono-station et simulation complète.
- **L7 — IHM Web Industrie 4.0** (`usine40_hmi`) : synoptique SVG Salle 315 temps réel, caméras ZED 2 MJPEG, jauges OEE/TRS, stepper PlanSys2, journal de traçabilité, E-Stop et toggle opérateur humain.
- **L8 — Langage Naturel → PlanSys2** (`usine40_supervision`) : parsing FR/EN, ancrage état cellule, génération POPF et validation fail-closed avant approbation explicite.

---

## Démonstration vidéo complète (Gazebo 3D + ZED 2 + Supervision)

- 🎬 **[docs/media/usine40_e2e_demo.mp4](docs/media/usine40_e2e_demo.mp4)** (`1280×720` H.264, `65 s`, `1.2 MB`) — enregistrement complet du cas d'usage : transport TIAGo Stock → Poste A, assemblage HC10DT, transfert Montrac + pont inter-cellules, conditionnement Poste B HC10, détection défaut ZED 2 (`NON_CONFORMING`), replanification dynamique PlanSys2/POPF, reprise de précision Stäubli TX2, re-contrôle `CONFORMING`, expédition TIAGo, test opérateur collaboratif ISO/TS 15066 et arrêt d'urgence global fail-closed.
- Reproduire la capture vidéo : `python3 scripts/record_e2e_video.py`

---

## Installation & Lancement rapide

```bash
# 1. Cloner ce dépôt
git clone https://github.com/guilhem0908/usine40-mfja-room315-sim.git
cd usine40-mfja-room315-sim

# 2. Cloner le dépôt amont MFJA (branche INTERNSHIP-ALI-2026) dans src/
git clone -b INTERNSHIP-ALI-2026 https://github.com/aip-primeca-occitanie/mfja_3rd_floor_gz.git src/mfja_3rd_floor_gz

# 3. Compiler le workspace (ROS 2 Jazzy)
bash scripts/build_workspace.sh

# 4. Exécuter les 119 tests unitaires
bash scripts/run_tests.sh

# 5. Lancer la simulation complète + IHM Web (port 8080)
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch usine40_bringup full_usine40_sim.launch.py gui:=false cpu_lightweight_cameras:=true

# 6. Lancer la démonstration automatisée E2E (dans un autre terminal)
python3 scripts/run_e2e_demo.py
```

## Documentation

- [docs/ONBOARDING_AND_ARCHITECTURE.md](docs/ONBOARDING_AND_ARCHITECTURE.md)
- [docs/INTERFACE_CONTRACT.md](docs/INTERFACE_CONTRACT.md)
- [docs/SAFETY_ANALYSIS.md](docs/SAFETY_ANALYSIS.md)
- [docs/ROS1_ROS2_BRIDGE_GUIDE.md](docs/ROS1_ROS2_BRIDGE_GUIDE.md)
- [docs/SUBSYSTEM_GUIDES.md](docs/SUBSYSTEM_GUIDES.md)
