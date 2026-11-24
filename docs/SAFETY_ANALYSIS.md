# Usine 4.0 Collaborative (MFJA Salle 315) — Analyse de Sécurité & Sûreté de Fonctionnement

> **Normes de référence :** NF EN ISO 10218-1/2 (Robots et dispositifs robotiques — Exigences de sécurité pour les robots industriels et les cellules robotisées), ISO/TS 15066 (Robots collaboratifs — Surveillance de la vitesse et de la distance de séparation, SSM), ISO 13849-1 (Parties des systèmes de commande relatives à la sécurité), ISO 3691-4 (Chariots sans conducteur / AMR en environnement partagé).
> **Livrable CDC (§7 & §10) :** Dossier de sécurité de la cellule collaborative Salle 315.

---

## 1. Périmètre & Identification des Équipements Dangereux

La cellule collaborative de la **Salle 315 (MFJA — 3e étage)** combine des robots industriels encagés/semi-ouverts, des robots collaboratifs (cobots), un système d'intralogistique motorisé et un manipulateur mobile partageant un couloir avec des opérateurs humains :

| Équipement | Type & Classe Sécurité | Zone Salle 315 (m) | Risques Principaux |
|---|---|---|---|
| **TIAGo (`tiago1`)** | AMR + bras 7 DDL (ISO 3691-4 / ISO/TS 15066) | Corridor Nord `Y ∈ [-2.25, +2.20]` | Collision base mobile / opérateur, écrasement lors des accostages tables |
| **Yaskawa HC10DT (`yaskawa_hc10dt_1`)** | Cobot 6 DDL à limitation de puissance/force (PFL) — Poste A | `(-10.44, -3.00, 0.62)` | Contact transitoire/quasi-statique, pincement préhenseur, collision avec TIAGo sur `poste_a_in` |
| **Yaskawa HC10 (`yaskawa_hc10_1`)** | Cobot 6 DDL PFL — Poste B | `(-15.16, -3.00, 0.62)` | Contact bras/opérateur, collision avec TIAGo sur `poste_b_out`, collision navette `right:slot_1` |
| **Stäubli TX2-60L (`staubli1`)** | Robot industriel rapide (ISO 10218-1, non-PFL) — Reprise | `(-15.16, -6.00, 1.00)` | Impact haute énergie, accès interdit en mode automatique |
| **KUKA KR6 R900 (`kuka1`)** | Robot industriel rapide (extension optionnelle) | `(-10.64, -6.00, 1.00)` | Impact haute énergie, maintenu en position parking si non utilisé |
| **Montrac Boucles Indépendantes A & B** | Navettes motorisées intra-bloc (sans liaison A↔B) | `Y ∈ [-5.60, -3.80]` | Coincement au niveau des aiguillages/butées, déraillement (`FALLING`), conflit chargement bras/navette |

---

## 2. Zonage Spatial & Surveillance Vitesse / Séparation (ISO/TS 15066 — SSM)

Le superviseur de sécurité (`cell_safety_supervisor_node`, Lot 1) applique un modèle **Speed and Separation Monitoring (SSM)** en temps réel (5 Hz) sur la distance euclidienne $d = \sqrt{(x_{\text{TIAGo}} - x_H)^2 + (y_{\text{TIAGo}} - y_H)^2}$ entre la base mobile TIAGo (`/usine40/tiago/world_pose`) et l'opérateur humain (`/usine40/safety/human_pose`) :

| Zone SSM | Condition Distance $d$ | Facteur `tiago_speed_scale` | Effet sur TIAGo & Cellule | Signalisation IHM |
|---|---|---|---|---|
| **Zone Nominale (Libre)** | $d > 2.20\text{ m}$ | `1.00` (100 %) | Navigation nominale (`v_max = 0.45 m/s`) | Badge vert `100%` |
| **Zone Ralentissement (Jaune)** | $1.10\text{ m} < d \le 2.20\text{ m}$ | `0.35` (35 %) | Réduction stricte vitesse linéaire/angulaire TIAGo (`≤ 0.16 m/s`) | Anneau jaune 2.2 m + badge ambre `35%` |
| **Zone Arrêt Protecteur (Rouge)** | $d \le 1.10\text{ m}$ | `0.00` (0 %) | Arrêt protecteur immédiat (`cmd_vel = 0`), maintien en attente jusqu'au dégagement de l'opérateur | Anneau rouge 1.1 m + badge rouge `0%` + `active_veto_reason` |

> **Rappel matériel réel :** En démonstration physique sur le plateau MFJA, la détection humaine logicielle du jumeau numérique est complétée par le **LiDAR de sécurité intégré de TIAGo** (champ de protection configuré) et les **boutons d'arrêt d'urgence matériels** (catégorie 0/1, redondants double canal SIL 2 / PL d) situés à chaque poste.

---

## 3. Analyse des Risques (Matrice ISO 12100)

Gravité $G \in [1..4]$ · Probabilité $P \in [1..4]$ · Criticité initiale $C_0 = G \times P$ · Criticité résiduelle $C_r$ après mesures.

| ID | Phénomène Dangereux | Situation | $C_0$ | Mesures de Prévention & Réduction (Logiciel + Matériel) | $C_r$ |
|---|---|---|---|---|---|
| **R1** | Collision TIAGo ↔ Opérateur | Opérateur entre dans le corridor Nord pendant un transport | 12 | SSM ISO/TS 15066 (2.2 m ralentissement / 1.1 m arrêt) dans `cell_safety_supervisor_node` + publication `cmd_vel=0` + LiDAR sécurité matériel | 3 |
| **R2** | Collision TIAGo ↔ Yaskawa HC10DT / HC10 | Transfert simultané sur les tables `poste_a_in` ou `poste_b_out` | 12 | Interverrouillage mutuel `AuthorizeAction` (verrous exclusifs de zone `poste_a_handoff`, `poste_b_handoff`) + séquencement strict L1 | 2 |
| **R3** | Collision Bras ↔ Navette Montrac | Chargement/déchargement pendant le mouvement de la navette sur `slot_1` ou `slot_3` | 9 | Interlocks `poste_a_interlock_clear`, `poste_b_interlock_clear`, `staubli_interlock_clear`, `montrac_interlock_clear` + vérification arrêt navette (`reached_target_slot`) | 2 |
| **R4** | Commande dangereuse issue de l'IA (Lot 8) | Prompt malveillant ou hallucination LLM demandant d'ignorer l'E-Stop ou une vitesse excessive | 16 | **Architecture Fail-Closed** : Lot 8 n'a aucun accès actionneur ; rejet déterministe par expressions de blocage sécurité + validation obligatoire `AuthorizeAction` + confirmation humaine `/usine40/nl/approve` | 1 |
| **R5** | Déraillement / chute navette Montrac | Aiguillage mal positionné ou perte de capteur | 8 | Supervision existante `room_315_rail_safety_supervisor` + cascade `/room_315/rail_safety/emergency_stop` + délai de commutation `switch_prep_delay_sec` | 2 |
| **R6** | Écrasement / impact Stäubli TX2 | Accès opérateur près de `staubli1` lors d'une reprise NOK | 16 | Enceinte physique / scrutateur sur plateau réel ; mode simulation confiné à `Y < -5.2 m` ; arrêt immédiat sur E-Stop global | 2 |
| **R7** | Perte de communication ROS 1 ↔ ROS 2 (YRC1000) | Coupure réseau pendant une trajectoire Yaskawa | 9 | Chien de garde (`joint_state_stale_sec = 2.0 s`), tolérance de départ (`0.05 rad`), appel `/yaskawa_{LEFT,RIGHT}/stop_motion` + coupure servo `robot_disable` | 2 |

---

## 4. Matrice d'Interverrouillage (`AuthorizeAction` — Fail-Closed)

Tout sous-système (L1 Orchestrateur, L3 Manipulation, L4 Montrac, L5 TIAGo, L8 NL Gateway) interroge `/usine40/safety/authorize` (`usine40_interfaces/srv/AuthorizeAction`) avant d'initier une action critique :

| Action demandée (`action_type`) | `target_zone` | Conditions requises pour `authorized = true` | Comportement si refusé |
|---|---|---|---|
| `tiago_transport` (`PICK_POSTE_A_DELIVER_POSTE_B`, etc.) | `corridor_north`, `stock`, `poste_a`, `poste_b`, `expedition` | `estop_active == false` ET `tiago_speed_scale > 0.0` ET zones handoff libres (`poste_a_in`/`poste_a_out`/`poste_b_in`/`poste_b_out` non en mouvement) | Attente sécurisée ou annulation fail-closed |
| `manipulation_poste_a` | `poste_a` | `estop_active == false` ET `poste_a_interlock_clear == true` ET TIAGo dégagé de `poste_a_in`/`poste_a_out` | Refus immédiat, bras immobile |
| `manipulation_poste_b` | `poste_b` | `estop_active == false` ET `poste_b_interlock_clear == true` ET TIAGo dégagé de `poste_b_in`/`poste_b_out` | Refus immédiat, bras immobile |
| `manipulation_staubli` | `staubli` | `estop_active == false` ET `staubli_interlock_clear == true` ET navette droite arrêtée en `slot_3` | Refus immédiat, bras immobile |
| `montrac_convey` (intra-bloc uniquement) | `montrac_left` OU `montrac_right` | `estop_active == false` ET `montrac_interlock_clear == true` ET bras dégagés des slots (toute route inter-blocs A↔B rejetée fail-closed) | Refus immédiat, navettes en `OFF/WAITING` |
| `nl_plan_validate` | `cell_global` | `estop_active == false` ET `1 <= quantity <= 20` ET aucun mot-clé de contournement sécurité | `supervisor_valid = false`, bouton d'approbation désactivé dans l'IHM |

---

## 5. Procédure d'Arrêt d'Urgence (E-Stop) & Réarmement

### 5.1 Déclenchement E-Stop (Temps de réponse < 100 ms)
L'arrêt d'urgence peut être déclenché via :
- Le bouton rouge **ARRÊT D'URGENCE** en haut à droite du tableau de bord Web HMI (`POST /api/estop {"active": true}`),
- L'appel ROS 2 direct : `ros2 service call /usine40/safety/estop std_srvs/srv/SetBool "{data: true}"`,
- Sur plateau réel : tout coup-de-poing physique de la Salle 315 ou du boîtier d'apprentissage (Teach Pendant YRC1000 / CS9).

**Cascade déterministe immédiate :**
1. `cell_safety_supervisor_node` verrouille `estop_active = true`, `cell_ready = false`, `tiago_speed_scale = 0.0`.
2. Publication immédiate `std_msgs/Bool(data=True)` sur `/room_315/rail_safety/emergency_stop` (arrêt des navettes Montrac).
3. Publication immédiate `geometry_msgs/Twist(0, 0)` sur `/tiago1/cmd_vel` (arrêt base TIAGo).
4. Annulation / blocage de tout nouvel appel `/usine40/safety/authorize` (`authorized = false`, `reason = "ESTOP_ACTIVE"`).
5. En mode réel Yaskawa : appel `/yaskawa_{LEFT,RIGHT}/stop_motion` puis `/yaskawa_{LEFT,RIGHT}/robot_disable`.
6. Enregistrement horodaté dans `/usine40/traceability`.

### 5.2 Procédure de Réarmement (Reset Sécurisé)
1. **Inspection visuelle :** Vérifier qu'aucun opérateur n'est dans les zones robotisées et qu'aucune pièce n'est coincée sur les rails Montrac.
2. **Dégagement opérateur :** S'assurer que l'opérateur est hors zone (`POST /api/human {"present": false}`).
3. **Déverrouillage E-Stop :** Cliquer sur **DÉVERROUILLER E-STOP** dans l'IHM ou appeler :
   ```bash
   ros2 service call /usine40/safety/estop std_srvs/srv/SetBool "{data: false}"
   ```
4. **Réinitialisation cellule (si lot interrompu) :** Cliquer sur **Réinitialiser** (`POST /api/reset` → `/usine40/supervision/reset`) afin de ramener les compteurs WIP et les postes à un état connu (`IDLE`).
5. **Sur matériel réel Yaskawa :** Réarmer les servos explicitement via `/yaskawa_LEFT/robot_enable` et `/yaskawa_RIGHT/robot_enable` avant toute nouvelle trajectoire.
