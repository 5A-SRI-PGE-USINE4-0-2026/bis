;; UPSSITECH SRI Usine 4.0 Collaborative (MFJA Room 315)
;; PlanSys2 / POPF-compatible PDDL 2.1 durative-action domain modeling
;; the collaborative production workflow, ZED 2 visual QC, TIAGo-exclusive
;; Bloc A -> Bloc B inter-zone mobile transport (no A-B conveyor link),
;; intra-Bloc-B Montrac routing, and dynamic Staubli TX2 rework replanning.

(define (domain usine40-collaborative-cell)
  (:requirements :strips :typing :durative-actions)

  (:types
    part
    zone
    station
    robot
    camera
  )

  (:predicates
    ;; Global fail-closed safety invariant
    (cell_safe)

    ;; Workpiece location & lifecycle state
    (part_at ?p - part ?z - zone)
    (part_raw ?p - part)
    (pre_op1_verified ?p - part)
    (part_op1_done ?p - part)
    (post_op1_verified ?p - part)
    (part_at_poste_b_in ?p - part)
    (part_op2_done ?p - part)
    (qc_passed ?p - part)
    (ready_for_unload ?p - part)
    (unloaded_at_poste_b ?p - part)
    (part_delivered ?p - part)

    ;; Dynamic rework predicates (intra-Bloc B)
    (part_defective ?p - part)
    (staged_for_rework ?p - part)
    (at_rework_station ?p - part)
    (part_reworked ?p - part)
    (returned_from_rework ?p - part)
    (recheck_staged ?p - part)
    (post_rework_qc_passed ?p - part)

    ;; Static cell topology & resource roles (Bloc A & Bloc B rails are physically separate)
    (is_stock_zone ?z - zone)
    (is_poste_a_in ?z - zone)
    (is_poste_a_out ?z - zone)
    (is_poste_b_in ?z - zone)
    (is_right_slot1 ?z - zone)
    (is_right_slot3 ?z - zone)
    (is_poste_b_fixture ?z - zone)
    (is_poste_b_out ?z - zone)
    (is_expedition_zone ?z - zone)

    (station_poste_a ?s - station)
    (station_poste_b ?s - station)
    (station_staubli ?s - station)

    (robot_is_tiago ?r - robot)
    (robot_is_montrac_b ?r - robot)
    (robot_at_station ?r - robot ?s - station)
    (robot_idle ?r - robot)
    (camera_for_zone ?c - camera ?z - zone)
  )

  ;; 1. TIAGo delivers raw workpiece from Stock to Poste A input handoff
  (:durative-action tiago_deliver_poste_a
    :parameters (?p - part ?r - robot ?z_from - zone ?z_to - zone)
    :duration (= ?duration 8)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_raw ?p))
      (at start (is_stock_zone ?z_from))
      (at start (is_poste_a_in ?z_to))
      (at start (robot_is_tiago ?r))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (robot_idle ?r))
    )
  )

  ;; 2. ZED 2 Poste A pre-Op1 visual presence and orientation verification
  (:durative-action zed_inspect_pre_op1
    :parameters (?p - part ?c - camera ?z - zone)
    :duration (= ?duration 2)
    :condition (and
      (at start (part_at ?p ?z))
      (at start (part_raw ?p))
      (at start (is_poste_a_in ?z))
      (at start (camera_for_zone ?c ?z))
      (over all (cell_safe))
    )
    :effect (and
      (at end (pre_op1_verified ?p))
    )
  )

  ;; 3. Yaskawa HC10DT Poste A Op1 assembly and staging at Poste A output handoff for TIAGo
  (:durative-action yaskawa_poste_a_op1
    :parameters (?p - part ?r - robot ?s - station ?z_from - zone ?z_to - zone)
    :duration (= ?duration 7)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_raw ?p))
      (at start (pre_op1_verified ?p))
      (at start (is_poste_a_in ?z_from))
      (at start (is_poste_a_out ?z_to))
      (at start (station_poste_a ?s))
      (at start (robot_at_station ?r ?s))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at start (not (part_raw ?p)))
      (at end (part_at ?p ?z_to))
      (at end (part_op1_done ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 4. ZED 2 Poste A post-Op1 assembly confirmation at Poste A handoff
  (:durative-action zed_inspect_post_op1
    :parameters (?p - part ?c - camera ?z - zone)
    :duration (= ?duration 2)
    :condition (and
      (at start (part_at ?p ?z))
      (at start (part_op1_done ?p))
      (at start (is_poste_a_out ?z))
      (at start (camera_for_zone ?c ?z))
      (over all (cell_safe))
    )
    :effect (and
      (at end (post_op1_verified ?p))
    )
  )

  ;; 5. TIAGo mobile transfer from Bloc A output handoff to Bloc B input handoff
  ;; (Exclusive inter-bloc transport — no conveyor connects Bloc A and Bloc B)
  (:durative-action tiago_transfer_a_to_b
    :parameters (?p - part ?r - robot ?z_from - zone ?z_to - zone)
    :duration (= ?duration 9)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_op1_done ?p))
      (at start (post_op1_verified ?p))
      (at start (is_poste_a_out ?z_from))
      (at start (is_poste_b_in ?z_to))
      (at start (robot_is_tiago ?r))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (part_at_poste_b_in ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 6. Yaskawa HC10 Poste B Op2 conditioning from TIAGo handoff to QC fixture
  (:durative-action yaskawa_poste_b_op2
    :parameters (?p - part ?r - robot ?s - station ?z_from - zone ?z_to - zone)
    :duration (= ?duration 7)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_at_poste_b_in ?p))
      (at start (is_poste_b_in ?z_from))
      (at start (is_poste_b_fixture ?z_to))
      (at start (station_poste_b ?s))
      (at start (robot_at_station ?r ?s))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (part_op2_done ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 7. ZED 2 Poste B visual quality control inspection
  (:durative-action zed_qc_poste_b
    :parameters (?p - part ?c - camera ?z - zone)
    :duration (= ?duration 2)
    :condition (and
      (at start (part_at ?p ?z))
      (at start (part_op2_done ?p))
      (at start (is_poste_b_fixture ?z))
      (at start (camera_for_zone ?c ?z))
      (over all (cell_safe))
    )
    :effect (and
      (at end (qc_passed ?p))
      (at end (ready_for_unload ?p))
    )
  )

  ;; 8. Poste B stages non-conforming workpiece onto intra-Bloc-B Right slot_1 for rework
  (:durative-action stage_for_rework
    :parameters (?p - part ?r - robot ?s - station ?z_from - zone ?z_to - zone)
    :duration (= ?duration 5)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_defective ?p))
      (at start (is_poste_b_fixture ?z_from))
      (at start (is_right_slot1 ?z_to))
      (at start (station_poste_b ?s))
      (at start (robot_at_station ?r ?s))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (staged_for_rework ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 9. Intra-Bloc-B Montrac right loop conveys defective part from Poste B (slot_1) to Staubli (slot_3)
  (:durative-action montrac_convey_b_to_staubli
    :parameters (?p - part ?r - robot ?z_from - zone ?z_to - zone)
    :duration (= ?duration 6)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (staged_for_rework ?p))
      (at start (is_right_slot1 ?z_from))
      (at start (is_right_slot3 ?z_to))
      (at start (robot_is_montrac_b ?r))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (at_rework_station ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 10. Staubli TX2 precision rework station repairs defect
  (:durative-action staubli_rework
    :parameters (?p - part ?r - robot ?s - station ?z_slot - zone)
    :duration (= ?duration 8)
    :condition (and
      (at start (part_at ?p ?z_slot))
      (at start (part_defective ?p))
      (at start (at_rework_station ?p))
      (at start (is_right_slot3 ?z_slot))
      (at start (station_staubli ?s))
      (at start (robot_at_station ?r ?s))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_defective ?p)))
      (at end (part_reworked ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 11. Intra-Bloc-B Montrac right loop returns reworked part from Staubli (slot_3) to Poste B (slot_1)
  (:durative-action montrac_convey_staubli_to_b
    :parameters (?p - part ?r - robot ?z_from - zone ?z_to - zone)
    :duration (= ?duration 6)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_reworked ?p))
      (at start (is_right_slot3 ?z_from))
      (at start (is_right_slot1 ?z_to))
      (at start (robot_is_montrac_b ?r))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (returned_from_rework ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 12. Poste B reloads reworked part onto QC fixture for post-rework verification
  (:durative-action yaskawa_poste_b_recheck
    :parameters (?p - part ?r - robot ?s - station ?z_from - zone ?z_to - zone)
    :duration (= ?duration 5)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (returned_from_rework ?p))
      (at start (is_right_slot1 ?z_from))
      (at start (is_poste_b_fixture ?z_to))
      (at start (station_poste_b ?s))
      (at start (robot_at_station ?r ?s))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (recheck_staged ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 13. ZED 2 Poste B post-rework visual quality confirmation
  (:durative-action zed_qc_post_rework
    :parameters (?p - part ?c - camera ?z - zone)
    :duration (= ?duration 2)
    :condition (and
      (at start (part_at ?p ?z))
      (at start (recheck_staged ?p))
      (at start (is_poste_b_fixture ?z))
      (at start (camera_for_zone ?c ?z))
      (over all (cell_safe))
    )
    :effect (and
      (at end (post_rework_qc_passed ?p))
      (at end (part_op2_done ?p))
      (at end (ready_for_unload ?p))
    )
  )

  ;; 14. Poste B unloads conforming finished part to Poste B output handoff
  (:durative-action yaskawa_poste_b_unload
    :parameters (?p - part ?r - robot ?s - station ?z_from - zone ?z_to - zone)
    :duration (= ?duration 5)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (part_op2_done ?p))
      (at start (ready_for_unload ?p))
      (at start (is_poste_b_fixture ?z_from))
      (at start (is_poste_b_out ?z_to))
      (at start (station_poste_b ?s))
      (at start (robot_at_station ?r ?s))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (unloaded_at_poste_b ?p))
      (at end (robot_idle ?r))
    )
  )

  ;; 15. TIAGo transports finished conforming part from Poste B output to Expedition
  (:durative-action tiago_deliver_expedition
    :parameters (?p - part ?r - robot ?z_from - zone ?z_to - zone)
    :duration (= ?duration 8)
    :condition (and
      (at start (part_at ?p ?z_from))
      (at start (unloaded_at_poste_b ?p))
      (at start (is_poste_b_out ?z_from))
      (at start (is_expedition_zone ?z_to))
      (at start (robot_is_tiago ?r))
      (at start (robot_idle ?r))
      (over all (cell_safe))
    )
    :effect (and
      (at start (not (robot_idle ?r)))
      (at start (not (part_at ?p ?z_from)))
      (at end (part_at ?p ?z_to))
      (at end (part_delivered ?p))
      (at end (robot_idle ?r))
    )
  )
)
