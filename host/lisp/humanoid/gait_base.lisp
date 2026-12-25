;; ============================================================================
;; BASE GAIT TRAITS & CORE STRIDE PROGRESSIONS (lisp/humanoid/gait_base.lisp)
;; Reusable orthokinematic trait prototypes and foundational stride streams.
;; ============================================================================

;; Static support-polygon posture with CPG halted
(deftrait stance_hold
  (cpg_override (halt_oscillators))
  (task_constraints (maintain_zmp (polygon support_polygon))))

;; Standard compliant leg and foot-rock springs for dynamic stepping
(deftrait stride_spring
  (impedance
    (stiffness mode_axial_compression 3000) (damping mode_axial_compression 600)
    (stiffness mode_lateral_shift 3000) (damping mode_lateral_shift 300)
    (stiffness mode_sagittal_shift 0) (damping mode_sagittal_shift 260)
    (stiffness mode_foot_rock 2400) (damping mode_foot_rock 240))
  (task_constraints (maintain_zmp (polygon dynamic_footprint))))

;; Standard forward CPG phase offsets: sway & list 108 deg ahead of drive
(deftrait forward_rhythm
  (cpg_config
    (enable true)
    (phase_offset mode_lateral_shift mode_sagittal_drive 108deg)
    (phase_offset mode_pelvis_list mode_sagittal_drive 108deg)
    (phase_offset mode_pelvis_turn mode_sagittal_drive 0deg)
    (phase_offset mode_arm_swing mode_sagittal_drive 0deg)
    (phase_offset mode_foot_rock mode_sagittal_drive 0deg)))

;; Composite forward gait prototype: posture targets + springs + CPG phase coupling, the elbows hanging bent as a
;; person's do, a fold a gait keeps unless it says another (docs/findings/arms.md)
(deftrait forward_gait (extends stride_spring forward_rhythm)
  (latent_targets
    (mode_axial_compression 0.04)
    (mode_pitch_attitude 0.0)
    (mode_sagittal_shift 0.0)
    (mode_lateral_shift 0.0)
    (mode_arm_fold 0.6)))

;; Composite reverse / lateral gait prototype
(deftrait reverse_gait (extends stride_spring)
  (latent_targets
    (mode_axial_compression 0.04)
    (mode_pitch_attitude 0.0)
    (mode_sagittal_shift 0.0)
    (mode_pelvis_turn 0.0)
    (mode_stance_width 0.0))
  (cpg_config
    (enable true)
    (frequency 0.85Hz)
    (amplitude mode_lateral_shift 0.28)
    (amplitude mode_sagittal_drive 0.2)
    (amplitude mode_limb_lift 0.95)
    (amplitude mode_foot_rock 0.0)
    (amplitude mode_pelvis_list 0.0)
    (amplitude mode_pelvis_turn 0.0)
    (amplitude mode_arm_swing 0.0)
    (amplitude mode_stance_width 0.0)
    (phase_offset mode_lateral_shift mode_sagittal_drive -108deg)))

;; Shared deceleration / braking phase prototype: blended over one stride of its rhythm, both soles
;; braking the robot (se2.BRAKE_S)
(deftrait gait_brake
  (duration 1800ms)
  (blend_duration 1176ms)
  (impedance (stiffness mode_foot_rock 2400) (damping mode_foot_rock 240))
  (cpg_config
    (frequency 0.85Hz)
    (amplitude mode_lateral_shift 0.28)
    (amplitude mode_sagittal_drive 0.04)
    (amplitude mode_limb_lift 0.7)
    (amplitude mode_arm_swing 0.0))
  (task_constraints (maintain_zmp (polygon dynamic_footprint))))

;; stand
(stream_inject
  (sequence_id 201)
  (blend_duration 500ms)
  (latent_targets (mode_axial_compression 0.0) (mode_pitch_attitude 0.0))
  (impedance
    (stiffness mode_axial_compression 2985.9375) (damping mode_axial_compression 597.5602)
    (stiffness mode_lateral_shift 3000) (damping mode_lateral_shift 300)
    (stiffness mode_sagittal_shift 300) (damping mode_sagittal_shift 150))
  (cpg_config (enable false)))

;; sway from sole to sole, no steps: the robot's ZMP into each sole in turn
(stream_inject (use forward_rhythm)
  (sequence_id 202)
  (blend_duration 1500ms)
  (cpg_config
    (frequency 0.9Hz)
    (amplitude mode_lateral_shift 0.30)
    (amplitude mode_sagittal_drive 0.0)))

;; step: 0.12 m/s. Along the robot's way it is damped to its cruise, held to no place
(stream_inject
  (sequence_id 203)
  (blend_duration 1500ms)
  (impedance
    (stiffness mode_sagittal_shift 0) (damping mode_sagittal_shift 150)
    (stiffness mode_foot_rock 2400) (damping mode_foot_rock 240))
  (cpg_config (amplitude mode_sagittal_drive 0.2) (amplitude mode_limb_lift 0.9953))
  (task_constraints (maintain_zmp (polygon dynamic_footprint))))

;; walk on: 1.16 m/s, a woman's normal pace at the robot's leg (1.26 m/s at 0.85 m). The robot's
;; soles rock heel to toe, its pelvis lists and turns, its arms swing. The robot's pace from the
;; robot's rhythm, 2.3 steps a second: a step past 0.6 m lands its knee bent 40-48 deg (the
;; robot's drive 0.95 at 1 Hz) and spends it. The robot's legs 0.03 shorter than standing (0.065
;; landed its knee at 26 deg, this 23 and 11 after, its hip held through the handover on its
;; trailing heel: `stride.vaults`); its drive 0.85 for 1.2 m/s there. The robot's shoulders swing 24 deg and its
;; elbows 15 about 25, a person's 23 and 18 about 27
(stream_inject
  (sequence_id 204)
  (blend_duration 2000ms)
  (latent_targets (mode_axial_compression 0.03) (mode_pitch_attitude 0.0) (mode_lateral_shift 0.0)
                  (mode_arm_fold 0.6))
  (cpg_config
    (frequency 1.15Hz)
    (amplitude mode_sagittal_drive 0.85)
    (amplitude mode_foot_rock 0.6)
    (amplitude mode_pelvis_list 0.43)
    (amplitude mode_pelvis_turn 0.22)
    (amplitude mode_arm_swing 0.65)))

;; back: the same rhythm, the robot's sway and its list the other side of its drive
(stream_inject (use reverse_gait)
  (sequence_id 205)
  (blend_duration 1500ms))

;; 6: trip: quick tripping small steps with stiff arms and flat soles
(defbehavior trip
  (phase mincing (use forward_gait)
    (duration 60s) (blend_duration 500ms)
    (latent_targets (mode_axial_compression 0.03) (mode_arm_fold 0.0))
    (cpg_config
      (frequency 1.08Hz)
      (amplitude mode_lateral_shift 0.28) (amplitude mode_sagittal_drive 0.22)
      (amplitude mode_limb_lift 0.85) (amplitude mode_foot_rock 0.0)
      (amplitude mode_pelvis_list 0.15) (amplitude mode_pelvis_turn 0.1)
      (amplitude mode_arm_swing 0.05)))
  (phase brake (use gait_brake)))

;; 7: jog: brisk high-cadence gait with deeper knee flexion and strong arm drive, its elbows held at a right angle
;; and its shoulders 18 deg back as a person's in a run: 95 deg and 22 of swing, a person's 105 and 13
(defbehavior jog
  (phase apa (use forward_gait)
    (duration 550ms) (blend_duration 280ms)
    (latent_targets (mode_arm_fold 4.2) (mode_arm_reach -0.9))
    (impedance (stiffness mode_axial_compression 3200))
    (cpg_config
      (frequency 0.94Hz)
      (amplitude mode_lateral_shift 0.30) (amplitude mode_sagittal_drive 0.60)
      (amplitude mode_limb_lift 1.04) (amplitude mode_foot_rock 0.0)
      (amplitude mode_pelvis_list 0.42) (amplitude mode_pelvis_turn 0.42)
      (amplitude mode_arm_swing 0.95)))
  (phase run
    (duration 60s) (blend_duration 500ms)
    (latent_targets (mode_axial_compression 0.045) (mode_pitch_attitude 0.015)
                    (mode_arm_fold 4.2) (mode_arm_reach -0.9))
    (cpg_config
      (frequency 0.95Hz)
      (amplitude mode_sagittal_drive 0.68) (amplitude mode_limb_lift 1.04)
      (amplitude mode_foot_rock 0.64) (amplitude mode_pelvis_list 0.44)
      (amplitude mode_pelvis_turn 0.44) (amplitude mode_arm_swing 1.0)))
  (phase brake (use gait_brake)
    (blend_duration 1205ms)
    (latent_targets (mode_axial_compression 0.02) (mode_pitch_attitude 0.0))
    (cpg_config
      (frequency 0.83Hz)
      (amplitude mode_limb_lift 0.8) (amplitude mode_foot_rock 0.0)
      (amplitude mode_pelvis_list 0.15) (amplitude mode_pelvis_turn 0.1)
      (amplitude mode_arm_swing 0.1))))

