;; ============================================================================
;; ATHLETIC & CALISTHENIC GYM POSTURES (lisp/humanoid/postures_base.lisp)
;; Balance, jump, and ballistic gait initiation archetypes.
;; ============================================================================

(extends "gait_base.lisp")

;; Soft-knee landing absorption spring prototype
(deftrait soft_land
  (latent_targets (mode_axial_compression 0.25) (mode_sagittal_shift 0.0) (mode_pitch_attitude 0.0))
  (impedance
    (stiffness mode_axial_compression 3000) (damping mode_axial_compression 600)
    (stiffness mode_sagittal_shift 600) (damping mode_sagittal_shift 300)
    (stiffness mode_pitch_attitude 1458) (damping mode_pitch_attitude 292)))

;; 8: crouch
(defbehavior crouch (extends stance_hold)
  (phase down
    (duration 2s) (blend_duration 500ms)
    (latent_targets (mode_axial_compression 0.6))
    (impedance (stiffness mode_axial_compression 8000) (damping mode_axial_compression 1200))))

;; 9: hop: loaded leant 13 deg, thrown by a spring that lets go 17 mm under the robot's standing
;; height - what it lets go to drawn as a push from rest over the throw: stepped, its knees were asked
;; 600 rad/s^2 more than the push could give and the step pitched the robot over -, its trunk turned
;; back through the throw to 6 deg behind upright, taking up what its legs' straightening spins it (held
;; upright it left with 4.7 N m s, landed 14 cm behind its take-off and stepped off the chair it hopped
;; on; 1.0 so, within 15 deg either way), landed on soft knees
(defbehavior hop
  (phase load
    (duration 600ms) (blend_duration 450ms)
    (latent_targets (mode_axial_compression 0.85) (mode_sagittal_shift -0.1) (mode_pitch_attitude 0.45))
    (impedance
      (stiffness mode_axial_compression 6000) (damping mode_axial_compression 900)
      (stiffness mode_sagittal_shift 1200) (damping mode_sagittal_shift 400))
    (cpg_override (halt_oscillators)))
  (phase throw
    (duration 150ms) (blend_duration 150ms) (shape parabolic)
    (latent_targets (mode_axial_compression 0.15) (mode_pitch_attitude -0.2))
    (impedance
      (stiffness mode_axial_compression 20000) (damping mode_axial_compression 0)
      (stiffness mode_pitch_attitude 0) (damping mode_pitch_attitude 200)))
  (phase land (use soft_land)
    (duration 700ms)))

;; 0: on one sole, the other off the floor: it leaves once the robot's weight is over - carried over first, then
;; the other asked off. Asked together, the leg asked released held the robot's legs' modes where they stood till it
;; was free (`cascade.released`), its weight between its soles (151 and 139 N): it left on its own 2-3 s on, off
;; the robot's balance, and the robot stepped from sole to sole
(defbehavior one_sole (extends stance_hold)
  (phase carry
    (duration 1s) (blend_duration 800ms)
    (latent_targets (mode_lateral_shift 0.92) (mode_pelvis_list 0.0))
    (impedance
      (stiffness mode_axial_compression 6000) (damping mode_axial_compression 800)
      (stiffness mode_lateral_shift 3000) (damping mode_lateral_shift 600)
      (stiffness mode_pelvis_list 1500) (damping mode_pelvis_list 300)))
  (phase over
    (duration 3s) (blend_duration 800ms)
    (latent_targets (mode_lateral_shift 0.92) (mode_limb_lift -1.0) (mode_pelvis_list 0.0))
    (impedance
      (stiffness mode_axial_compression 6000) (damping mode_axial_compression 800)
      (stiffness mode_lateral_shift 3000) (damping mode_lateral_shift 600)
      (stiffness mode_pelvis_list 1500) (damping mode_pelvis_list 300))))

;; the robot's weight over one sole
(defbehavior weight_shift (extends stance_hold)
  (phase over
    (duration 3s) (blend_duration 500ms)
    (latent_targets (mode_lateral_shift 1.0))
    (impedance (stiffness mode_lateral_shift 3000) (damping mode_lateral_shift 600))))

(defbehavior bow (extends stance_hold)
  (phase forward
    (duration 2s) (blend_duration 500ms)
    (latent_targets (mode_pitch_attitude 0.5))))

;; ballistic walk from rest: crisp APA unweighting directly into stride
(defbehavior ballistic_walk
  (phase apa (use forward_gait)
    (duration 600ms) (blend_duration 300ms)
    (latent_targets (mode_axial_compression 0.065) (mode_pitch_attitude 0.03))
    (cpg_config
      (frequency 0.96Hz)
      (amplitude mode_lateral_shift 0.30) (amplitude mode_sagittal_drive 0.42)
      (amplitude mode_limb_lift 1.00) (amplitude mode_foot_rock 0.0)
      (amplitude mode_pelvis_list 0.40) (amplitude mode_pelvis_turn 0.40)
      (amplitude mode_arm_swing 0.65)))
  (phase stride (use forward_rhythm)
    (duration 60s) (blend_duration 550ms)
    (latent_targets (mode_axial_compression 0.065) (mode_pitch_attitude 0.03) (mode_arm_fold 0.6))
    (cpg_config
      (frequency 0.98Hz)
      (amplitude mode_lateral_shift 0.28) (amplitude mode_sagittal_drive 0.70)
      (amplitude mode_limb_lift 1.08) (amplitude mode_foot_rock 0.65)
      (amplitude mode_pelvis_list 0.38) (amplitude mode_pelvis_turn 0.40)
      (amplitude mode_arm_swing 0.77))))

;; the first step of the robot's walk, symmetric: lateral target 0.0 by measure. A stance shift set here
;; (-0.012, an APA by hand) leaks a crab ask through the walk's 2000 ms blend (impedance's `across`), a
;; lateral push on a 0.1 floor: ice, ice_told and play_moves fell at every start, the stance sole sliding
;; back at 3.0 s, for 40 of 40 at 0.0; the first step's 16 cm lateral lurch is the green reference's too -
;; an APA is the law's let-go gate to build (momentum_pivots.lisp, ignite-cyclic-clock), no target here
(defbehavior init_walk
  (phase init (use stride_spring)
    (duration 700ms) (blend_duration 350ms)
    (latent_targets (mode_axial_compression 0.03) (mode_pitch_attitude 0.02) (mode_lateral_shift 0.0)
                    (mode_arm_fold 0.6))
    (impedance (stiffness mode_axial_compression 3200))
    (cpg_config
      (enable true) (frequency 0.92Hz)
      (amplitude mode_lateral_shift 0.31) (amplitude mode_sagittal_drive 0.35)
      (amplitude mode_limb_lift 0.95) (amplitude mode_foot_rock 0.0)
      (amplitude mode_pelvis_list 0.35) (amplitude mode_pelvis_turn 0.20)
      (amplitude mode_arm_swing 0.57)
      (phase_offset mode_lateral_shift mode_sagittal_drive 108deg)
      (phase_offset mode_pelvis_list mode_sagittal_drive 108deg))))

;; the robot's march, the jog's slot: a power walk at 1.25 Hz, its drive 0.85 (the rhythm's
;; `run_drive`: at 1.0 it fell setting out) for 1.41 m/s on 0.55 m steps, its pelvis turned
;; 0.8 (9 deg, a power walk's 8-12) and each limb swinging 0.48 of a turn (`stride.swings`, a power walk's
;; duty 0.51): its hip passes its clamp 12 times in 6 s, p99 102 N m (at 1.3 Hz on 0.40 of a turn,
;; 190-460), the robot's landing knee 22 deg and 15 after
(defbehavior jog (extends jog)
  (phase apa
    (latent_targets (mode_axial_compression 0.075) (mode_pitch_attitude 0.01))
    (cpg_config
      (frequency 1.25Hz)
      (amplitude mode_lateral_shift 0.28) (amplitude mode_sagittal_drive 0.85)
      (amplitude mode_limb_lift 1.04) (amplitude mode_foot_rock 0.60)
      (amplitude mode_pelvis_list 0.35) (amplitude mode_pelvis_turn 0.8)
      (amplitude mode_arm_swing 0.80)))
  (phase run
    (latent_targets (mode_axial_compression 0.075) (mode_pitch_attitude 0.01))
    (cpg_config
      (frequency 1.25Hz)
      (amplitude mode_sagittal_drive 0.85) (amplitude mode_limb_lift 1.06)
      (amplitude mode_foot_rock 0.64) (amplitude mode_pelvis_list 0.36)
      (amplitude mode_pelvis_turn 0.8) (amplitude mode_arm_swing 0.85))))

