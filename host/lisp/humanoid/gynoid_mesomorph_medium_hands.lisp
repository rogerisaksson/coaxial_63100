;; ============================================================================
;; GYNOID MESOMORPH MEDIUM WITH HANDS THAT GRIP (lisp/humanoid/gynoid_mesomorph_medium_hands.lisp)
;; The robot's own text whole (gynoid_mesomorph_medium_coax.lisp) on the build machine/humanoids/
;; gynoid_mesomorph_medium_hands.toml: its manifest last, so the robot's numbers are its.
;; ============================================================================

(extends "gynoid_mesomorph_medium_coax.lisp")
(include "builds/gynoid_mesomorph_medium_hands.manifest.lisp")

;; carry: a walk with what its hands hold before it, clear of its legs: its elbows at a right angle as the jog's, its arms
;; still, its drive and its rhythm a stroll's
(defbehavior carry
  (phase stroll (use forward_gait)
    (duration 60s) (blend_duration 1500ms)
    (latent_targets (mode_axial_compression 0.03) (mode_arm_fold 4.2) (mode_arm_reach 0.0))
    (cpg_config
      (frequency 1.0Hz)
      (amplitude mode_sagittal_drive 0.55) (amplitude mode_foot_rock 0.5)
      (amplitude mode_pelvis_list 0.40) (amplitude mode_pelvis_turn 0.15)
      (amplitude mode_arm_swing 0.0)))
  (phase brake (use gait_brake)))
