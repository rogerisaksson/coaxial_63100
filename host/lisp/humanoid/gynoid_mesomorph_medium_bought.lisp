;; ============================================================================
;; GYNOID MESOMORPH MEDIUM ON BOUGHT DRIVES (lisp/humanoid/gynoid_mesomorph_medium_bought.lisp)
;; The robot's text whole (gynoid_mesomorph_medium.lisp) on the build machine/humanoids/
;; gynoid_mesomorph_medium_bought.toml: its manifest first, so the robot's numbers are its.
;; ============================================================================

(include "builds/gynoid_mesomorph_medium_bought.manifest.lisp")
(extends "gynoid_mesomorph_medium.lisp")

;; Stiffen pelvic list tracking across coaxial ankle-roll compliance from step (#203) into walk (#204).
(stream_inject
  (sequence_id 203)
  (impedance (stiffness mode_pelvis_list 1500) (damping mode_pelvis_list 280)))

;; Hard obstacle impact above the robot's soles (past 0.30 of its weight, well above a doorway jamb graze):
;; cap forward drive so the compliant coaxial ankle roll does not yaw and slip past a trunk into brake.
(defsituation braced (pushed above 0.30) (borne below 0.5)
  (blend_duration 500ms)
  (cpg_config (amplitude mode_sagittal_drive 0.35)))
