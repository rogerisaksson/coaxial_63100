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

;; The walk's hips: the pelvis lists 9 to 10 deg, a woman's (8 to 10; `tools/sim/normal.py`), where the base
;; walk's 0.4 lists it under 3 and reads still-hipped, and turns a little further - a runway's sway toned down, its
;; stride left as it is (the catwalk's longer step felled the robot). Over nine paces, 0.55 to 0.82 m/s, the walk
;; stood every one so listed.
(stream_inject
  (sequence_id 204)
  (cpg_config (amplitude mode_pelvis_list 0.9) (amplitude mode_pelvis_turn 0.55)))

;; Hard obstacle impact above the robot's soles (past 0.30 of its weight, well above a doorway jamb graze):
;; cap forward drive so the compliant coaxial ankle roll does not yaw and slip past a trunk into brake.
(defsituation braced (pushed above 0.30) (borne below 0.5)
  (blend_duration 500ms)
  (cpg_config (amplitude mode_sagittal_drive 0.35)))
