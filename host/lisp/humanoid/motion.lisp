;; ============================================================================
;; DAILY STUNTS & TERRAIN TRAVERSALS (lisp/humanoid/motion.lisp)
;; Furniture transitions, multi-surface gaits, and capture-point shove reflexes.
;; ============================================================================

(extends "postures_base.lisp")

;; Symmetric two-footed jump clearance trait
(deftrait two_footed
  (latent_targets (mode_limb_lift 0.0)))

;; sit_chair, rise_chair, lie_bed and rise_bed: the ortho-DSP suite's maneuvers (machine/texts/maneuver.py)


;; The robot's standing rest's springs (its manifest's): said where a move starts from a stand as from a rest. The kneel on
;; the stand's own, 2986 for 8300, let the robot's hips ride up as it tipped, 0.47 to 0.71 m, and it hung bent back over
;; its soles where it sits down from a rest
(deftrait rest_spring
  (impedance (stiffness mode_axial_compression 8300) (damping mode_axial_compression 1050)
             (stiffness mode_lateral_shift 4594.9) (damping mode_lateral_shift 525)
             (stiffness mode_sagittal_shift 1584.5) (damping mode_sagittal_shift 375)))

;; lie down where the robot stands: crouch to its modes' floor, then the drives soft and the pitch
;; let go - gravity lays it, the fall window's own quiet (45 N passive); it rests till a rise
(defbehavior lie_floor (extends stance_hold rest_spring)
  (phase kneel
    (duration 2500ms) (blend_duration 1200ms)
    (latent_targets (mode_axial_compression 3.2) (mode_pitch_attitude 0.20) (mode_arm_swing 0.0)
                    (mode_arm_reach -1.4))
    (impedance (stiffness mode_arm_swing 1200) (damping mode_arm_swing 120)
               (stiffness mode_arm_reach 1200) (damping mode_arm_reach 120)))
  (phase tip
    (duration 2000ms) (blend_duration 1500ms)
    (latent_targets (mode_axial_compression 4.0) (mode_pitch_attitude -2.0)
                    (mode_arm_swing 0.0) (mode_arm_reach -3.9))
    (impedance (stiffness mode_axial_compression 400) (damping mode_axial_compression 150)
               (stiffness mode_pitch_attitude 150) (damping mode_pitch_attitude 60)
               (stiffness mode_arm_swing 1200) (damping mode_arm_swing 120)
               (stiffness mode_arm_reach 1200) (damping mode_arm_reach 120))
    (task_constraints (maintain_zmp (polygon 0))
                      (contact_manifolds (plantar 0.0) (ischial 1.0) (trochanter 0.6) (dorsal 1.0)
                                         (palmar 0.6))))
  (phase floor_rest (use tip)
    (duration 60s) (blend_duration 800ms)
    (latent_targets (mode_axial_compression 0.0) (mode_pitch_attitude -2.4))
    (impedance (stiffness mode_axial_compression 5) (damping mode_axial_compression 120)
               (stiffness mode_pitch_attitude 5) (damping mode_pitch_attitude 60)
               (stiffness mode_sagittal_shift 5) (damping mode_sagittal_shift 60)
               (stiffness mode_lateral_shift 5) (damping mode_lateral_shift 60)
               (stiffness mode_arm_swing 5) (damping mode_arm_swing 30)
               (stiffness mode_arm_reach 5) (damping mode_arm_reach 30))
    (task_constraints (maintain_zmp (polygon 0))
                      (contact_manifolds (plantar 0.0) (ischial 1.0) (trochanter 0.6) (dorsal 1.0)))))

;; up off the floor however the robot lies: a move of its joints (suite/floor_exit.lisp, bound to get_up by
;; `machine.moves.clocked`) brings it over its soles to a crouch, its text's rows waiting, and its law stands it up from
;; there by the chair's own thrust. All of it may bear it on the way (wake); its soles alone are told from get_up on, else
;; its legs' springs stay melted as it lay (`melt.step`) and it sinks from the crouch at 0.5 m/s. get_up says the crouch
;; the move leaves it in, so its height is asked on from there: latched instead (`latch`), a leg read as lifted held its
;; legs' modes where they were, and it stepped back three times
(defbehavior rise_floor (extends stance_hold)
  (phase wake
    (duration 20ms) (blend_duration 20ms)
    (task_constraints (contact_manifolds (plantar 1.0) (ischial 0.01) (trochanter 0.01) (dorsal 0.01) (palmar 0.01))))
  (phase get_up
    (duration 20ms) (blend_duration 20ms)
    (latent_targets (mode_axial_compression 2.96) (mode_pitch_attitude 1.71) (mode_sagittal_shift 0.0)
                    (mode_arm_reach 3.28) (mode_arm_fold -0.68))
    (task_constraints (contact_manifolds (plantar 1.0) (ischial 0.0) (trochanter 0.0) (dorsal 0.0) (palmar 0.0)))
    (impedance (stiffness mode_arm_swing 1328000) (damping mode_arm_swing 2656)))
  (phase stand
    (duration 1400ms) (blend_duration 1400ms) (shape hermite_s_curve)
    (latent_targets (mode_axial_compression 0.0) (mode_sagittal_shift 0.0) (mode_pitch_attitude 0.0)
                    (mode_arm_reach 0.0) (mode_arm_fold 0.0))
    (impedance (stiffness mode_arm_swing 1328000) (damping mode_arm_swing 2656)
               (stiffness mode_axial_compression 8300) (damping mode_axial_compression 1050)
               (stiffness mode_sagittal_shift 1584) (damping mode_sagittal_shift 375)
               (stiffness mode_pitch_attitude 1602) (damping mode_pitch_attitude 320.5))))

;; sat on the floor, the robot drags its butt forward on its hands: off its knees its
;; palms down beside its hips as columns (`postures.poses`) till each bears, its butt lowered on them
;; and its soles till the floor bears it, the robot's support's polygon held throughout - let go, it
;; threw itself back off its knees, its head down in 1.3 s; then a stroke - its elbows
;; straightened, its shoulders turned back as its butt slides - and its hands lifted forward
;; again. Caught and sat on the robot's tripod: its fists on the floor behind it, its arms straight (seated.braced at
;; the sit's pitch, -1.75); on bent elbows its hands came down under its shoulders and nothing held it as it leant
;; back. The robot's arms go back in the squat, before it tips: begun in the tip its fists met the floor 8 cm behind its
;; shoulders, which ran on past them, and it went over backward from 25 of 25 starts; 20 cm behind, it sits from 25 of 25
(defbehavior scoot_floor (extends stance_hold rest_spring)
  (phase kneel
    (duration 2500ms) (blend_duration 1200ms)
    (latent_targets (mode_axial_compression 3.2) (mode_pitch_attitude 0.20) (mode_arm_swing 0.0)
                    (mode_arm_reach -1.4))
    (impedance (stiffness mode_arm_swing 600) (damping mode_arm_swing 90)
               (stiffness mode_arm_reach 600) (damping mode_arm_reach 90)
               (stiffness mode_arm_fold 600) (damping mode_arm_fold 90)))
  (phase squat (use kneel)
    (duration 1500ms) (blend_duration 1500ms)
    (latent_targets (mode_axial_compression 5.0) (mode_pitch_attitude unsaid) (mode_arm_reach -2.9))
    (impedance (stiffness mode_pitch_attitude 0) (damping mode_pitch_attitude 0))
    (task_constraints (maintain_zmp (polygon support_polygon)) (contact_manifolds (plantar 1.0))))
  (phase tip (use squat)
    (duration 10ms) (blend_duration 800ms)
    (latent_targets (mode_axial_compression 5.0) (mode_pitch_attitude -0.3)
                    (mode_arm_reach -2.6) (mode_arm_fold 0.0))
    (impedance (stiffness mode_axial_compression 0) (damping mode_axial_compression 120)
               (stiffness mode_pitch_attitude 1458) (damping mode_pitch_attitude 292)
               (stiffness mode_sagittal_shift 0) (damping mode_sagittal_shift 0))
    (task_constraints (maintain_zmp (polygon 0))
                      (contact_manifolds (plantar 1.0) (ischial 0.01) (palmar 0.3))))
  (phase catch (use tip) (wait palmar)
    (duration 100ms) (blend_duration 300ms)
    (latent_targets (mode_axial_compression 5.0) (mode_pitch_attitude -0.25)
                    (mode_arm_reach -1.75) (mode_arm_fold 0.0))
    (impedance (stiffness mode_axial_compression 0) (damping mode_axial_compression 120)
               (stiffness mode_pitch_attitude 500) (damping mode_pitch_attitude 180)
               (stiffness mode_sagittal_shift 0) (damping mode_sagittal_shift 0))
    (task_constraints (maintain_zmp (polygon 0))
                      (contact_manifolds (plantar 0.1) (ischial 0.1) (palmar 0.8))))
  (phase sit (use catch) (wait contact)
    (duration 650ms) (blend_duration 300ms)
    (latent_targets (mode_axial_compression 5.0) (mode_pitch_attitude -0.25) (mode_sagittal_shift -1.5)
                    (mode_arm_reach -1.75) (mode_arm_fold 0.0))
    (impedance (stiffness mode_axial_compression 0) (damping mode_axial_compression 0)
               (stiffness mode_sagittal_shift 0) (damping mode_sagittal_shift 0))
    (task_constraints (maintain_zmp (polygon 0))
                      (contact_manifolds (plantar 0.0) (ischial 0.92) (palmar 0.08)))))


;; hop down: its drop's push lets its ZMP go and throws its centre of mass toward its toes (held, it was the hop's own
;; in place, braked at its take-off 1.4 V under its link's onset); it still lands on the seat, 5 cm on
(defbehavior hop_down_chair (extends hop stance_hold)
  (phase step_off)
  (phase drop
    (latent_targets (mode_sagittal_shift 1.0))
    (task_constraints (maintain_zmp (polygon 0))))
  (phase absorb)
  (phase recover (use soft_land)
    (duration 500ms) (blend_duration 350ms)
    (latent_targets (mode_axial_compression 0.0))))

;; two-footed jump up onto a chair
(defbehavior hop_up_chair (extends hop_down_chair two_footed)
  (phase crouch_load)
  (phase propulsion)
  (phase flight_tuck)
  (phase seat_land))

;; stairs ascent/descent: high clearance, deliberate cadence
(defbehavior stairs_walk
  (phase climb (use forward_gait)
    (duration 60s) (blend_duration 600ms)
    (latent_targets (mode_pitch_attitude 0.02))
    (impedance
      (stiffness mode_axial_compression 3200) (damping mode_axial_compression 650)
      (stiffness mode_foot_rock 2200))
    (cpg_config
      (frequency 0.86Hz)
      (amplitude mode_lateral_shift 0.28) (amplitude mode_sagittal_drive 0.48)
      (amplitude mode_limb_lift 1.0) (amplitude mode_foot_rock 0.45)
      (amplitude mode_pelvis_list 0.35) (amplitude mode_pelvis_turn 0.35)
      (amplitude mode_arm_swing 0.75))))

;; stairs descent: controlled step down, upright attitude, compliant landing
(derive stairs_down stairs_walk
  (phase descent
    (latent_targets (mode_axial_compression 0.05))
    (cpg_config
      (amplitude mode_sagittal_drive 0.24)
      (amplitude mode_foot_rock 0.40)
      (amplitude mode_arm_swing 0.70))))

;; walking on ice / low friction: narrow stance, minimal shear, flat feet
(defbehavior ice_walk
  (phase shuffle (use forward_gait)
    (duration 60s) (blend_duration 500ms)
    (impedance
      (stiffness mode_axial_compression 3200) (stiffness mode_lateral_shift 2800)
      (stiffness mode_foot_rock 3000) (damping mode_foot_rock 300))
    (cpg_config
      (frequency 1.15Hz)
      (amplitude mode_lateral_shift 0.18) (amplitude mode_sagittal_drive 0.20)
      (amplitude mode_limb_lift 0.60) (amplitude mode_foot_rock 0.0)
      (amplitude mode_pelvis_list 0.10) (amplitude mode_pelvis_turn 0.10)
      (amplitude mode_arm_swing 0.15))))

;; walking on an incline or slope: torso leaned into grade, compliant foot rock
(derive slope_walk stairs_walk
  (phase incline
    (latent_targets (mode_axial_compression 0.06) (mode_pitch_attitude 0.02))
    (cpg_config
      (frequency 0.90Hz)
      (amplitude mode_lateral_shift 0.30) (amplitude mode_sagittal_drive 0.55)
      (amplitude mode_limb_lift 1.0) (amplitude mode_foot_rock 0.58)
      (amplitude mode_arm_swing 0.80))))

;; active capture-point parry after an external shove
(defbehavior parry_shove (extends stance_hold)
  (phase catch
    (duration 900ms) (blend_duration 450ms)
    (latent_targets (mode_axial_compression 0.15) (mode_pitch_attitude 0.04) (mode_sagittal_shift 0.0))
    (impedance
      (stiffness mode_axial_compression 4500) (damping mode_axial_compression 900)
      (stiffness mode_lateral_shift 3500) (damping mode_lateral_shift 500)
      (stiffness mode_sagittal_shift 1500) (damping mode_sagittal_shift 400)))
  (phase restore
    (duration 1000ms) (blend_duration 500ms)
    (latent_targets (mode_axial_compression 0.0) (mode_pitch_attitude 0.0) (mode_sagittal_shift 0.0) (mode_lateral_shift 0.0))
    (impedance (stiffness mode_axial_compression 4000) (damping mode_axial_compression 700))))

;; controlled compliant fall: attempt parry first, then absorb into deep symmetric crouch
(defbehavior controlled_fall (extends stance_hold)
  (phase cushion
    (duration 900ms) (blend_duration 450ms)
    (latent_targets (mode_axial_compression 0.28) (mode_pitch_attitude 0.06) (mode_sagittal_shift 0.0) (mode_arm_swing 0.0))
    (impedance
      (stiffness mode_axial_compression 4500) (damping mode_axial_compression 1000)
      (stiffness mode_lateral_shift 3500) (damping mode_lateral_shift 550)
      (stiffness mode_sagittal_shift 1500) (damping mode_sagittal_shift 450)))
  (phase land (use cushion)
    (duration 60s) (blend_duration 600ms)
    (latent_targets (mode_axial_compression 0.35) (mode_pitch_attitude 0.04) (mode_lateral_shift 0.0))
    (impedance
      (damping mode_axial_compression 900) (damping mode_lateral_shift 450)
      (damping mode_sagittal_shift 400)
      (stiffness mode_pitch_attitude 1500) (damping mode_pitch_attitude 300))))
