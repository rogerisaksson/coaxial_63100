; The ornithopter's flights (`ornithopter.lisp` and its variants fly them): its streams, stunts and routine,
; its vehicle the text's that includes this one.

(stream_inject
  (sequence_id 401)
  (blend_duration 250ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch 0.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s)
    (mode_pitch_rate 0.0rad_s)
    (mode_roll_rate 0.0rad_s))
  (impedance
    (stiffness mode_collective_thrust 120.0)
    (damping mode_collective_thrust 25.0)
    (stiffness mode_attitude_pitch 265.0)
    (damping mode_attitude_pitch 22.0)
    (stiffness mode_attitude_roll 265.0)
    (damping mode_attitude_roll 22.0)
    (stiffness mode_yaw_rate 145.0)
    (damping mode_yaw_rate 16.0)
    (stiffness mode_pitch_rate 45.0)
    (damping mode_pitch_rate 8.0)
    (stiffness mode_roll_rate 45.0)
    (damping mode_roll_rate 8.0))
  (cpg_config
    (enable false))
  (task_constraints
    (maintain_altitude 1.5m)))

(stream_inject
  (sequence_id 402)
  (blend_duration 200ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch -24.0deg)
    (mode_attitude_roll 20.0deg)
    (mode_yaw_rate -1.5rad_s))
  (task_constraints
    (maintain_altitude 1.5m)))

(stream_inject
  (sequence_id 403)
  (blend_duration 120ms)
  (latent_targets
    (mode_collective_thrust INVERTED_THRUST)
    (mode_attitude_pitch 180.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 404)
  (blend_duration 80ms)
  (latent_targets
    (mode_collective_thrust 0.0)
    (mode_attitude_pitch 90.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (cpg_config
    (enable true)
    (frequency 1.35Hz)
    (amplitude mode_attitude_pitch 48.0deg)
    (amplitude mode_collective_thrust 24.0)
    (phase_offset mode_collective_thrust mode_attitude_pitch 90.0deg))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 405)
  (blend_duration 80ms)
  (latent_targets
    (mode_collective_thrust 0.0)
    (mode_yaw_rate 6.2831853rad_s)
    (mode_pitch_rate -6.2831853rad_s))
  (cpg_config
    (enable true)
    (frequency 1.0Hz)
    (amplitude mode_attitude_pitch 180.0deg)
    (amplitude mode_attitude_roll 180.0deg))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 406)
  (blend_duration 40ms)
  (latent_targets
    (mode_collective_thrust MAX_SYS_THRUST)
    (mode_attitude_pitch 0.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s)
    (mode_pitch_rate 0.0rad_s)
    (mode_roll_rate 0.0rad_s))
  (cpg_config
    (enable false))
  (task_constraints
    (limit_vertical_ascent 12.0m)))

; The ornithopter's own bases, a 3D machine's: room under the wings to lean whole on its orbits, the paces its pull's,
; its hover held on the arena's lean. Home is braked at the spiral's top and folded from there: dropped 1.5 m
; while braking, the dive's thrust tilted past level and whipped back at 1 357 deg/s.
; Every figure but that climb and the dive from its top is entered, flown and left on one deck: the floor's mark,
; 0.10 m, the most a figure's lowest point - a wing's tip at the bottom of its stroke, the frame turned - comes under
; its height, 0.59 m in the heavy frame's double flip, 0.02 m of deviation over 80 flights in every air
; (`tools/sim/decked.py`), and 0.06 m over.
(defstunt hover
  (base hover) (height 0.75m) (pace 12.0m_s))

(defstunt orbit
  (base hover) (height 0.75m) (lean 30.0m_s2) (slide ORBIT_SPEED) (turn FUNNEL_TURN_DEG_S) (home 0.0))

(defstunt high
  (base hover) (height 0.75m))

(defstunt catch
  (base high) (lean 8.0m_s2))

(defstunt catch_high
  (base catch) (height 1.75m))

(defstunt roll
  (base high) (roll 2.0))

(defstunt double_flip
  (base high) (flip -2.0))

(defstunt double_roll
  (base high) (roll 2.0))

(defstunt pirouette
  (base hover) (turn 360.0deg_s))

(defstunt ridge_soar
  (base orbit))

(defstunt thermal_spiral
  (base ridge_soar) (height 1.75m) (pace 4.0m_s))

(defstunt fold_entry
  (base catch_high) (flip -0.5) (nose -1.0))

; The routine's fold into the dive, snapped: half a turn in its half second.
(defstunt fold_snap
  (base fold_entry) (flip -1.0))

; The dive from the spiral's top, inverted, stopped 0.25 m up: its wings 0.27 m off the floor at the least.
(defstunt sandstorm_dive
  (base high) (nose -1.0) (height 0.25m))

(defstunt dive_piro
  (base high) (nose -1.0) (turn 360.0deg_s))

; Rocked to 80 degrees in rough air the ornithopter falls 0.6 m in half a second: at high's 0.75 m into the floor, three
; airs of three.
(defstunt wing_rock
  (base high) (height 1.3m) (nose -2.0))

(defstunt dune_slash
  (base high) (flip -1.0) (turn 360.0deg_s))

(defroutine ornithopter_dune
  (stage idle (stunt down) (duration 0.4s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 0.5s) (ramp 0.5s) (gate turning))
  (stage lift (stunt launch) (duration 1.0s) (ramp 1.0s))
  (stage hover (stunt hover) (duration 0.4s) (ramp 0.0s) (gate held))
  (stage pirouette (stunt pirouette) (duration 1.5s) (ramp 0.3s))
  (stage poise (stunt hover) (duration 0.3s) (ramp 0.3s))
  (stage ridge (stunt ridge_soar) (duration LAP_S) (ramp 1.0s))
  (stage spiral (stunt thermal_spiral) (duration LAP_S) (ramp 1.0s))
  (stage home (stunt home) (duration 0.6s) (ramp 0.5s) (gate held))
  (stage fold (stunt fold_snap) (duration 0.5s) (ramp 0.0s))
  (stage dive (stunt sandstorm_dive) (duration 1.2s) (ramp 0.0s))
  (stage piro-dive (stunt dive_piro) (duration 1.5s) (ramp 0.0s))
  (stage wing-rock (stunt wing_rock) (duration 2.0s) (ramp 0.0s))
  (stage slash (stunt dune_slash) (duration 1.0s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage roll (stunt roll) (duration 0.5s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage double-flip (stunt double_flip) (duration 1.0s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage double-roll (stunt double_roll) (duration 1.0s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage level (stunt hover) (duration 0.6s) (ramp 0.5s) (gate held))
  (stage full_tilt (stunt sky) (duration 0.55s) (ramp 0.1s))
  (stage burn (stunt stop) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage hold (stunt stop) (duration 0.3s) (ramp 0.0s))
  (stage descend (stunt over) (duration 1.5s) (ramp 1.5s) (gate held))
  (stage land (stunt pressed) (duration 1.5s) (ramp 1.5s)))
