; The aerobat's flights (`aerobat.lisp` and its variants fly them): its streams, stunts and routine,
; its vehicle the text's that includes this one.

(stream_inject
  (sequence_id 501)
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
    (stiffness mode_attitude_pitch 270.0)
    (damping mode_attitude_pitch 22.0)
    (stiffness mode_attitude_roll 275.0)
    (damping mode_attitude_roll 22.0)
    (stiffness mode_yaw_rate 150.0)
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
  (sequence_id 502)
  (blend_duration 200ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch -24.0deg)
    (mode_attitude_roll 22.0deg)
    (mode_yaw_rate -1.5rad_s))
  (task_constraints
    (maintain_altitude 1.5m)))

(stream_inject
  (sequence_id 503)
  (blend_duration 120ms)
  (latent_targets
    (mode_collective_thrust INVERTED_THRUST)
    (mode_attitude_pitch 180.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 504)
  (blend_duration 80ms)
  (latent_targets
    (mode_collective_thrust 0.0)
    (mode_attitude_pitch 90.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (cpg_config
    (enable true)
    (frequency 1.25Hz)
    (amplitude mode_attitude_pitch 54.0deg)
    (amplitude mode_collective_thrust 24.0)
    (phase_offset mode_collective_thrust mode_attitude_pitch 90.0deg))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 505)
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
  (sequence_id 506)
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

(defstunt hover
  (base hover) (height 0.579m))

; The waterfall's and the snap roll's height: a waterfall comes 2.63 m under its entry on the heavy frame, 0.06 m of
; deviation over 160 flights in every air (`tools/sim/decked.py`), its catch 0.67 m off the floor at the least.
(defstunt high
  (base high) (height 3.6m))

(defstunt torque_roll
  (base hover) (turn 220.0deg_s))

(defstunt knife_circle
  (base orbit) (height 0.9m) (slide 2.0m_s) (turn FUNNEL_TURN_DEG_S))

(defstunt climbing_harrier
  (base knife_circle) (height 2.5m) (pace 2.0m_s))

(defstunt waterfall
  (base high) (nose -2.0))

(defstunt knife_pass
  (base hover) (height 0.46m) (pace 5.0m_s) (speed 20.0m_s)
  (knife -1.0) (lean 147.15m_s2) (home 0.0) (lined 0.0))

(defstunt rolling_harrier
  (base hover) (height 0.515m) (pace 5.0m_s) (speed 7.6m_s)
  (roll 0.72) (lean 147.15m_s2) (home 0.0) (lined 0.0))

(defstunt unwind
  (base unwind) (height 0.9m) (pace 2.5m_s) (slide -2.0m_s))

(defstunt takeoff
  (base hover) (height 1.0m) (pace 4.0m_s) (speed 12.0m_s) (home 0.0))

; The XA line's high-speed half: a dash down the runway at 18 m/s, a rifle roll - two turns in 1.3 s, 655 deg/s at
; the most, all the ailerons give at 20 m/s (asked three in a second, 1.8 turned and left the aerobat on its back) -
; and snapped to the wall: stopped dead, pitched 85 degrees up onto its prop in 9 m. The line's height is the wall's:
; pitched up, the tail comes 1.66 m under the wall's entry on the heavy frame, 0.05 m of deviation over 160 flights
; in every air, 0.42 m off the floor at the least.
(defstunt dash
  (base hover) (height 2.2m) (pace 5.0m_s) (speed 18.0m_s) (lean 147.15m_s2) (home 0.0) (lined 0.0))

(defstunt rifle_roll
  (base dash) (roll 1.5))

(defstunt wall
  (base dash) (speed 0.0m_s))

; The tumble line's half off the wall, on the aerobat's prop: a lomcevak - a flip, a roll and a turn at once -, a
; hang, a punch straight up and a pop over the top on the throttle cut (`kept` 0), caught and flown home.
(defstunt lomcevak
  (base wall) (height 4.2m) (flip -1.0) (roll 1.0) (turn 360.0deg_s))

(defstunt pop_up
  (base wall) (height 12.0m) (pace 12.0m_s))

(defstunt pop_top
  (base pop_up) (flip -1.0) (kept 0.0))

; The tumble line's end off the pop: dropped onto the prop at 2.5 m, a 3D box turn - half a round in half a second -,
; an inverted harrier back down the runway - 7.6 m/s, the prop 38 degrees up, off 10 m it ran 12 m/s; asked a
; metre it struck the floor in 4 flights of 80 in gusts, at 1.6 m in 1 of 160: a gust sinks it 1.6 m, at 2.2 m none -,
; a knife-edge locked, rolled level and snapped to the wall at home: each heading told (`face`, laid by `airframe` on
; the runway's way back, as the dash's on its way up). Snapped off the knife-edge, the wall turned 5 times a second.
(defstunt top
  (base wall) (height 2.5m))

(defstunt box_turn
  (base top) (turn 360.0deg_s))

(defstunt knife_back
  (base dash) (height 2.2m) (knife -1.0))

(defstunt inverted_harrier
  (base rolling_harrier) (height 2.2m) (roll 0.0) (knife -2.0))

(defstunt dash_back
  (base knife_back) (knife 0.0))

(defstunt wall_back
  (base dash_back) (speed 0.0m_s))

(defstunt parachute
  (base stop) (height 0.74m) (pace 4.0m_s))

(defroutine aerobat_3d
  (stage idle (stunt down) (duration 2.0s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 2.5s) (ramp 2.5s))
  (stage lift (stunt takeoff) (duration 3.6s) (ramp 1.0s))
  (stage prop-hang (stunt hover) (duration 3.0s) (ramp 0.8s) (gate held))
  (stage torque-roll (stunt torque_roll) (duration 2.0s) (ramp 1.0s))
  (stage poise (stunt hover) (duration 1.8s) (ramp 1.5s))
  (stage dash (stunt dash) (duration 2.0s) (ramp 0.45s))
  (stage rifle-roll (stunt rifle_roll) (duration 1.333s) (ramp 0.0s))
  (stage wall (stunt wall) (duration 1.5s) (ramp 0.3s))
  (stage lomcevak (stunt lomcevak) (duration 1.0s) (ramp 0.0s))
  (stage hang (stunt wall) (duration 0.5s) (ramp 0.0s))
  (stage pop-up (stunt pop_up) (duration 1.0s) (ramp 0.0s))
  (stage pop-top (stunt pop_top) (duration 0.5s) (ramp 0.0s))
  (stage top (stunt top) (duration 1.5s) (ramp 0.0s))
  (stage box-turn (stunt box_turn) (duration 0.5s) (ramp 0.0s))
  (stage inverted-harrier (stunt inverted_harrier) (duration 3.5s) (ramp 0.0s))
  (stage knife-back (stunt knife_back) (duration 1.5s) (ramp 0.3s))
  (stage dash-back (stunt dash_back) (duration 0.4s) (ramp 0.3s))
  (stage wall-back (stunt wall_back) (duration 1.0s) (ramp 0.3s))
  (stage catch (stunt high) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage harrier (stunt climbing_harrier) (duration LAP_S) (ramp 1.5s))
  (stage home (stunt high) (duration 1.8s) (ramp 1.2s) (gate held))
  (stage waterfall (stunt waterfall) (duration 0.8s) (ramp 0.0s))
  (stage catch (stunt high) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage snap-roll (stunt roll) (duration 0.8s) (ramp 0.0s))
  (stage catch (stunt high) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage unwind (stunt unwind) (duration LAP_S) (ramp 1.5s))
  (stage level (stunt hover) (duration 2.0s) (ramp 1.5s) (gate held))
  (stage full_tilt (stunt sky) (duration 1.2s) (ramp 0.15s))
  (stage burn (stunt parachute) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage hold (stunt parachute) (duration 1.5s) (ramp 0.0s))
  (stage land (stunt pressed) (duration 8.0s) (ramp 0.0s)))
