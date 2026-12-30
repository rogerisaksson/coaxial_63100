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

; Hung on its propeller, its tail's fin brushing the runway in every air (`skim`): lifted for gusts it was 0.5 m over it.
; Asked lower it leant on the fin and rocked: 2.4 degrees for 1.3 in still air.
(defstunt torque_roll
  (base hover) (turn 220.0deg_s) (skim 1.0))

(defstunt knife_circle
  (base orbit) (height 0.9m) (slide 3.0m_s) (turn FUNNEL_TURN_DEG_S))

(defstunt climbing_harrier
  (base knife_circle) (height 2.5m) (pace 2.0m_s))

(defstunt waterfall
  (base high) (nose -2.0))

(defstunt knife_pass
  (base hover) (height 0.46m) (pace 5.0m_s) (speed 20.0m_s)
  (knife -1.0) (lean 147.15m_s2) (home 0.0) (lined 0.0))

; Slow enough to stand on its tail, 53 degrees nose up, and so low that what of the tail hangs lowest as the aerobat rolls
; strikes the runway: the fin on its back, a stabiliser's tip on either side. At 7.6 m/s and 0.515 m it touched 0.3 % of the
; pass, and never in a gust. Lower its nose rocks more than 6 degrees: 6.3 at 0.42 m, 8.3 at 5.8 m/s there.
(defstunt rolling_harrier
  (base hover) (height 0.44m) (pace 5.0m_s) (speed 6.3m_s)
  (roll 0.72) (lean 147.15m_s2) (home 0.0) (lined 0.0) (skim 1.0))

(defstunt unwind
  (base unwind) (height 0.9m) (pace 2.5m_s) (slide -3.0m_s))

(defstunt takeoff
  (base hover) (height 1.0m) (pace 4.0m_s) (speed 12.0m_s) (home 0.0))

; The XA line's high-speed half: a dash back down the runway at 18 m/s, a rifle roll before the spectator - two turns in
; 1.3 s, 655 deg/s at the most, all the ailerons give at 20 m/s (asked three in a second, 1.8 turned and left the
; aerobat on its back) - and snapped to the wall: stopped dead, pitched 85 degrees up onto its prop in 9 m. The line's
; height is the wall's: pitched up, the tail comes 1.66 m under the wall's entry on the heavy frame, 0.05 m of
; deviation over 160 flights in every air, 0.42 m off the floor at the least.
(defstunt dash
  (base hover) (height 2.2m) (pace 5.0m_s) (speed 18.0m_s) (lean 147.15m_s2) (home 0.0) (lined 0.0))

(defstunt rifle_roll
  (base dash) (roll 1.5))

(defstunt wall
  (base dash) (speed 0.0m_s))

; Half a round in half a second on its prop, a 3D box turn: the aerobat comes off the wall the other way.
(defstunt box_turn
  (base wall) (height 2.5m) (turn 360.0deg_s))

; An inverted harrier up the runway - 7.6 m/s, the prop 38 degrees up, off 10 m it ran 12 m/s; asked a metre it struck
; the floor in 4 flights of 80 in gusts, at 1.6 m in 1 of 160: a gust sinks it 1.6 m, at 2.2 m none -, rolled upright and
; snapped to the wall abreast of the spectator. Snapped off its side, the wall turned 5 times a second.
(defstunt inverted_harrier
  (base rolling_harrier) (height 2.2m) (speed 7.6m_s) (roll 0.0) (knife -2.0) (skim 0.0))

(defstunt roll_out
  (base inverted_harrier) (knife 0.0))

; The tumble line off that wall, on the aerobat's prop: a lomcevak - a flip, a roll and a turn at once -, a hang, a punch
; straight up and a pop over the top on the throttle cut (`kept` 0), dropped onto the prop at 2.5 m and turned.
(defstunt lomcevak
  (base wall) (height 4.2m) (flip -1.0) (roll 1.0) (turn 360.0deg_s))

(defstunt pop_up
  (base wall) (height 12.0m) (pace 12.0m_s))

(defstunt pop_top
  (base pop_up) (flip -1.0) (kept 0.0))

(defstunt top
  (base wall) (height 2.5m))

(defstunt parachute
  (base stop) (height 0.74m) (pace 4.0m_s))

; The routine on its runway, the spectator beside its middle: what flies flies the length of it - the knife pass, the
; rolling harrier back, the torque-roll, the dash and its rifle roll -, what stands stands abreast of them.
(defroutine aerobat_3d
  (stage idle (stunt down) (duration 2.0s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 2.5s) (ramp 2.5s) (gate turning))
  (stage lift (stunt takeoff) (duration 4.8s) (ramp 1.0s))
  (line knife_pass)
  (stage wall (stunt wall) (duration 1.2s) (ramp 0.3s))
  (stage box-turn (stunt box_turn) (duration 0.5s) (ramp 0.0s))
  (line rolling_harrier)
  (stage prop-hang (stunt hover) (duration 3.0s) (ramp 0.8s) (gate held))
  (line torque-roll)
  (stage poise (stunt takeoff) (duration 0.9s) (ramp 0.8s))
  (stage box-turn (stunt box_turn) (duration 0.5s) (ramp 0.0s))
  (line dash)
  (stage rifle-roll (stunt rifle_roll) (duration 1.333s) (ramp 0.0s))
  (stage wall-back (stunt wall) (duration 1.2s) (ramp 0.3s))
  (stage box-turn (stunt box_turn) (duration 0.5s) (ramp 0.0s))
  (line inverted-harrier)
  (stage roll-out (stunt roll_out) (duration 0.5s) (ramp 0.3s))
  (stage wall (stunt wall) (duration 1.0s) (ramp 0.3s))
  (stage lomcevak (stunt lomcevak) (duration 1.0s) (ramp 0.0s))
  (stage hang (stunt wall) (duration 0.5s) (ramp 0.0s))
  (stage pop-up (stunt pop_up) (duration 1.0s) (ramp 0.0s))
  (stage pop-top (stunt pop_top) (duration 0.5s) (ramp 0.0s))
  (stage top (stunt top) (duration 1.2s) (ramp 0.0s))
  (stage box-turn (stunt box_turn) (duration 0.5s) (ramp 0.0s))
  (stage catch (stunt high) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage harrier (stunt climbing_harrier) (duration LAP_S) (ramp 1.0s))
  (stage home (stunt high) (duration 1.0s) (ramp 0.8s) (gate held))
  (stage waterfall (stunt waterfall) (duration 0.8s) (ramp 0.0s))
  (stage catch (stunt high) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage snap-roll (stunt roll) (duration 0.8s) (ramp 0.0s))
  (stage catch (stunt high) (duration 0.6s) (ramp 0.0s) (gate held))
  (stage unwind (stunt unwind) (duration LAP_S) (ramp 1.0s))
  (stage level (stunt hover) (duration 1.0s) (ramp 0.8s) (gate held))
  (stage full_tilt (stunt sky) (duration 1.2s) (ramp 0.15s))
  (stage burn (stunt parachute) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage hold (stunt parachute) (duration 0.6s) (ramp 0.0s))
  (line circuit)
  (line final)
  (stage land (stunt pressed) (duration 8.0s) (ramp 0.0s)))
