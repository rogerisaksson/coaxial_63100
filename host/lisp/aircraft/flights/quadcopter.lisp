; The quad's flights (`quadcopter.lisp` and its variants fly them): its streams, stunts and routine,
; its vehicle the text's that includes this one.

(stream_inject
  (sequence_id 101)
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
    (stiffness mode_attitude_pitch 300.0)
    (damping mode_attitude_pitch 17.0)
    (stiffness mode_attitude_roll 300.0)
    (damping mode_attitude_roll 17.0)
    (damping mode_yaw_rate 4.0)
    (damping mode_pitch_rate 17.0)
    (damping mode_roll_rate 17.0))
  (cpg_config
    (enable false))
  (task_constraints
    (maintain_altitude 1.5m)))

(stream_inject
  (sequence_id 102)
  (blend_duration 200ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch -15.0deg)
    (mode_attitude_roll 25.0deg)
    (mode_yaw_rate -1.5rad_s))
  (task_constraints
    (maintain_altitude 2.0m)))

(stream_inject
  (sequence_id 103)
  (blend_duration 20ms)
  (latent_targets
    (mode_collective_thrust MAX_SYS_THRUST)
    (mode_attitude_pitch 0.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (task_constraints
    (limit_vertical_ascent 8.0m)))

(stream_inject
  (sequence_id 104)
  (blend_duration 50ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch 0.0deg)
    (mode_attitude_roll ignore)
    (mode_roll_rate -7.8539816rad_s))
  (impedance
    (stiffness mode_roll_rate 201.0)
    (damping mode_roll_rate 17.0))
  (task_constraints
    (maintain_altitude 8.0m)))

; The quad's own deck, flat out, the paces the pull's: every figure is entered, flown and left on it. The deck's
; height is the floor's mark, 0.10 m, the most a figure's lowest point - a disc's rim, the frame turned - comes under its
; entry, and a margin: 0.39 m under in the split-S's catch, 0.30 rolled, 0.38 banked up the corkscrew, 0.02 m of
; deviation over 60 flights in every air on the instruments (`tools/sim/decked.py`), and 0.48 m under on the
; heavy frame, the most of the frames this text flies; 0.12 m over that.
(defstunt deck
  (base hover) (height 0.7m) (pace 12.0m_s) (lean 30.0m_s2))

; The quad's orbit at 10 m/s round 4.5 m, 2.3 g: a turn of 2.2 rad/s, inside what the discs' drag yaws the quad
; by (`solved`: the yaw loop's authority, 4.3 1/s, over the motion's share); round to the right, the height
; pole behind on the left 3 m off the circle; on the deck, its discs' rims 0.33 m under it.
(defstunt orbit
  (base deck) (pace 4.0m_s) (slide -10.0m_s) (turn 127.3deg_s) (home 0.0))

; A turn on the spot as fast as the discs' drag turns the quad: 140 deg/s, under the yaw loop's authority.
(defstunt pirouette
  (base hover) (turn 140.0deg_s))

; The orbit climbed to the top over a lap, 2.5 m of it, 2 m/s up: at the deck's pace the quad overshot the top 0.9 m.
(defstunt corkscrew
  (base orbit) (height 3.2m) (pace 2.0m_s))

; The way back round to the left on the deck, 5 m/s round 2.5 m, 45 degrees banked and leant no further than
; 51: a circle that side as wide as the orbit's clips the pole.
(defstunt unwind
  (base orbit) (pace 2.0m_s) (lean 12.0m_s2) (slide 5.0m_s) (turn -114.6deg_s))

; The quad's turns over begun from and caught on the deck, leant whole between them, a catch's corrections within
; 39 degrees.
(defstunt high
  (base deck))

(defstunt catch
  (base high) (lean 8.0m_s2))

; A figure's toss: up at 12 m/s^2 for the card's seconds, the speed that brings the figure back to the deck as its
; turns end. A half turn and its way back take 0.14 s of it and top 1.1 m over the deck; the cube's four take 0.34 s
; and top 2.95 m - tossed 0.26 s it came 1.27 m under its entry, 0.38 s it topped 3.2 m. A whole turn takes none:
; tossed, it ended still climbing 1.9 m/s and topped 1.8 m over its entry.
(defstunt toss
  (base sky) (pace 12.0m_s))

(defstunt flip
  (base high) (flip -2.5) (kept 0.0))

(defstunt deck_roll
  (base high) (roll 2.5) (kept 0.0))

; Half turns stopped dead (`aerobatics.fly` paces a turn's row), each axis held to the figure's reference, a third
; of a second each: a locked Rubik's cube - a half roll, a half flip, a half roll and a half flip - and a juicy
; flick rewound - the half flip turned back the way the quad came.
(defstunt half_roll
  (base high) (roll -1.5) (kept 0.0))

(defstunt half_flip
  (base high) (flip 1.5) (kept 0.0))

(defstunt rewind
  (base high) (flip -1.5) (kept 0.0))

(defstunt cube_roll
  (base high) (roll -1.5) (kept 0.35))

(defstunt cube_flip
  (base high) (flip 1.5) (kept 0.35))

; A split-S on no thrust: tossed, a half roll onto the quad's back, then half a loop down on the throttle cut
; (`kept` 0) turning away from the pole, caught upright on the deck it left.
(defstunt split_s
  (base deck) (flip 1.0) (kept 0.0))

(defstunt low_catch
  (base deck) (lean 8.0m_s2))

(defroutine quadcopter
  (stage idle (stunt down) (duration 3.2s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 0.60s) (ramp 0.60s))
  (stage lift (stunt launch) (duration 1.0s) (ramp 0.0s))
  (stage hover (stunt hover) (duration 0.4s) (ramp 0.0s) (gate held))
  (stage pirouette (stunt pirouette) (duration 2.56s) (ramp 0.3s))
  (stage poise (stunt hover) (duration 0.3s) (ramp 0.3s))
  (stage orbit (stunt orbit) (duration 2.827s) (ramp 0.5s))
  (stage corkscrew (stunt corkscrew) (duration 2.827s) (ramp 0.5s))
  (stage home (stunt catch) (duration 0.5s) (ramp 1.0s) (gate held))
  (stage eject (stunt toss) (duration 0.14s) (ramp 0.0s))
  (stage flick (stunt half_flip) (duration 0.3333s) (ramp 0.0s))
  (stage rewind (stunt rewind) (duration 0.3333s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage snap (stunt toss) (duration 0.34s) (ramp 0.0s))
  (stage cube-roll (stunt cube_roll) (duration 0.3333s) (ramp 0.0s))
  (stage cube-flip (stunt cube_flip) (duration 0.3333s) (ramp 0.0s))
  (stage cube-roll (stunt cube_roll) (duration 0.3333s) (ramp 0.0s))
  (stage cube-flip (stunt cube_flip) (duration 0.3333s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage roll (stunt deck_roll) (duration 0.4s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage flip (stunt flip) (duration 0.4s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage eject (stunt toss) (duration 0.14s) (ramp 0.0s))
  (stage split-roll (stunt half_roll) (duration 0.3333s) (ramp 0.0s))
  (stage split-s (stunt split_s) (duration 0.5s) (ramp 0.0s))
  (stage catch (stunt low_catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage unwind (stunt unwind) (duration 3.142s) (ramp 0.5s))
  (stage level (stunt hover) (duration 0.6s) (ramp 0.5s) (gate held))
  (stage full_tilt (stunt sky) (duration 0.45s) (ramp 0.0s))
  (stage burn (stunt stop) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage hold (stunt stop) (duration 1.5s) (ramp 0.0s))
  (stage descend (stunt over) (duration 1.5s) (ramp 1.5s) (gate held))
  (stage land (stunt pressed) (duration 3.0s) (ramp 3.0s)))
