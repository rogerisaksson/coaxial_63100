; Shared kinematic envelope, trajectory, oscillator and stunt primitives (`kinematics.lisp`);
; kinematic blocks come from `aircraft/crafts.toml` via `machine.aircraft.compile`.

(defkinematics shared
  (use standard_arena_envelope)
  (use vertical_climb_brake)
  (use orbit_circle)
  (use base_tictoc_oscillator)
  (use hold_tolerances))

; A 3D machine's kinematics over the shared arena's, the helicopter's and the ornithopter's: each block states
; what the craft's pull leaves it and keeps the rest of the block it is used over.

; A funnel of 2.8 g: 9 m/s round 3 m, a lap in 2.1 s.
(defblock horizontal flat_out_orbit
  (orbit_radius 3.0m) (orbit_speed 9.0m_s) (lap_duration 2.0944s))

; Heights taken at 12 m/s up, 8 m/s down: a figure's height is reached within its catch.
(defblock vertical flat_out_climb
  (climb_speed 12.0m_s) (descent_speed 8.0m_s))

; Leant to 3 g along the floor: 72 degrees, room for it under the disc at its figures' heights.
(defblock envelope flat_out_lean
  (hover_lean 30.0m_s2) (sky_lean 30.0m_s2))

; The 700 class helicopter's: 12 m/s round 3.5 m, 4.2 g across and a lap in 1.8 s. On its way its disc draws less torque for a pull than
; standing: what holds 3.9 g there holds 5.2 here.
(defblock horizontal smack_orbit
  (orbit_radius 3.5m) (orbit_speed 12.0m_s) (lap_duration 1.8326s))

; The tic-toc at 2.5 Hz: 1200 deg/s through its middle, its height held within 0.05 m; 3 Hz took 51 A.
(defblock oscillator heli_3d_tictoc
  (tictoc_frequency 2.5Hz))

; The quad's figures climb to 3.2 m: its corkscrew's top, a lap's climb over the deck its flips are caught on.
(defblock envelope quad_flat_top
  (top_height 3.2m))

; A figure's thrust a share of what keeps its height through its turns (`kept`): 0 flies it on no thrust.
; A row comes round to the world's heading `face` by its share `facing` (1: whatever turned it before).
; A quad's figure turns about its way (`way` 1: a flip across it, a roll along it), else about the frame's own.
(defstunt hover
  (height 0.3m) (pace 1.5m_s) (climb 0.0m_s) (push 0.0m_s2)
  (speed 0.0m_s) (slide 0.0m_s) (surge 0.0m_s2) (sway 0.0m_s2)
  (turn 0.0deg_s) (nose 1.0) (x 0.0m) (z 0.0m) (home 1.0) (rail 0.0)
  (lean 8.0m_s2) (roll 0.0) (flip 0.0) (light 0.5) (wing 1.0)
  (plan 0.0) (skim 0.0) (knife 0.0) (lined 1.0) (kept 1.0)
  (face 0.0deg) (facing 0.0) (way 0.0))

(defstunt sky
  (base hover) (height 1000.0m) (pace 100.0m_s))

(defstunt stop
  (base hover) (height 0.1m) (pace 100.0m_s))

(defstunt launch
  (base hover) (pace 100.0m_s))

(defstunt down
  (base stop) (height -0.5m))

(defstunt pressed
  (base hover) (height -0.02m))

(defstunt over
  (base hover) (height 0.1m) (pace 2.0m_s))

; Over its pad where a line ends, and the way home from off one it is too weak for: flown at over's height, leant 33
; degrees at 9 m/s, a disc's rim was put in the floor; leant no more than a hover's 8 m/s^2, 23 m/s ran 33 m on.
(defstunt stand
  (base over) (height 0.5m) (lean 20.0m_s2))

(defstunt orbit
  (base hover) (height 0.45m) (slide 3.0m_s) (turn FUNNEL_TURN_DEG_S) (home 0.0))

(defstunt high
  (base hover) (height 0.75m) (pace 4.0m_s))

; The catch after a figure: high's hold, its corrections leant no more than 20 degrees (g tan 20 deg) - at
; 8 m/s^2 a 3D helicopter swung 55 degrees back to its spot after its piro-flip.
(defstunt catch
  (base high) (lean 3.57m_s2))

; The way home out of a circle at 9 m/s, 5 m of it left: 9 m/s^2 to stop in it. Leant 8 at the most and a catch's 3.6 once
; the row was all in, a helicopter ran 0.96 m past its place and an ornithopter 0.90; at a catch's 0.75 m its disc's rim
; let the helicopter lean no 30 degrees.
(defstunt home
  (base high) (height 1.5m) (lean 14.0m_s2))

(defstunt roll
  (base high) (roll 1.25))

; Two turns, flown from a settled catch at the spiral's height: a figure's height is open over its turns,
; and gusts took 0.45 m off a double flip from high's 0.75 m.
(defstunt catch_high
  (base catch) (height 1.5m))

(defstunt double_flip
  (base high) (height 1.5m) (flip -1.25))

(defstunt double_roll
  (base high) (height 1.5m) (roll 1.25))

(defstunt unwind
  (base orbit) (height 0.45m) (pace 1.5m_s) (slide -3.0m_s) (turn UNWIND_TURN_DEG_S))
