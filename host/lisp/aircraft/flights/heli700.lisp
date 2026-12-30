; The 700 class helicopter's flights (`heli700.lisp` flies them): its streams, stunts and routine,
; its vehicle the text's that includes this one.

(stream_inject
  (sequence_id 301)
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
    (stiffness mode_attitude_pitch 260.0)
    (damping mode_attitude_pitch 22.0)
    (stiffness mode_attitude_roll 260.0)
    (damping mode_attitude_roll 22.0)
    (stiffness mode_yaw_rate 140.0)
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
  (sequence_id 302)
  (blend_duration 200ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch -22.0deg)
    (mode_attitude_roll 18.0deg)
    (mode_yaw_rate -1.5rad_s))
  (task_constraints
    (maintain_altitude 1.5m)))

(stream_inject
  (sequence_id 303)
  (blend_duration 120ms)
  (latent_targets
    (mode_collective_thrust INVERTED_THRUST)
    (mode_attitude_pitch 180.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 304)
  (blend_duration 80ms)
  (latent_targets
    (mode_collective_thrust 0.0)
    (mode_attitude_pitch 90.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (cpg_config
    (enable true)
    (frequency 1.25Hz)
    (amplitude mode_attitude_pitch 52.0deg)
    (amplitude mode_collective_thrust 24.0)
    (phase_offset mode_collective_thrust mode_attitude_pitch 90.0deg))
  (task_constraints
    (maintain_altitude 8.0m)))

(stream_inject
  (sequence_id 305)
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
  (sequence_id 306)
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

; The helicopter's own bases, a 3D machine's: room under the disc to lean whole on its orbits, the paces its pull's;
; its hover held on the arena's lean - leant 3 g, the hover after the sweep whipped the head round at 1 555 deg/s.
; Every figure is entered, flown and left on one deck, a metre up: the floor's mark, 0.10 m, the most a figure's
; lowest point - the disc's tip or the tail, the frame turned - comes under its height, 0.75 m in the double flip
; and 0.72 m smacked, 0.02 m of deviation over 80 flights in every air (`tools/sim/decked.py`), and 0.15 m over.
(defstunt hover
  (base hover) (height 1.6R) (pace 12.0m_s))

(defstunt orbit
  (base hover) (height 1.6R) (lean 45.0m_s2) (slide ORBIT_SPEED) (turn FUNNEL_TURN_DEG_S) (home 0.0))

(defstunt high
  (base hover) (height 1.7R))

(defstunt catch
  (base high) (lean 8.0m_s2))

(defstunt catch_high
  (base catch))

(defstunt pirouette
  (base hover) (turn PIRO_TURN_DEG_S))

(defstunt funnel
  (base orbit) (height 1.6R) (slide ORBIT_SPEED) (turn FUNNEL_TURN_DEG_S))

(defstunt spiral
  (base funnel) (height 2.0m))

(defstunt flip_in
  (base high) (flip -0.5) (nose -1.0))

; The routine's half flip into inverted, snapped: as fast as its cyclic turns it over.
(defstunt snap_in
  (base flip_in) (flip SNAP_BACK))

; Inverted over the floor: asked 0.4 of its radius, its disc came to 0.04 m of it in the flip, over nine flights.
(defstunt inverted
  (base high) (nose -1.0) (height 0.47R))

(defstunt inv_piro
  (base inverted) (turn PIRO_TURN_DEG_S) (height 1.6R) (pace 4.0m_s))

; The deck-line: flipped inverted high, an inverted hurricane round the funnel's circle a metre up, smacked to a stand
; inverted - a free stop, braked at 4.5 g, the frame stood up into it -, side-on tic-tocs, a half piro-flip scooped
; upright and a piro tic-toc low (chaos). The disc's room caps the tilt lower: at 0.5 m a smack took 2.5 s.
(defstunt hurricane
  (base inverted) (height 1.85R) (lean 45.0m_s2) (slide ORBIT_SPEED) (turn FUNNEL_TURN_DEG_S) (home 0.0))

(defstunt smack
  (base hurricane) (slide 0.0m_s) (turn 0.0deg_s) (speed 0.0m_s) (lined 0.0) (lean 45.0m_s2))

(defstunt side_toc
  (base high) (nose -3.0) (lean 4.0m_s2))

; Along the runway, the blades' tips on it (`skim`; `heli700.scraped`): that tic-toc walked down it - its tips 2 to 22 mm in
; it at each swing, in every air -, and a weave back up it, leant as far as its low tip lets it: 4 to 27 mm.
(defstunt runway_toc
  (base side_toc) (height 0.862R) (speed 4.5m_s) (lean 10.0m_s2) (lined 0.0) (skim 1.0))

(defstunt weave
  (base hover) (height 0.57R) (lean 45.0m_s2) (lined 0.0) (skim 1.0))

; Over the pad before its last climb (`heli700.scraped.on_pad`): on its back, round the pad's middle with its tips on the pad all the way, its
; nose to that and its tail high; then straight up on its back on all its pitch, and over onto its feet as it goes.
(defstunt pad_scrape
  (base inverted) (height 0.50R) (lean 45.0m_s2) (lined 0.0) (skim 1.0))

(defstunt rocket
  (base inverted) (height 1000.0m) (pace 100.0m_s))

(defstunt snap_up
  (base sky) (flip SNAP_BACK))

(defstunt scoop
  (base high) (flip TUMBLE_BACK) (turn PIRO_TURN_DEG_S))

(defstunt chaos
  (base high) (height 2.0R) (nose -2.0) (lean 4.0m_s2) (turn PIRO_TURN_DEG_S))

; The flow line: a backwards inverted hurricane, morphed through 90 degrees into the inverted funnel, a half piro-flip
; smacked to a stand, scooped upright, constant-rate piro-flips on the spot, a vertical punch into a pirouetting stall turn.
(defstunt back_hurricane
  (base hurricane) (slide 0.0m_s) (speed -12.0m_s) (turn 196.4deg_s))

(defstunt piro_flips
  (base high) (flip TUMBLE_BACK) (turn PIRO_TURN_DEG_S))

(defstunt punch
  (base high) (height 18.0m) (pace 25.0m_s))

(defstunt stall_turn
  (base punch) (turn PIRO_TURN_DEG_S))

(defstunt tictoc
  (base high) (nose -2.0) (lean 4.0m_s2))

(defstunt piro_flip
  (base high) (flip TUMBLE_BACK) (turn PIRO_TURN_DEG_S))

; The figures at the pace its head lets the frame turn over (`solver.tumbles`): its blades go their own way, as a gyroscope does.
(defstunt snap_roll
  (base high) (roll SNAP_OVER))

(defstunt snap_double_flip
  (base high) (flip SNAP_BACK))

(defstunt snap_double_roll
  (base high) (roll SNAP_OVER))

(defroutine heli700_3d
  (stage idle (stunt down) (duration 2.0s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 5.0s) (ramp 2.5s) (gate turning))
  (stage lift (stunt launch) (duration 1.0s) (ramp 1.0s))
  (stage hover (stunt hover) (duration 0.5s) (ramp 0.5s) (gate held))
  (stage pirouette (stunt pirouette) (duration 1.5s) (ramp 0.5s))
  (stage poise (stunt hover) (duration 0.3s) (ramp 0.3s))
  (stage flip-in (stunt snap_in) (duration SNAP_S) (ramp 0.0s))
  (stage hurricane (stunt hurricane) (duration LAP_S) (ramp 0.3s))
  (stage smack (stunt smack) (duration 0.9s) (ramp 0.35s))
  (stage side-toc (stunt side_toc) (duration TOCS_S) (ramp 0.2s))
  (stage scoop (stunt scoop) (duration TUMBLE_S) (ramp 0.0s))
  (stage chaos (stunt chaos) (duration TOCS_S) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage flip-in (stunt snap_in) (duration SNAP_S) (ramp 0.0s))
  (stage back-hurricane (stunt back_hurricane) (duration LAP_S) (ramp 0.3s))
  (stage morph (stunt hurricane) (duration LAP_S) (ramp 0.5s))
  (stage smack (stunt smack) (duration 0.9s) (ramp 0.35s))
  (stage scoop (stunt scoop) (duration TUMBLE_S) (ramp 0.0s))
  (stage piro-flips (stunt piro_flips) (duration TUMBLE_TWICE_S) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage punch (stunt punch) (duration 1.1s) (ramp 0.0s))
  (stage stall-turn (stunt stall_turn) (duration 1.2s) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage funnel (stunt funnel) (duration LAP_S) (ramp 1.0s))
  (stage spiral (stunt spiral) (duration LAP_S) (ramp 1.0s))
  (stage home (stunt home) (duration 0.8s) (ramp 0.8s) (gate held))
  (stage flip (stunt snap_in) (duration SNAP_S) (ramp 0.0s))
  (stage inverted (stunt inverted) (duration 0.5s) (ramp 0.15s) (gate held))
  (stage piro-inv (stunt inv_piro) (duration 1.5s) (ramp 0.0s))
  (stage tic-toc (stunt tictoc) (duration TOCS_S) (ramp 0.2s))
  (stage piro-flip (stunt piro_flip) (duration TUMBLE_ONCE_S) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage roll (stunt snap_roll) (duration SNAP_ONCE_S) (ramp 0.0s))
  (stage catch (stunt catch_high) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage double-flip (stunt snap_double_flip) (duration SNAP_TWICE_S) (ramp 0.0s))
  (stage catch (stunt catch_high) (duration 0.5s) (ramp 0.0s) (gate held))
  (stage double-roll (stunt snap_double_roll) (duration SNAP_TWICE_S) (ramp 0.0s))
  (stage catch (stunt catch) (duration 0.3s) (ramp 0.0s) (gate held))
  (stage level (stunt hover) (duration 0.6s) (ramp 0.5s) (gate held))
  (stage full_tilt (stunt sky) (duration 0.9s) (ramp 0.1s))
  (stage burn (stunt stop) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage hold (stunt stop) (duration 0.3s) (ramp 0.0s))
  (stage descend (stunt over) (duration 1.5s) (ramp 1.5s) (gate held))
  (stage land (stunt pressed) (duration 1.5s) (ramp 1.5s)))
