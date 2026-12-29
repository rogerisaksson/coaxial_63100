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

; The quad's flight before the spectator: off its pad, a hop onto the runway before them and its figures from there; then
; back over the pad and down. The figures are one line from the runway to a stand over it, solved whole and
; kept (`tools/sim/quad_lines.py`, `aircraft/line_rows.py`) - a flip on the way out, a loop, a roll, a split-S, an orbit
; and its corkscrew, a cube, two loops, a flick rewound, the orbit the other way, a sprint, a double flip, full tilt
; and the fall burned to the stand -: nothing is waited for between two. Flown a figure at a time from a hover over its
; spot, each caught there and held, 17 s of its 67 went creeping home, and the burn's stop 5 to 8 s settling. Laid from
; the pad itself, 5 m aside, lines as short were flown worse: 2 to 4 flights of 60 past 1.3 m off them, this one's 1 of 120.
(defroutine quadcopter
  (stage idle (stunt down) (duration 3.2s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 0.60s) (ramp 0.60s) (gate turning))
  (stage hop (stunt stand) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage touch (stunt pressed) (duration 0.40s) (ramp 0.40s) (gate held))
  (line figures)
  (stage descend (stunt stand) (duration 0.0s) (ramp 0.0s) (gate held))
  (stage land (stunt pressed) (duration 2.6s) (ramp 2.6s)))
