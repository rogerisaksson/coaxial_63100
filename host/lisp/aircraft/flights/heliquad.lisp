; The heliquad's flights (`heliquad.lisp` and its variants fly them): its streams, stunts and routine,
; its vehicle the text's that includes this one.

(stream_inject
  (sequence_id 401)
  (blend_duration 250ms)
  (latent_targets
    (mode_collective_thrust HOVER_THRUST)
    (mode_attitude_pitch 0.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (task_constraints
    (maintain_altitude 1.5m)))

(stream_inject
  (sequence_id 402)
  (blend_duration 120ms)
  (latent_targets
    (mode_collective_thrust INVERTED_THRUST)
    (mode_attitude_pitch 180.0deg)
    (mode_attitude_roll 0.0deg)
    (mode_yaw_rate 0.0rad_s))
  (task_constraints
    (maintain_altitude 8.0m)))

; What the heliquad is held by where no line tells it: seven times its weight either way up, so a place left is come back to at five gravities.
(defstunt hover
  (base hover) (height 1.5m) (pace 14.0m_s) (lean 30.0m_s2))

; The heliquad's flight before the spectator: straight off its pad, and one line from there to a stand over it, its figures solved whole (`tools/sim/heliquad_figures.py`,
; `aircraft/heliquad/line.py`): nothing is waited for between two. The rotors, driven once they turn at their idle, are given their time to come to their one speed first:
; let go at a fifth of it the craft was a second behind its line from the pad on.
(defroutine heliquad_3d
  (stage idle (stunt down) (duration 2.0s) (ramp 0.0s) (gate fit))
  (stage spool (stunt pressed) (duration 3.0s) (ramp 3.0s) (gate turning))
  (stage wind_up (stunt pressed) (duration 1.4s) (ramp 0.0s) (gate turning))
  (line show)
  (stage descend (stunt over) (duration 0.5s) (ramp 0.5s) (gate held))
  (stage land (stunt pressed) (duration 1.5s) (ramp 1.5s)))
