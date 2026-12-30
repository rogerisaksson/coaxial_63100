; A quad of variable pitch, four rotors on belts from one hull, puzzled together from general Lisp blocks (`heliquad.lisp`).

(include "aerodynamics.lisp")
(include "dynamics.lisp")
(include "kinematics.lisp")

(defvehicle heliquad_3d
  (use heliquad_airframe)
  (use heliquad_rotors)
  (use heliquad_body)
  (use finned_aluminium_fan_sink)
  (use heliquad_governor)
  (use heliquad_impedance)
  (use eso_3d_observers)
  (use standard_arena_envelope)
  (use vertical_climb_brake)
  (use orbit_circle)
  (use heliquad_tictoc_oscillator)
  (use hold_tolerances)
  (use flat_out_orbit)
  (use flat_out_climb)
  (use flat_out_lean))

(include "flights/heliquad.lisp")
