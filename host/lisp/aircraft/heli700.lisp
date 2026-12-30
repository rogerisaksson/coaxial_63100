; The 700 class 3D helicopter puzzled together from general Lisp blocks (`heli700.lisp`).

(include "aerodynamics.lisp")
(include "dynamics.lisp")
(include "kinematics.lisp")

(defvehicle heli700_3d
  (use standard_airframe)
  (use swashplate_700)
  (use antitorque_700)
  (use heli700_load)
  (use heli700_body)
  (use finned_aluminium_fan_sink)
  (use heli700_governor)
  (use heli700_impedance)
  (use eso_3d_observers)
  (use standard_arena_envelope)
  (use vertical_climb_brake)
  (use orbit_circle)
  (use heli700_oscillator)
  (use hold_tolerances)
  (use smack_orbit)
  (use flat_out_climb)
  (use flat_out_lean))

(include "flights/heli700.lisp")
