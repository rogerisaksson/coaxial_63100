; The helicopter on a 2.5 kg frame (`crafts.toml`'s `heavy_kg`, compiled by `aircraft.compile`).

(include "aerodynamics.lisp")
(include "dynamics.lisp")
(include "kinematics.lisp")

(defvehicle helicopter_3d_heavy
  (use standard_airframe)
  (use swashplate_550_3d)
  (use tail_110_antitorque)
  (use swashplate_tail_load)
  (use heli_pod_boom_body_heavy)
  (use finned_aluminium_fan_sink)
  (use heli_3d_governor)
  (use heli_3d_impedance)
  (use eso_3d_observers)
  (use standard_arena_envelope)
  (use vertical_climb_brake)
  (use orbit_circle)
  (use heli_tictoc_oscillator)
  (use hold_tolerances)
  (use flat_out_orbit)
  (use flat_out_climb)
  (use flat_out_lean)
  (use heli_3d_tictoc))

(include "flights/helicopter.lisp")
