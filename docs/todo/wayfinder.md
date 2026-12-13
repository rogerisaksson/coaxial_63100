# The robot's wayfinder

- **The robot's wayfinder, the rest of the text**
  (`smooth_interactive_wayfinder.lisp`, bridged by
  `agnostic_terrain_and_clutter_nav.lisp`; `machine.way.planner`): the
  robot's errand turns through the rounded corners' circles by pure
  pursuit, not by the text's clothoid (`integrate-se2-clothoid-streamline`,
  now the keys' twist alone, `governed.govern_twist`); the robot's stage is
  cleared from all five `dock.ARRIVALS`, not from the arrival the way
  takes; a thing the robot sees from one side has no frustum's shadow
  (`extract-agnostic-frustum-so3-clusters`). DOD: house.py's starts sat or
  lain as often as before the planner went apart
  ([errands](../findings/errands.md): the chair 34 of 39 offered, the bed
  20 of 25), nothing touched before the stunt, the robot's body within
  0.10 m of the thing after the turn; the errands' suites green.
