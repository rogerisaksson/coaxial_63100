# Flight pages

- **The crafts' continuum** (aircraft.md, aerobat.md): the three crafts'
  fed-forward accelerations ramp at each axis's own actuator jerk
  (`so3_step.fed_np`, `solved.jerk`), the rotary course gate's own rate slews
  at `head_kp * head_rate_max` (`M_GRATE`) with a continuous governor yaw/load
  share (`poise`/`ridge`/`home` tail steps removed, pirouette peak held at
  74.8 and cut 84.7 -> 57.2 rad/s^2), and the aerobat keeps its wing share in
  `home` (groundspeed share, `dash -> home` elevator step 0.254 -> 0.093) with
  a continuous roll and roll-filter share (`rolling harrier` 0.658 -> 0.400,
  `inverted-harrier` 0.913 -> 0.400). Left, each measured ([aircraft](../findings/aircraft.md),
  [aerobat](../findings/aerobat.md)): the card's stunt rows enter with no ease
  (the helicopter's piro-flip cyclic 1.50, tic-toc 0.98, full tilt's collective
  0.68; the aerobat's waterfall elevator 1.00); the lift row's `stopped` switch
  (collective 1.0, the aerobat's throttle 0 -> 1); remaining data-threshold
  branches across the three laws. The noses at -1.5 and -0.5 are crossed by no
  row mid-ease. DOD: no branch on a threshold in the three laws; at each stage
  change the angular acceleration and the controls' step within the stage's
  own; the three flown whole on their instruments and in Dryden's scales.
