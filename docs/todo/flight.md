# Flight pages

- **The crafts' continuum** (aircraft.md, aerobat.md): the three crafts'
  fed-forward accelerations ramp at each axis's own actuator jerk
  (`so3_step.fed_np`, `solved.jerk`), the rotary course gate's own rate slews
  at `head_kp * head_rate_max` (`M_GRATE`) with a continuous governor yaw/load
  share (`poise`/`ridge`/`home` tail steps removed, pirouette peak held at
  74.8 and cut 84.7 -> 57.2 rad/s^2), and the aerobat keeps its wing share in
  `home` (groundspeed share, `dash -> home` elevator step 0.254 -> 0.093) with
  a continuous roll and roll-filter share (`rolling harrier` 0.658 -> 0.400,
  `inverted-harrier` 0.913 -> 0.400); oscillator stunt entries ease over the
  first quarter-cycle (`_osc_ang_np`: `wing-rock` 1.000 -> 0.264, `waterfall`
  0.999 removed), `jerked` ramps from zero after a stunt (`fold -> dive`
  1.075 -> 0.628, `double-flip -> catch` 1.015 -> 0.542, `slash -> catch`
  0.852 -> 0.262), and stunt-exit reference flips are skipped (`M_RWAS_STUNT`,
  `M_AWAS_STUNT`: `pop-top -> top` 1.630 -> 0.985). Inverted roll-axis
  oscillators align yaw (`rot_y(yaw + pi) * rot_z`) and `piro` paces with
  `paced(through)` (removing `smack -> side-toc` 0.973, `piro-flip -> catch`
  1.032, `tic-toc -> piro-flip` 0.774, `wall -> lomcevak` 0.585; `scoop ->
  chaos` 1.392 -> 0.516). Left, each measured
  ([aircraft](../findings/aircraft.md), [aerobat](../findings/aerobat.md)):
  `side-toc -> scoop` (0.995), `wing-rock -> slash` (1.187), `pop-top -> top`
  (0.985) and `level -> full tilt` (0.904/0.880); the lift row's `stopped`
  switch and touchdown brake throttle (`land` 2.0); remaining data-threshold
  branches across the three laws. The noses at -1.5 and -0.5 are crossed by no
  row mid-ease. DOD: no branch on a threshold in the three laws; at each stage
  change the angular acceleration and the controls' step within the stage's
  own; the three flown whole on their instruments and in Dryden's scales.
