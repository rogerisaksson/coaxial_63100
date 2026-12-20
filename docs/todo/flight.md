# Flight pages

- **The crafts' continuum** (aircraft.md, aerobat.md): the helicopter's and the
  ornithopter's fed-forward acceleration ramps at each axis's own actuator jerk
  (`so3_step.fed_np`, `solved.jerk`): a stage's change steps the tail 0.22-0.25,
  not 0.28-0.39, a stage's own 0.05. Left, each measured
  ([aircraft](../findings/aircraft.md)): the card's stunt rows enter with no
  ease (the helicopter's piro-flip cyclic 1.50, tic-toc 0.98, full tilt's
  collective 0.68; the aerobat's waterfall elevator 1.00); the course gate and
  the governor's yaw switch, a share of each trading a tail step for a peak
  angular acceleration until the heading's own acceleration is continuous; the
  lift row's `stopped` switch (collective 1.0, the aerobat's throttle 0 -> 1);
  the aerobat's wing share collapsing in home (elevator 0.64 -> -1.00); its
  feed-forward through `wing_blend`, not yet ramped. The noses at -1.5 and -0.5
  are crossed by no row mid-ease. DOD: no branch on a threshold in the three
  laws; at each stage change the angular acceleration and the controls' step
  within the stage's own; the three flown whole on their instruments and in
  Dryden's scales.
