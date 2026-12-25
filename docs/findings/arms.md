# Findings: the arms carried as a person's

Measured on takes of a person's walk, jog and run beside the robot's own, in the
same words: the elbow's bend and the shoulder's angle off the trunk, deg.

| | Elbow, mean | swing | Shoulder, mean | swing |
|---|---|---|---|---|
| Person, walk | 27 | 18 | | 23 |
| Robot, walk before | 16 | 3 | | 32 |
| Robot, walk now | 22 | 17 | | 30 |
| Person, run | 105 | 13 | -19 | 35 |
| Robot, run before | 16 | 5 | 1 | 36 |
| Robot, run now | 95 | 22 | -18 | 35 |

## Why the elbows hung still

- An elbow asked 20 deg of swing did 5: the dry drag of its drive, 1.23 N m, is
  three times what swings the forearm.
- The drives' observer does not make up for it: it models the ask and its own
  estimate, but the feed takes the estimate off, so it settles at half of any
  push. The legs are tuned round that and are left alone.
- So the shoulders' and the elbows' dry drag is fed along the way their setpoint
  goes (`wbc_pass.c`, `machine.law.motion.FED`), the asked rate's and not the
  encoder's: no loop closes on it.
- Fed to every light joint - wrists, neck, the shoulders' rolls -, 5 of 80 spins
  fell and 12 drifted past 0.6 m at their stop; 2 and 3 with the shoulders and
  the elbows alone, 4 and 8 before.

## The carriage

- The gaits' texts fold the elbows 12 deg past the stand's in a walk and a turn
  ahead, and 84 in a run, its shoulders 18 deg back (`mode_arm_fold`,
  `mode_arm_reach`). The arms come up as the robot breaks into a run and go down
  as it brakes.
- A spin, a step back and one aside keep the stand's elbows: folded there too, 3
  of 6 spins lost their stop.
- The elbow swings 0.65 of the shoulder's way, 0.4 before.
- Of 96 plays of the keys, each of 16 begun at 6 moments, 7 fall, 11 before: 6
  of them shoved at 90 N.

## A run told to walk

The run's rows were kept till the robot had slowed to the walk's speed, and
nothing slowed it: told 1.17 m/s it ran on at 1.42 for good. The robot brakes
now as for a stop, and the walk is spliced into that brake once it is slow
enough, 0.4 s on.

Left: told so within the run's first 2.3 s, as its narrower foot has just
landed, the sway aside grows for 3 s and 2 of 120 changeovers fall; none of 105
later.
