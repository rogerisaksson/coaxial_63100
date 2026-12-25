# Findings: the arms carried as a person's

Measured on takes of a person's walk, jog and run beside the robot's own, in the
same words: the elbow's bend and the shoulder's angle off the trunk, deg.

| | Elbow, mean | swing | Shoulder, mean | swing |
|---|---|---|---|---|
| Person, walk | 27 | 18 | | 23 |
| Robot, walk before | 16 | 3 | | 32 |
| Robot, walk now | 25 | 15 | | 24 |
| Person, run | 105 | 13 | -19 | 35 |
| Robot, run before | 16 | 5 | 1 | 36 |
| Robot, run now | 95 | 22 | -18 | 31 |

## Why the elbows hung still

- An elbow asked 20 deg of swing did 5: the dry drag of its drive, 1.23 N m, is
  three times what swings the forearm.
- The drives' observer does not make up for it: it models the ask and its own
  estimate, but the feed takes the estimate off, so it settles at half of any
  push. The legs are tuned round that and are left alone.
- So the elbows' dry drag is fed along the way their setpoint goes
  (`wbc_pass.c`, `machine.law.motion.FED`), the asked rate's and not the
  encoder's: no loop closes on it.
- Fed to every light joint - wrists, neck, the shoulders' rolls -, 5 of 80 spins
  fell and 12 drifted past 0.6 m at their stop, 4 and 8 with none. Fed to the
  shoulders too the arms swung 29 deg in the walk, and the pelvis of the texts'
  first walk bobbed 0.018 legs for 0.023, under a woman's least. To the elbows
  and the head alone, 4 and 8.
- The wear named the elbows' viscous drag as they swung in earnest: their
  gearboxes read f -0.6 N m and b +0.66 N m s/rad, 0.05 N m in all at their 1
  rad/s. A friction counts for an alarm where the whole of it moved
  (`machine.identify.drag`).

## The carriage

- The gaits' texts fold the elbows 12 deg past the stand's in a walk and a turn
  ahead, and 84 in a run, its shoulders 18 deg back (`mode_arm_fold`,
  `mode_arm_reach`). The arms come up as the robot breaks into a run and go down
  as it brakes.
- A spin, a step back and one aside keep the stand's elbows: folded there too, 3
  of 6 spins lost their stop.
- The elbow swings 0.65 of the shoulder's way, 0.4 before; the pelvis lists 4.3
  deg for 4.1. The walk stands 1.65 off a woman's band, 1.83 before.
- Of 96 plays of the keys, each of 16 begun at 6 moments, 4 fall, 11 before: 3
  shoved at 90 N as they ran, and a spin.

## The head into a turn

A person turning on the spot looks there first, the head some 25 to 45 deg ahead
of the hips. The robot turned as one block, its head 2 deg ahead: its look into
a turn waited for the drive of a walk, and a turn on the spot has none.

- Told to turn on the spot, its head goes 20 deg that way at once, before the
  first step: 12 deg round at 0.24 s with the pelvis at 6, 22 ahead in the mean.
  By an arc's look the head reached 10 of 14 deg told, 2 s late: the same dry
  drag as the elbows', fed now, and it is there in 0.8 s.
- The waist stays: turned 8 deg with the head and let go as the robot stopped,
  13 spins of 160 fell and 25 drifted past 0.6 m, where 7 and 16. By the head
  alone 4 and 8 of 80, as with no look.

## A run told to walk

The run's rows were kept till the robot had slowed to the walk's speed, and
nothing slowed it: told 1.17 m/s it ran on at 1.42 for good. The robot brakes
now as for a stop, and the walk is spliced into that brake once it is slow
enough, 0.4 s on.

The brake waits, 80 ms at most, till the legs come together from a landing.
Begun 40 to 85 ms after one, as the trailing leg pushed off, the sway aside grew
over the next 3 s, 0.3 m/s to 2, and 2 of 120 changeovers fell; none of 120 now,
none past 0.45 m/s.

## The turn on the spot that ran aside

Turned to its left for 5 s from some starts, the robot swayed farther aside at
each step, 0.06 m/s to 0.55, and fell however it was stopped: 10 of 15 from one
start, none of 15 from another 7 ms later, 4 of 80 in all.

- A sole may lie no closer to the other than 10 cm, 10.6 where that one has
  turned under the robot. The turn told them to land 10 to 13 cm apart, so every
  other landing was held off at the least and pushed the robot on to the same
  side.
- Told wider, they land 12 to 13 cm apart, none held off: of 80 turns none falls
  and none ends past 0.6 m off, where 8 did; 9 cm off in the mean, where 25. A
  person's feet are 21 to 28 cm apart as they turn (two takes).
- Begun in a sway of 0.05 m/s it ran aside still, 0.69 m in the mean of 24 and
  1.35 at most, its inner sole lifted first ([spots](spots.md)) or not. Every
  other sole landed held off, 10 cm from the other, and the one between landed
  at its own width again: a push to the same side each step. As the robot turns
  on the spot, a sole lands as far out now as the other was held (0.3 of how far
  that one stands the other side of the capture point): 0.07 m, 0.08 at most.
  With no turn told, a stand's and a stop's steps land as they did.
- In every gait that rule stood more shoves, 35 falls of 288 where 58, but there
  a step widened the next: a sidestep went 0.2 m for 0.37, a crouched walk fell.
- Left: the robot turns at 31 deg/s whatever the rate told, a person at 110 to
  130. The soles land straight ahead and use half of the hips' turn; the pelvis
  let lag farther behind its way turned 36 to 40 deg/s and ran 0.2 to 1.5 m off.
