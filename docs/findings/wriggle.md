# Findings: into a bed on its hands, up it as a larva, and out of it

The robot's way into a bed over its end, from its seat on the end to its lie in
the middle (`bed-entry`, `host/lisp/humanoid/suite/bed_entry.lisp`), and out of
it to its seat on the edge (`bed-exit`, `bed_exit.lisp`). A floor is set down
on; foam gives, so the robot lands on it, and foam rubs, so what bears most
stays and what bears least slides. The lodge's bed, 11 starts: up to 12 cm
aside of the end's middle, up to 8 cm further off it, up to 5 deg askew.

## The landing

- The robot laid itself back as a plank, its legs out: its head came down at
  2.3 m/s, its legs stood 60-80 deg up in the air, and three like bridges on its
  head took it to the middle in 14.9 s.
- Now its arms reach back as it leans, its hands take 0.12 of it, its elbows
  fold under it, and once it tips past its balance its knees come up, a
  counterweight to its trunk: the head comes down at 1.0-1.1 m/s. Each part ends
  by what the robot senses: on its hands, tipped, lying.
- No joint passes 180 deg/s: thrown back at 190, a shoulder went at 203.
- The hips open at the pull's own pace. Told the puppet's -75 deg off a bed
  0.50 m up, where the robot sits at -69, it stood up off the bed and fell.

## The wave

- The feet come in under the knees one after the other, the pelvis comes up on
  both, they push it up the bed on its shoulders and its head, and it sinks as
  the near foot steps in while the far one still pushes; then the sides change
  over. 20-24 cm a wave, two or three waves, the middle in 13.7-13.9 s (one of
  15.9), 11 of 11: within 7.3 cm along the bed and 8 aside (12 begun 12 aside),
  rolled 25 deg at the most, 18 off the bed's line.
- A push opens the knees only as fast as the feet bear. Opened at their rate
  whatever they bore, the first push slid the feet 21 cm back off the bed's end
  and the robot never came up the bed.
- Foam springs. With its shoulder blades on the bed the robot bore 0.60 on its
  feet as it lifted and 0.42 a tenth of a second on: a grip had and lost, the
  push over with the knees at 134 and 148. What came next asked for the hips'
  angle alone, so it let its legs down 58 cm short of the middle, from 22 starts
  of 22. The way off the wave asks how far it is short now: ten waves of 6 to 8
  cm, 18 s to the middle.
- The arms lay by its sides all that while. Now the elbows go 50 degrees aside
  as the feet come in, dig 36 degrees down into the foam as it lifts, and are
  drawn in to its sides as it pushes, its upper back borne off the bed, a
  shoulder at 35 N m of its 51.
- From one start of five the robot then stood 16 s in a push, at the edge of a
  grip it never had whole: the knees, 3 degrees short, told on at next to
  nothing. A push is over where the feet hold the knees back so and the robot is
  still. Over at the first dip instead, strokes ended on the bounce, 4 cm on;
  told on at a seventh of their rate whatever the feet bore, 12.
- Along the bed the arms pushed with 30 N and the feet with none, far from
  sliding: their limits, 0.45 and 0.60 of the robot, were a push's without arms.
  0.32 and 0.47 now.
- A push begun at half the robot on its feet, 0.15 s into the lift, bridged up
  and went nowhere: 19 cm lost as the pelvis sank. The lift is done first now,
  pelvis up and elbows dug in: 22, 23 and 16 cm, 18.1 s in all, from every start
  of nine from 8 cm aside to 10 the other way.
- The hips shift the pelvis over the feet toward the middle as they push, 200
  deg a metre the robot lies aside, 12 at the most: begun 8 cm aside it ends
  within 8, 5 deg askew within 8; left to itself 12 and 15.
- One side leading the push turned the robot 10-20 deg a wave. Led by one side
  again and again to steer, the robot turned no way back: it rolled onto its
  arm, the arm bore a third of it, and a wave took it 6-13 cm. Both sides push
  alike, and only the feet's steps, the trunk's bend and the head take turns.
- At the middle the knees rock over to one side, less to the other, and the legs
  are let down one after the other.

## The joints' speeds

- Each phase began and ended at rest: a stop every 0.3-0.8 s. A joint's speed is
  carried from phase to phase now (`anatomy.eased`): up to its rate in 0.22 s,
  braked so that it never passes its goal, the last of the way over 0.10 s; and
  a phase is over within some degrees of its goals, before the joints stop.
- An arrival shorter than the ramp passed the goal by 2 deg. The brake's law,
  sqrt(2 a (e - last / 2)), holds the ramp's own deceleration to the end.

## The way out

- The robot sat up as a plank on both arms, then scooted: seven strokes of
  1.8 s, its trunk swung 70 deg in each, its pelvis bearing 0.6-0.9 of it. A
  stroke took it 3.4 cm, 25 cm in 11 s of the 22 its rise took.
- What drags on the foam holds the robot, so what is to move is borne off it.
  The elbows dug in beside its waist and the feet under its knees, its upper
  arms swing under its shoulders: arms 0.56 and feet 0.44 of it, its pelvis
  none, 20 cm in 0.5 s. On hands and feet the knees fold and the pelvis goes to
  the heels, 20-40 cm more. With the feet over the edge the knees fold about it.
- 11 lies of 11 stand 10.1-11.8 s after the say, the trunk rolled 16 deg at the
  most, the head no faster than 1.3 m/s (1.8 before). One was 6 cm up the bed
  and 18 deg askew: the robot pulls twice.
- The robot rolled over sideways and off the bed in 6 of 11, then 5, then 2,
  each from what it bore on. A second crab with the feet at the edge: none
  under 0.58 m from it now. The trunk upright as the legs went out, the hands
  bearing nothing: the hips hold it leant 38 deg back on them till the feet are
  down. The hands 10 deg out from its sides, the lie askew: 20.
- The hands' angle is the body's. With the chest's drives 25 mm further back
  and the trunk 0.3 kg lighter the joints were told the same to 0.3 deg, and
  the robot rose from 5 of 9 starts for 9: from `fold` on it sits on its near
  buttock, its near hand and its far foot, rolling 12 deg/s, and as the far
  leg went over the edge it rolled 80 deg off the bed where the old body
  stopped at 23, caught by its near thigh. The hands 21 deg out: 8 of 9 rise.
  22: 18 of 18, rolled 16 at the most. 23: 9 of 9. 24: 3 of 9 - level on both
  buttocks the robot slides less and sits up 10 to 25 cm short of the edge. 22.
- The legs go out nearly together. The near one 0.5 s ahead, the foot still
  planted lifted that side of the pelvis and the arms turned it 26 deg.
- Over the edge the legs fold straight down. Stretched out over it their weight
  tipped the pelvis forward, the trunk swung upright and the robot slid off with
  its legs straight in 10 of 11.
- The feet come down flat, their toes up 26 deg. Toes first they bore nothing
  and the robot slid off the edge.
- The hips' hold on the trunk's pitch winds up while the trunk hangs back:
  folded to -118 deg they threw it off the edge as it came up. The range ends
  at -104, 8 past the seat's.
- A shoulder's drive gives all its torque 21 deg behind its command. Told on at
  its rate the command ran 35 ahead of the arm bearing the robot, and as the
  load came off the arm snapped through at 399 deg/s. A joint that yields is
  told less of its rate from 0.3 of that torque on, 0.15 of it at all of it:
  none past 200.
- Told to go on by the clock's text, a robot fallen onto its back drew its knees
  to its chest and lay there: past 72 deg back it begins its way out anew.
- From 0.07 m aside of the bed's middle on, the feet hung at the bed's end as
  the trunk was to come up over them: the hips folded, lifted the legs instead
  and the robot slid off. Now it sits up over its feet only where they bear and
  its trunk is at most 31 deg back. Else its hands are set down by its hips, the
  elbows bent, and the elbows bring it up. The hips shift the robot toward the
  bed's middle on the way, 250 deg a metre. From 0.10 m aside to 0.13 the other way 59
  of 59 rise within 14 s ([onward](onward.md)).

## The tables

- Near and far sides, five middles and sixteen phases took a move's table from
  5.0 to 13.4 kB, past the 5.8 the 1 kHz loop leaves it of a 32 kB first-level
  cache. Goals and rates in single precision, the rest a byte each: 5.2 kB.

## Checks

- Risen after it by the old way 9 of 9, 21.3 s after the say. The chair's
  moves, on the same tables, play bit for bit as before, 16 000 passes sat and
  risen; the C as the python.
