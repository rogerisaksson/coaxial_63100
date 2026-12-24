# Findings: into a bed on its hands, up it as a larva

The robot's way into a bed over its end, from its seat on the end to its lie in
the middle (`bed-entry`, `host/lisp/humanoid/suite/bed_entry.lisp`). A floor is
set down on; foam gives, so the robot lands on it, and foam rubs, so what bears
most stays and what bears least slides. The lodge's bed, 11 starts: up to 12 cm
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
- A push opens the knees only as fast as the feet bear: none at 0.45 of the
  robot, whole at 0.60, over where they lose it. Opened at their rate whatever
  they bore, the first push slid the feet 21 cm back off the bed's end and the
  robot never came up the bed.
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

## The tables

- Near and far sides, five middles and sixteen phases took a move's table from
  5.0 to 13.4 kB, past the 5.8 the 1 kHz loop leaves it of a 32 kB first-level
  cache. Goals and rates in single precision, the rest a byte each: 4.7 kB.

## Checks

- Risen after it 9 of 9, 21.3 s after the say. The chair's moves, on the same
  tables, play bit for bit as before, 16 000 passes sat and risen; the C as the
  python.
