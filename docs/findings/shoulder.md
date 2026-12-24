# Findings: the shoulder's roll on the robot

The shoulder's second joint as the CAD builds it
(`tools/render/shoulder_rolled.py`): the arm rolls out about the trunk's
fore-and-aft axis, -30 to 95 deg, by a drive on the chest. 33.20 kg for 31.84,
1.36 of it on the chest, 23 drives for 21. What that changed of how the robot
moves, each against the tree before it.

## The law holds it

- At the posture's weight the step used the rolls to lift the robot's centre of
  mass: hopping down off a chair the throw asks 12.4 m/s^2 up, both rolls went
  to their drives' clamp, 50.6 N m, and the arms flew from 2 to 96 deg in 0.1 s.
  The legs carried what was left and the soles never left the seat. Hung
  straight down an arm's own centre lies aside of the roll's axis, 49 mm in from
  the shoulder, so the roll lifts it at once; the pitch does not.
- The roll's row is a contact's point's weight now (`wrench.STILLED`,
  `W_STILL`): the roll is held where the law asks it and no solve spends it.
  Thrown, the robot leaves the floor at 0.98 m/s where it left at 1.02, and a
  hand pulled back 25 N for 0.8 s comes back within 0.03 rad of its rest as
  before; left loose it stayed 0.55 off.
- Sat on the floor at rest, limp, the arms fall in to their stops. The
  scoot held them there, fists together under the robot, and it fell in 12 of 13
  starts as it went back; squared as its legs' rolls are, 13 of 13 sit and scoot
  (`scoot.lisp`).

## Into the bed on its toes

- The robot moves up the bed by bridging on its head and its feet and pushing.
  The mattress rubs all of it alike: 0.6 at rest, 0.45 once it slides. What
  bears less slides first, and goes on sliding.
- On its whole soles its centre of mass stood midway, 0.53 of the way from its
  head to its feet: the head slid and each stroke took it 0.21 m. With the chest
  heavier it stood at 0.515, the feet slid, and a stroke took it 0.01 to 0.03 m.
  The robot lay 0.6 m short of the middle, slid off the end as it rose, and
  stood in 6 of 11.
- On its toes with its feet drawn in under its knees the feet bear 0.64-0.73:
  0.20-0.30 m a stroke in 11 variants of 12, by the hips' angle, the neck's and
  the pace. No stiffer neck or hips, slower or faster push did it on the soles
  (0.09 m at the most, 30 variants, each tried from one saved pose).
- The bridges are a wave now, and the push yields where its feet do
  ([wriggle](wriggle.md)).

## In the middle of the bed

- Told the bed, the robot aims at the middle of its end but was let land
  wherever its hands still hung within it, 0.31 m aside: it stopped 0.29 m off,
  always on the side it came from, and lay with an arm along the long side's
  edge. The robot may land its stops' spread aside now, 0.13 m (`dock.LANDS`):
  3 cm off the middle from the room, 4 and 8 from the bed's side, 20 before.

## Off the bed

- Scooted to the bed's edge with its trunk 15 deg forward, the heavier chest
  took the robot off its seat onto its feet and it rocked back, 19 deg to -20:
  its law took it over at 0.17 m/s and it fell in 3 of 9. At 10 deg, at 5, or
  with 0.6 s more to sit still it was handed over at 0.02-0.04 m/s and stood,
  16 of 16 from the two poses saved where it had fallen.

## Onto the chair

- Off a seat over its shins the robot rows itself back over its fists.
  Straight, its arms set them 0.276 m aside of its middle; the lodge chair's
  half seat is 0.303, its eyes have the seat 2 cm off and it lands up to 3 cm
  off that: in 5 errands of 8 a fist came down on the seat's edge or past it.
  That one bore 8-31 % of the stroke, the other rowed the robot up to 16 cm
  aside, and once off the seat.
- The rolls draw the fists in, 3.5 deg, 1 cm off the hips as they pass: lifted
  off where its text sought them, drawn in and set down in the stroke
  (`chair-mount`'s `:gather`) each bears 44-56 %, 19 sits of 19 from errands
  and the tour, the robot within 2 cm of where it sat down, one stroke in 18 of
  them. Drawn in under load, 36 and 64 %; set down first by plumb arms, its
  trunk went back 23 deg and it took two and three strokes.
- Risen from them all, 9 of 9. Told to rise 4.8 cm aside the robot found no
  room for its fists and waited for ever; in by the rolls they have it
  (`seated.aside`).

## Off the chair

- Leaning as far as before (hips -114 deg) took its centre of mass 5 cm over its
  soles at 0.24 m/s and it fell forward in 2 starts of 5; at -108 in none.
