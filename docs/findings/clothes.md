# Findings: the robot's clothes, cloth in MuJoCo

The built robot wears a red tee and blue jeans that are simulated: flat panels
drafted off its measures, sewn along their seams, hung on its mechanism, each
garment in a MuJoCo world of its own, stepped where the robot is drawn
(`coaxial/graphics/cloth_worn.py`). The robot's own loop knows nothing of them,
so not a bit of it changes. They replace the clothes of a figure's mesh that lay
beside the tree on one machine and is on none now.

## What it runs at

One core of a 2017 desktop (Ryzen 1950X), times real time:

| Cloth | Tee | Jeans |
| --- | --- | --- |
| Elastic triangles (`elastic2d`), 40 mm | 0.5 | 0.5 |
| Edges held, a triangle's own contact, 40 mm | 1.9 | |
| Threads held, a sphere a corner, 50 mm | 4.3 | 4.7 |
| The same and a slant a cell, as built | 3.5 | 3.7 |

The two are stepped side by side, so the slower one's pace is the clothes'. All
of a frame of them but MuJoCo's steps, 1.2 ms, is one C core's
(`tools/cores/raster_cloth.c`).

## Cloth that has a cut

Held along its threads alone, cloth has no shape. Each cell lies down as a
lattice does, so the sheet follows any body smoothly, like a stocking, and no
cut shows and no fold forms. Told by the square of a way's length in each cell,
the robot standing, the middle cell of each garment:

| What is held | Tee, shortest and longest way | Jeans |
| --- | --- | --- |
| the threads | 0.78 and 1.17 of its cut | 0.92 and 1.08 |
| the threads and a slant a cell, softer | 0.97 and 1.02 | 0.98 and 1.01 |

The slant was looked for last. Three guesses before it were wrong, each told so
by a run: threads that pull and do not push (MuJoCo's tendons with a longest
length) left the cloth as smooth and 10 to 15 % long; bending a hundred times as
soft changed nothing; and thin corners alone let the cloth hang, not fold.

- As stiff as a thread (2400 N/m) a slant locks cells of 50 mm: they cannot turn
  round a knee, and a leg sat down came out through its trousers. At 4 to 9 N/m
  they hang as cut and give where a limb bends.
- A corner is a sphere, and the cloth lies its radius off the shells all round.
  At 14 mm a tee's chest had 20 mm of its 110 of ease left, a calf none: the
  clothes were tight about the drives. The spheres are 2 to 6 mm now.
- A contact with a time constant of a step holds by 67 N/m, and the threads by
  2400 drew the corners in through a knee. At 0.15 of a step it holds by 3000.

## Cut as a tailor cuts

- Cloth that keeps its cut shows a wrong one. Both garments are measured with a
  tape laid on the shells: a tee's front between its armholes was cut 372 mm and
  is 490, its shoulders' seam 60 mm long a side, the seam down the seat 343 mm
  where the tape says 376.
- The chest is 55 % of its round ahead of the arms and 45 behind. Halved evenly
  the back had 60 mm over, which lay bunched over the small of the back.
- A back cut in one piece hangs straight from the blades to the seat, whatever
  is let in at its sides. A front and a back are three panels each, their seams
  let in at the waist: the small of the back falls in 30 mm, and the front falls
  in under the chest by as much and no more hangs from it as a curtain.
- The jeans are a jeans' block: the front's crotch out by a twentieth of the
  hips, the back's by twice that, the inside's seam in at the thigh. A leg is
  565 mm round at the calf, for two drives side by side, and 405 at the hem.

## What makes cloth hold

- A thread is an equality on its length. The solver (PGS) starts each step from
  nothing, so a hard thread is not a true one: with a time constant of a step a
  collar's threads stood 14 % long, at an eighth of one 2 %. The order of the
  threads changed nothing, against what was expected.
- Coarser cloth and more passes beat finer and fewer. A step of 10 ms left 28 %
  in a stride where 8 ms leaves 6. Conjugate gradients took 0.2 ms a pass where
  PGS takes 0.05, and left the cloth no quieter.
- The bend's springs are explicit: a corner of 0.05 g was thrown 100 mm in a
  step. A corner weighs no less than 0.6 of its garment's mean.
- A world made with the torso at its origin told the collar's threads 120 mm too
  long. The segments stand where the cut has them before the world is made.
- A hull a part let a bracket 20 mm wide through between two corners; a hull a
  limb does not. A thigh of two hulls had a 40 mm tube between them: a corner
  past its middle was pushed out on the far side.

## Drawn as it is sewn

- One skin over the whole sheet rounds a seam away, and a leg is a pipe. Each
  panel has a skin of its own, through the sheet's corners, and two that are
  sewn together run the one curve along their seam: it stands open nowhere.
- A cell of 50 mm shows no fold narrower than 100. What it is pressed together
  is told by its strain, and drawn as folds across the press that give a third
  of the lost length back. Where they run is the cloth's own, so they come and
  go with the press and do not wander.
- Cloth is drawn 3 mm out of its skin. Each panel along its own way, a seam
  where two meet sharply stood up to 6 mm open and the mechanism showed through
  it. All that meet at a seam go out one way now, and none stands open.
- Stitches, pockets and cuffs are told in metres on the flat panel and drawn as
  shares of its skin, so they go with it into its folds.
- The jeans' lowest row was taken for the one under the knee, so all of a shank
  was drawn under its trousers and its plates stood out of them, sat down.

## What kept a leg in its trousers

Told on a recorded lie, the knees to 137 deg on its back:

| A trouser's row meets | The legs |
| --- | --- |
| every limb near it, all as hard | out at 8.8 s: wrung out behind the knee |
| its own limb alone | out at 1.2 s: slipped off the thigh at the hip |
| its own hard, the others softly | out at 8.9 s: pushed past the hip |
| its own and the hips hard, the calf softly | out at 10.8 s, straightened |
| the same, and drawn back along its limb | in, to the end |

The rows that go round their limbs are counted each frame; under three quarters
of them the garment is hung anew. None of three recordings, a walk, a sit and a
lie, needs it.

A joint's drum turns in its place, so it may hold the cloth of both its limbs: a
knee's holds the thigh's rows too, a shoulder's bears the tee. The rest of an
arm gives way to the tee's body, which an arm raised pressed against the chest
from the other side: its threads there stood 16 % long, and stand 9.

## Cloth goes with its limb

The world is told where a shell stands and never how fast it goes. A contact
brakes the corner that meets it against a wall it takes for still, so the cloth
a limb pushes hangs 16 mm behind it a m/s. The air's drag was told against the
pelvis, and a shin swung at 3 m/s was dragged back by three times its trouser's
weight. A walk, a brake and a stop, from four starts:

| Round a limb, the cloth | Longest thread | Rows round their limb |
| --- | --- | --- |
| dragged against the pelvis | 9 to 14 % | 0.85 of them at the least |
| dragged against its limb | 6 to 10 % | 0.88 |
| the same, and handed what the limb gains of speed | 5 to 6 % | 0.96 |

- A leg kicked 60 degrees in a quarter of a second hung its trouser 142 to 158
  mm behind the shin and came out of it. Now it hangs 44 to 52 mm behind.
- Shells laid two steps further ahead were expected to take the 16 mm away, and
  drew the threads 28 % long instead: they start and stop as hard as before.
- Sat down it changes nothing, and a lie is as near its limit as it was.
- A recording at 100 Hz read at its nearest row, 60 times a second, gives a limb
  10 ms of its way in one frame and 20 in the next. The jeans were hung anew in
  five runs of five. Read between its rows they were in none of twelve.

## Where a shell ends

A shell pushes a corner out the nearest way: at its end along the limb, not off
it. Two that meet there push against each other, and the corner sinks in. Told
on 9 s of moves - a stride, sat down, a bow, the arms raised - from 12 starts a
nanometre apart, the robot set off at 0.7 m/s at once:

| A limb's shells | Sleeve off its arm | Hem in under its shin |
| --- | --- | --- |
| the arm's two 10 mm over each other, the shin's to the ankle | 1 of 12 | 11 of 12 |
| the arm's two 100 mm over each other, as the arm is thick | 0 | 11 |
| the same, the shoe a shell of its own | 0 | 12, for twice as long |
| the same, no shoe, the shin's shell run on to the sole | 0 | 0 |

The shoe was expected to hold the hem; it made one more seam. With a hem as
narrow as the shin lets it be the sole was not far enough: a hem slides 60 mm
down as the foot pushes off, and its corner went out through the shell's end and
in, 28 % long. The shin's shell runs 140 mm past the sole, and the walk's
longest thread is 9 % long.

A hanging cloth is chaotic, so one run is one sample: from three starts the
tee's threads stood within 6.7 to 7.9 % in 95 frames of 100, the worst frame of
a run 13. The suite holds the first.
