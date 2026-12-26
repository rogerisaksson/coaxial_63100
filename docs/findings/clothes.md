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
| Threads held, a sphere a corner, 50 mm, as built | 4.3 | 4.7 |

The two are stepped side by side, so the slower one's pace is the clothes'. A
page's frame of the robot walking takes 52.2 ms with them and took 52.5 without:
what they cover is not drawn, and all of a frame of them but MuJoCo's steps is
one C core's (`tools/cores/raster_cloth.c`).

## Cut as a tailor cuts

- A garment shaped round the robot - each row a hull of the mechanism and an
  ease - looked like a stretch: smooth, round, a pipe down each leg. Woven cloth
  is flat, and what is over hangs in folds. The threads are now as long as on a
  flat panel, whatever the body under them.
- The jeans are the classic trouser block: the front's crotch out by a sixteenth
  of the hips' girth and 5 mm, the back's by half as much again on a seam that
  leans 20 mm and stands 20 mm higher at the waist, a front of a quarter of the
  hips and 5 mm, a back of a quarter and 15 mm, a knee line halfway down less 50
  mm. The hem is as narrow as the calf lets it be: two drives side by side, 505
  mm round.
- The tee is a front, a back and two sleeves with an 80 mm cap. A front is 48 mm
  longer than its back over the armpit, for a chest as deep as this one's.
- The panels are measured on the shells the cloth lies on. Measured on the
  parts, a seat's row was laid 20 mm inside the shells.
- A collar held in a round of another length than its neckline had two threads
  80 % long; the round is now the neckline's length.

## What makes cloth hold

- A thread is an equality on its length. The solver (PGS) starts each step from
  nothing, so a hard thread is not a true one: with a time constant of a step a
  collar's threads stood 14 % long, at an eighth of one 2 %. The order of the
  threads changed nothing, against what was expected.
- Coarser cloth and more passes beat finer and fewer. A step of 10 ms left 28 %
  in a stride where 8 ms leaves 6.
- The bend's springs are explicit: a corner of 0.05 g was thrown 100 mm in a
  step. A corner weighs no less than 0.6 of its garment's mean.
- A world made with the torso at its origin told the collar's threads 120 mm too
  long. The segments stand where the cut has them before the world is made.
- A hull a part let a bracket 20 mm wide through between two corners; a hull a
  limb does not. A thigh of two hulls had a 40 mm tube between them: a corner
  past its middle was pushed out on the far side.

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
lie, needs it, the lie from 12 starts a nanometre apart.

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

The shoe was expected to hold the hem; it made one more seam. A hanging cloth is
chaotic, so one run is one sample: over 24 starts the worst frame of a run had
7 to 27 % long threads, 95 frames of 100 stood within 4 to 7 %. The suite holds
the second.
