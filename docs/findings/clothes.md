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
| The same and a slant a cell held too | 3.5 | 3.7 |
| The same, the slants springs, 120 steps a second for 125, as built | 5.2 | 4.7 |

The two are stepped side by side, so the slower one's pace is the clothes'. All
of a frame of them but MuJoCo's steps is one C core's
(`tools/cores/raster_cloth.c`). At 125 steps a second a page of 60 frames took
three steps in most frames; at 120 it takes two. At 60 a second the threads
stood 40 % long.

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
  round a knee, and a leg sat down came out through its trousers. As a spring of
  1.5 to 3 N/m they hang as cut and give where a limb bends. A tee's at 2 N/m
  drew its sleeves a third longer as an arm was raised.
- A corner is a sphere, and the cloth lies its radius off the shells all round.
  At 14 mm a tee's chest had 20 mm of its 110 of ease left, a calf none: the
  clothes were tight about the drives. The spheres are 2 to 4 mm now, and a tee
  lies 6 mm over what the jeans cover.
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
  hips, the back's by twice that, the inside's seam in at the thigh.
- A leg 565 mm round at the calf and 548 at the knee hung as a bell. The calf's
  two drives are 505 round: a leg is 510 at the thigh, 495, 519 and 360 at the
  hem, and hangs straight.
- One width from the arms to the hem, that of the shoulders' drives, is a sack.
  A tee is taped at the hips, the belt, the waist and under the arms. Too narrow
  at the hips, where the seat stands out furthest, it was caught on it.
- What a tee is narrower at its waist its seams take: let in ahead, under the
  chest's drives, it drew them; its back takes most, and falls in 12 mm at the
  small of it.
- An arm raised draws the armpit up over the shoulders' drives and the waist up
  to the ribs. Told by the longest hundredth of the threads, the arm at 160 deg:

| A tee's ease under the arms, its sleeve's cap | Threads long |
| --- | --- |
| 80 mm, 130 high | 26 to 28 %, a sleeve off its arm in some starts |
| 170 mm, 130 high | 25 to 29 |
| 170 mm, 105 high, as built | 6 to 7 |

- Cut alike front and back, the hem rode up ahead: the front is 38 mm longer
  than its tape, the back 8 shorter.
- A sleeve was laid a fifth wider than it is cut as it was sewn in, and its
  threads threw it together through the arm: off it in 2 to 4 starts of 8. Laid
  as wide as it is cut it stayed on in 50 of 50.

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
  go with the press and do not wander. Told along four ways, two as pressed as
  each other drew a chequer; along eight, the most pressed by far the most, one
  fold runs.
- Cloth is drawn 3 mm out of its skin. Each panel along its own way, a seam
  where two meet sharply stood up to 6 mm open and the mechanism showed through
  it. All that meet at a seam go out one way now, and none stands open.
- Stitches, pockets and cuffs are told in metres on the flat panel and drawn as
  shares of its skin, so they go with it into its folds.
- The jeans' lowest row was taken for the one under the knee, so all of a shank
  was drawn under its trousers and its plates stood out of them, sat down.

## The clothes over the mechanism

Seen through its clothes (U) the robot had plates outside them: the seat's rims,
the knees, the calves' drives and the shoulders. Dressed that was hidden, for
what the clothes cover is not drawn.

- The cloth's world holds its corners off the mechanism, and they are 50 mm
  apart. Between them the skin cut across a round, and every other half of a
  fold lay further in: 2 to 12 % of a garment, up to 18 mm.
- The skin is kept 3 mm off the mechanism itself now (`cloth_tucked.Clear`), two
  rounds, what a corner is moved shared as under the tee.

| Seen from twelve ways, outside the clothes, cm2 a view | before | now |
| --- | --- | --- |
| stood | 26 | 1 |
| in a stride | 42 | 5 |
| sat | 53 | 1 |
| bowed | 72 | 14 |

- What is left is seen in at the neck, the sleeves and the hems.
- Pushed out through its nearest face, a corner either side of an edge went its
  own way: over a shoulder's drum the cells were 24 mm for 8, and the cloth
  between them cut the edge off. Lifted the way the cloth faces they stay
  whole.
- Asked of its three nearest shells a sleeve's corner was asked of the arm's
  alone, and lay in the trunk's: 238 of them with the arms up. Each is asked of
  every shell within 10 cm.
- Where an arm lies on the chest there is no room, for the hulls lie up to 60 mm
  in each other. The cloth lies midway there, and none of it is seen.
- The spine's cranks and rods go with neither pelvis nor trunk. Taken for the
  pelvis's they were 33 mm out of its shell in a bow, and a rod's end stood out
  through the back. They have shells and frames of their own.
- A shell the cloth's world steps against has 40 corners, and by those the hips'
  drives, the seat's rims and the shoulders' stages stand 5 to 7 mm out. The
  skin is kept off hulls told to 1 mm.
- The jeans were held 30 mm inside the tee at the waist, for a tee drawn up. So
  5 % of them went back into the hips. Held by the corner nearest now, 5 mm is
  enough all over, and none stands out in the walk.
- Both garments cost 5 ms a frame. The shells' faces are turned once, not each
  corner into each shell, and a corner still clear of the face it was clear of
  before is done with.

## The jeans under the tee

Each garment is stepped in a world of its own and neither feels the other. What
of the jeans lies under the tee is held inside it as they are drawn
(`cloth_tucked`). Of the corners under it, through a walk, a sit, a bow and the
arms raised:

| A corner is held inside | Out through the tee |
| --- | --- |
| nothing | 189 of 1 000, up to 61 mm |
| the tee's corner nearest it at rest | 27, up to 62 mm: the cloth had slid 33 to 48 |
| the one nearest it now, four times over, the push shared | 0.2 to 0.7 in twelve runs, none in the walk |

- Held inside the outer layer of a fold, a flap of the waist lay bare under it.
  Asked again, a corner finds the next layer: on a meander that hangs over
  itself 519 of 1 000 were out, 84 after one round, 1 after two, 0 after three.
- Pushed in one by one the corners stood in teeth along the hem, and pockets and
  stitches came off the cloth. What each is pushed is shared with those woven
  beside it and over the seams, and it is the skin that is pushed, not what is
  drawn on it: the lap goes down to the hem in a slope.
- A corner past the hem along the cloth is let go within 25 mm. By how far off
  the tee's corner is alone, the lap of a robot that sat was drawn in under it.
- The hold costs 4 ms a frame, its search most of that. A row of cells read as
  one run was a third faster than cell by cell.
- How many stand out is chance of the cloth's moves: stirred by 0.001 degrees a
  joint, 52 to 446 of 310 000 in nineteen runs, and the gate went red on arm64
  by it. Shared once more before the last word, they come out at the hem; the
  last round shares nothing, and twelve runs give 57 to 204.
- Drawn, whole patches of those counted lay in the folds of the belly as the
  robot bows, out of one layer of the tee and under the next. A corner is out
  where none of the tee lies beyond it. The old hold is still told by that, 98
  of 100 of its own.
- Asked only of the tee's corners that face its own way, for a hem folded in,
  no fewer stood out and the search took twice as long: not kept.

## A tee hangs by its own weight

The tee was cut by a tape round the robot at four heights, with an ease at each.
Taped so at a waist of 689 mm it was 820 mm round there and 1 075 at the hips: a
bodice, and it lay on the robot at the waist as if it stuck to it. A tee is cut
near straight. The hips are taped, and the waist is 70 mm less, whatever the
robot's is (`cloth_tee.LET_IN`): the tee hangs from the shoulder blades now.

- The cloth is a heavy jersey, 220 g/m2 for 180, its slants twice as stiff and its
  bends two and a half times. Stiffer and heavier still, 260 g/m2, its threads
  stood 20 % long: the world's passes did not carry its weight. A bend of 4 N/m
  blew it up as it was hung.
- Each corner is braked by the air against the segment it hangs about, as the air
  in a trouser leg goes with the leg. A tee braked as hard went with the trunk as
  if in syrup: 3 1/s for 8.
- Friction would hold a cloth where it lies. In the garment's world it held the
  tee to the hips as the trunk bowed, and its threads were drawn to twice their
  length: not kept.
- A tee that blew up took 12 GB of the bench's memory: the sampling of a drawn
  body split its triangles, metres long, without a bound. Both refuse now, the
  hanging and the sampling (`cloth_worn`, `shapes.DENSE_MOST`).

## The tee over the back's plates

- The tee met the pelvis as one hull with the spine's cranks and rods in it, where
  they stand at rest. In a bow that block stood up behind, no eye saw it, and the
  tee hung from its corner as a tent over the seat. Each crank, rod, plate and
  blade is a shell of its own now, in its own frame (`cloth_shells.LINKS`).
- A corner met the three shells it hung nearest at rest. A bow draws the back on
  from plate to plate, and it sank through the next. Each meets every link within
  160 mm besides the three: with the plates among the three a corner stood 33 mm
  in the trunk.
- Straight blocks that lap push a corner at their edges up or aside. The tee was
  threaded in behind the plates as it was hung, and hung 60 mm short. A link's
  shell is 22 mm wider all round 40 mm further in, so every side of it faces out,
  and the cloth lies on a crank's eye as a tent: 30 mm across, an eye had come up
  between two corners.
- `thinned` was told how fine a shell the skin is kept off, 1 mm and 100 corners,
  and took 2 and 40 all the same. What it is told holds now.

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

## Cloth is stepped in its limb's frame

MuJoCo takes a body it is told the place of for still. So a contact brakes the
corner that meets it against a wall that does not go: the cloth a limb pushes
sinks into it by 16 mm a m/s, less what the limb is laid ahead. As the leg first
swung back at 1.5 m/s the calf stood 36 to 42 mm in its trouser leg and came out
through it, from five starts of five, and the suite left the worst hundredth out
and did not see it.

What was tried first, each expected to hold it and none did: the drag told
against the limb, the cloth handed what the limb gains of speed, the shells laid
further ahead, more passes for the contact, stiffer contacts, wider spheres. The
row's own speed cannot be told either: the step tells it anew.

Now each corner is borne a step with the segment it hangs about, and what is
stepped is how it goes about that. What the limb gains of speed the cloth is
left behind by, whole: its own inertia, and no share of it made up. The moves of
the suite from three to five starts shaken by a millimetre:

| | Before | Borne |
| --- | --- | --- |
| Deepest the jeans' limbs stand in them | 36 to 42 mm | 0 to 3 mm |
| Frames of 550 with a row off its limb | 540 | 0 |
| Longest thread of the jeans | 14 to 26 % | 6 to 7 % |
| A leg kicked 60 degrees in 0.25 s, its trouser behind | 48 mm | 24 mm |

A recording at 100 Hz read at its nearest row, 60 times a second, gives a limb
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

A hanging cloth is chaotic, so one run is one sample: from five starts the
tee's threads stood within 4.2 to 4.8 % in 95 frames of 100, the worst frame of
a run 8. The suite holds the first.

## What stood out over a hem

As the robot walked, a grey patch came and went over a trouser's hem: the rods
that drive the ankle, 18 mm out at the worst. The shin's shells miss them by 7
mm at the most, wherever the ankle is. The rest is the cloth's own: told at
corners 50 mm apart, it cuts through a shin's round between two of them.

- A shell a rod, in the rod's own frame, helped little: a rod is thinner than a
  cell, and went through between the corners.
- The trouser is kept 6 mm off the shin (`cloth_world.SHIN_M`), as the tee is
  off the jeans, and its hem is 395 mm round for 360: narrower, its threads
  stood 5 % long there at rest. Over one step from four sides the mechanism is
  seen through on 612 pixels for 4790. Kept 12 mm off, the hem kicks up behind.

## A glove, knitted

The build with hands that grip wears gloves (`cloth_glove`, `cloth_gloved`), made as the tee and the jeans are: panels
of threads, sewn, hung in a world of their own on convex shells of what is under them, drawn by the same skins. The
cloth is another: a knit that gives.

- A first one was cut as a leather glove is, of fifteen flat pieces with strips between the fingers. That one hung well
  and looked like a glove; a model of a seamless one was then sent as what was wanted.
- A knitted glove was never flat. Told as its tubes slit open and unrolled, a finger bent 60 deg turned 26 cells over;
  its threads stood 50 % long and 16 corners lay in the hand. A thread is as long as on the shape it is knitted to now.
- The knit's corners stand 10 mm apart, a fifth of a tee's. In a step of 1/120 s as much falls as in a tee, and that is five
  times as much of a thread: at that step the threads stood 175 % long and a third of the rows were off their bones. At a
  quarter of it 1 %, and every row round.
- A thread's time constant makes it give: at 0.12 of a step, as a tee's, or at half a step, as a knit. At two steps the
  knit hung slack in ridges. Knitted 1.5 % small and laid close, it is drawn out 13 % at the worst hundredth, at the
  edges of the pads, and lies smooth.
- A tip was told as a half round and is a box round at its edges by 5 mm: the shell lay up to 2.4 mm inside the pad's
  corners. With shell and knit as the tip is, the worst thread is drawn out 28 % for 46.
- Laid 1.6 mm off the thumb it was 10 mm too wide round it and lay in flutes.
- Of 5 079 corners of the hand's real parts 1.1 % stand out of it as it is drawn, 2.4 mm at the most: sharp edges of the
  thumb's root, its metacarpal and the heel. The shells it is hung on have none.
- A glove is hung once, on a hand at rest, in 6 s, and kept with the body: the robot's law holds its fingers still, so a frame
  of the walk costs nothing more.
