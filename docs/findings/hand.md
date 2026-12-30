# The hand: five digits of stock gears, micro servos behind slip clutches, a thumb on a hinge, a work glove

`machine/body/hand_form.py` has its sizes, `tools/render/hand_solids.py` its parts as CAD solids,
`machine/body/hand.py` its physics, `tools/sim/finger.py` what it bears, `tools/sim/grips.py` how it holds,
`coaxial/graphics/cloth_glove.py` its glove. A build of the robot wears it (`machine/world/hands.py`).
`tests/test_finger.py`, `tests/test_hand_solids.py` and `tests/test_hands.py` keep all of it. The thought is a
film's (Mishima and Ozawa, a finger with gears in series, IROS 2014); the train, its sizes and its shape are this
tree's own.

## What stood

The robot's hand is a ball of 30 mm and one capsule of 14 mm on one joint, and that joint is held at 80 deg: it
grips nothing. A first hand of one large motor and springs weighed 765 g an arm, 457 of it on the forearm. A
second had this one's drives, four fingers alike and a fin on the palm's heel for a thumb: 508 g. This one weighs
614 g, all of it in the hand, and its glove 25.

## The digits

- One chain of gears runs from a hub on a digit's first joint to a wheel fixed in its tip. The hub has 40
  teeth, a finger's middle joint 24, the last 16, module 0.5 mm; three idlers stand between two joints. All
  are stock steel wheels, of four sizes only.
- The joints' torques stand as 1 : 0.6 : 0.4 whatever stops a phalanx, so the others close on round what is
  held: no sensor, no second drive. With a middle wheel of 20 teeth a smooth full bottle was lost at every place
  it was laid, with 24 at none.
- The idlers give the lengths, and they are a human's (66 adults X-rayed: Buryanov and Kotiuk, 2010): the first
  phalanges 38, 44, 40 and 34 mm from the index on, a human's 39.8, 44.6, 41.4 and 32.7; the thumb's metacarpal 49
  and its phalanx 32, a human's 46.2 and 31.6. The second is 28 in every finger, so the little one's is 10 mm long
  for a human's. The knuckle turns to 110 deg, the others to 105 and 75, the thumb's first joint to 60.
- Two bands of soft urethane over a finger's outer joints' backs pull them straight, 0.12 and 0.06 N m/rad: the
  middle joint's the stiffer, so the tip curls after the knuckle has pressed. The servo turns the digit open again.
- Beside each wheel at a joint the print stands 1.3 mm prouder than its teeth, and a tongue of the palm's goes in
  before each hub: a glove drawn over the hand meets no tooth. A stiff cover has no room there: a finger folds 105.

## The drives

- A finger has its own micro servo in the palm: 23 x 12 x 27.5 mm, 20.6 g, 0.44 N m at stall, on a serial bus
  that tells its place and its load. Two stages of stock wheels, 16-16-40 twice, make 6.25 : 1. To grip it gives
  0.19 N m; to hold, the wheels' friction with it, 0.136 of the 0.147 it is rated to give for good. A finger
  shuts in 1.9 s.
- The thumb has two such servos, one stage each, 2.5 : 1: one in its metacarpal closes it with 0.38 N m, one in
  the palm's heel swings it. They bear 0.140 and 0.111 N m as they hold.
- Behind every servo sits a slip clutch, all six alike: a big wheel between two bronze rings, a plate on two
  flats, a disc spring of 16 x 8.2 x 0.6 mm, a snap ring. Pressed with 392 N it slips at 0.56 N m, 1.3 times what a
  finger's grip asks. The servo can turn it round, and at its stall it would break the finger.
- In the robot's walk the clutch keeps the teeth's load at 1.3 times the grip's. With the drive stiff on the
  chain the same walk struck them 3.0 to 3.6 times.
- How hard a clutch presses is set by shims under the snap ring, and its slip is to be measured on each: with
  a friction of 0.15 in place of the 0.10 it is reckoned with, it slips at 7.8 N m, past what the lids bear.

## The thumb

- The thumb stands at the index's side and swings on a hinge that lies on the palm's face, 45 deg off the hand's length:
  from beside the index 60 deg round to against the fingers, leant 12 deg in over the palm and 5 to them.
- The hinge's line was sought by what the walk lays on the thumb: what is held presses it onto a stop, a foot on the
  heel's face, with up to 3.1 N m, and never off it by more than 0.15 N m of the 0.3 its servo gives. So a small
  servo swings it and none has to hold it.
- The thumb's pads are 5 mm thick, the fingers' 3. With 3 the bare print of its joint met a bottle first and bore 41 N of it:
  on friction 0.5 the bottle was lost at all five places. With 5 it slips 2.9 mm at the most.
- Closed with nothing in the hand it runs into the index: a fist is made with the thumb at rest.

## Palm and heel

- Two fingers share a bay, their servos one over the other, their stages at either side. The palm is 80 mm wide
  and 27.9 thick. Each lane is a box and a lid; the servos' lugs are clamped between the two with no screw. One M3
  rod holds the four together at the knuckles, six M3 bolts into brass hold them to the heel.
- The heel ends in a spigot of 25.8 mm for the forearm's 30 x 2 tube, and reaches 10 mm past the wrist: the tube is
  to be that much shorter.

## The pads and the glove

- What meets the held wears a pad of soft urethane, printed with a little infill so that it sinks in, a handlebar
  grip's blocks on its face. A pad is slid on its rails from the side.
- A pad's stiffness is reckoned from what is sold: a 60 Shore A filament's modulus solid is 3.5 MPa - a 70A's
  1.7 MPa at 20 %, by its maker's sheet, by the two's stresses at 100 %, 1.5 and 3.6. A printed 82A reads 86
  Shore A solid and 44 at a tenth of infill. So a 60A at a fifth is 0.88 MPa, 24 Shore A: a mountain bike
  grip's rubber is 15 to 25.
- Friction: a soft urethane film at rest on dry steel is told as 0.8 to 1.5; a printed 82A sliding on steel
  0.5. So the hand is read at 0.7 and at 0.5. No measurement was found of a wet, glazed mug: that is a printed
  pad's to try. What the pattern does to water is not reckoned.
- Between the pads is bare print, read at 0.25.
- Over it goes a work glove, knitted in one of nylon and elastane and dipped in blue nitrile: 26 g, cut and hung as
  the robot's clothes are ([clothes](clothes.md)). No sheet was found to tell such a glove's friction and what
  bending it asks: the holds below are the bare pads'. Under it the pads' blocks do nothing.

## As solids

312 parts, 614 g: steel 303, print 170 (solid), servos 124, soft 9, bronze 6, brass 2. The palm with its heel and its
drives is 375 g, the thumb 91, a finger 33 to 41.

- Every part is one closed body, and none stands in another: the hand laid, each digit folded half shut and to its
  stops, its wheels rolled on tooth by tooth, and the thumb swung by 20, 40 and 60 deg.
- No print hangs, 72 of them, the soft ones with them: each stands on a flat side with no support, and no place in it is
  bridged further than 7 mm. The heel's thumb side is cut along the hinge and square to it, 45 deg to the bed.
- A finger's first phalanx is a tray and a lid. The one before a tip is two cheeks with a floor and a roof, its ears
  inside the tip's fork: with its ears outside, a cheek would hang 16 mm over its bed whichever way it lay.
- The left hand is drawn; the right one is its mirror. `hand_solids.py --step` tells the whole as one STEP file,
  `--prints` a folder of STL files stood as they are printed.

## Steel and print

At a grip of 4 N m, and as the clutches slip at 5.2:

| | bears, MPa | as they slip | may bear |
| --- | --- | --- | --- |
| a tooth's root, 12 teeth, steel | 204 | 265 | 340 |
| an idler's 2 mm pin, a hardened dowel | 500 | 650 | 950 |
| the walls that pin lies in, printed | 24 | 31 | 50 |
| the ears at the middle joint, printed | 30 | 38 | 50 |
| the lids' bosses round the second idlers' pin, printed | 33 | 43 | 50 |
| the thumb's root over its hinge, printed, in the walk | 19 | 25 | 50 |
| the cover the hinge's rod ends in, printed | 30 | 39 | 50 |
| the thumb's foot on its stop, printed | 7 | 10 | 50 |

The lids go first, at 6 N m: after the clutches have slipped, with 15 % to spare. The smallest tooth is good
for some 1.7 million full grips. The pins must be hardened dowels (ISO 8734): of plain steel they would bend.

## How it holds

4 N m, five places a bar 12 mm either way and up to 10 off the palm. Strength: the pull, N, that nine ways out of
the hand and along the bar bear before the bar has moved 10 mm, the least of them; the median. The walk: the
robot's own at 0.69 m/s for 8 s laid on 2 kg, a full mug of 0.65 or a full bottle of 1.55 - its hand feels up to
7 g at a landing -: how many of five stayed. All four hands wear the same pads and the same drives.

| | ear 12 mm | lever 22 | rail 32 | mug 80 | bottle 88 |
| --- | --- | --- | --- | --- | --- |
| a capsule, let turn | 57 N, 5 | 54 N, 0 | 50 N, 0 | 0 N, 0 | 0 N, 0 |
| four stiff fingers, no gear | 167 N, 5 | 79 N, 5 | 84 N, 5 | 0 N, 0 | 0 N, 0 |
| four geared fingers | 150 N, 5 | 125 N, 5 | 101 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, and the thumb | 124 N, 5 | 99 N, 5 | 98 N, 5 | 103 N, 5 | 101 N, 5 |
| capsule, friction 0.5 | 49 N, 0 | 0 N, 0 | 0 N, 0 | 0 N, 0 | 0 N, 0 |
| stiff, friction 0.5 | 139 N, 5 | 70 N, 5 | 64 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, friction 0.5 | 144 N, 5 | 113 N, 5 | 92 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, the thumb, friction 0.5 | 117 N, 5 | 88 N, 5 | 89 N, 5 | 96 N, 5 | 93 N, 5 |

- What the hand kept slipped 3.9 mm at the most on 0.5, a lever; the bottle 2.9, the mug 0.3. The fin's bottle slipped
  9.2 and crept on.
- On a thin bar the thumb takes some of the fingers' strength: it closes past the bar onto the index.
- A human's lengths cost a lever 12 N of 107 beside four fingers alike. Aimed 8 mm off the crease a folded finger
  makes, in place of 2, the hand bears 135 at the place it aims at.
- An earlier model told a mug's and a bottle's hold falsely: the thumb, a post on a hinge, stood with its root in
  the palm's box, and the two pressed each other with 279 000 N; so held, as in a vice, it kept what the grip did
  not. The suite holds that a hand presses nowhere on itself.

## On the robot

`gynoid_mesomorph_medium_hands` is the robot's own build with a hand on each arm: 33.8 kg, 1.27 more than with the
two empty shells.

- The robot's law holds a hand as the lumps it weighs, and its gripper still. In the robot's world the hands are
  there whole, each a tree of its own welded to the forearm: the law reads the world's joints by their order, so
  fingers in the arm would shift them. The world steps at 0.5 ms, as the pads ask; the stock's stays at 1 ms and
  is what it was to the letter.
- Held out (`World.hands.offered`), the hand opens and the thumb swings to where it stands against the fingers;
  given a thing then (`given`: someone holds it in till the hand has closed), the robot walks off with it
  (`tools/sim/given.py`): on friction 0.5 a bar of 2 kg moved 0.9 mm in the hand over 5 s.
- Who gives a thing reads where it lies off the world's state, never off the poses MuJoCo works out of it: a
  step's first half writes those on a thread beside the pass (`machine/world/steps.py`). With that thread late, a
  thing just given still read 20 m off, where it had waited, and was thrown with 16 kN: 14 of 14 such givings
  crowded on two cores, 0 of 213 others. Read off the state: 0 of 170, and a run the same to the bit, crowded or
  alone.
- A bottle of 1.5 l lies 320 mm across the hand: at the side of the leg the thigh stands where it is held in, and
  it is lost. So the build's text has a gait of its own, `carry`, the elbows at a right angle and the arms still:
  on friction 0.5 a mug moved 0.7 mm over 5 s and a bottle 2.0, where the fin's hand let them 3.4 and 5.9.
- No joint turns the forearm: what lies in the hand lies across, 18 deg off level, and a mug stands upright only
  with the arm 72 deg out.

## Not shown yet

- Not drawn: the hand's own small board - 6 V and the servos' bus -, the leads' way, what fastens the spigot in the
  forearm's tube. On the robot's pictures the hands stand still in their gloves, whatever they hold.
- The prints' strength is reckoned by hand at the places above, not by finite elements; the wheels' hardness is
  the least such steel has, not read off a bought one.
- The thumb's pad meets the index's and the middle finger's askew, some 60 deg: it pinches with their edges.
- What is held is round and straight, the palm flat. The robot reaches for nothing yet: a thing is given it.
