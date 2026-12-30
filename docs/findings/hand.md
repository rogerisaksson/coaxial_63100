# The hand: four fingers of stock gears, a micro servo and a slip clutch each, and a thumb

`machine/body/hand_form.py` has its sizes, `tools/render/hand_solids.py` its parts as CAD solids,
`machine/body/hand.py` its physics, `tools/sim/finger.py` what it bears, `tools/sim/grips.py` how it holds. A
build of the robot wears it (`machine/world/hands.py`). `tests/test_finger.py`, `tests/test_hand_solids.py` and
`tests/test_hands.py` keep all of it. The thought is a film's (Mishima and Ozawa, a finger with gears in series,
IROS 2014); the train, its sizes and its shape are this tree's own.

## What stood

The robot's hand is a ball of 30 mm and one capsule of 14 mm on one joint, and that joint is held at 80 deg: it
grips nothing. A first hand of one large motor and springs weighed 765 g an arm, 457 of it on the forearm. This
one weighs 508 g, all of it in the hand.

## The finger

- One chain of gears runs from a hub on the knuckle's axis to a wheel fixed in the fingertip: 40, 24 and 16
  teeth of module 0.5 mm, three idlers of 16 and three of 12 between them. All are stock steel wheels, 14 a
  finger with the drive's and of four sizes only.
- The joints' torques stand as 1 : 0.6 : 0.4 whatever stops a phalanx, so the others close on round what is
  held: no sensor, no second drive. With a middle wheel of 20 teeth a smooth full bottle was lost at every place
  it was laid, with 24 at none.
- The wheels give the lengths: 40 and 28 mm, a tip of 19.5. The knuckle turns to 110 deg, the others to 105
  and 75.
- Two bands of soft urethane over the outer joints' backs pull them straight, 0.12 and 0.06 N m/rad: the middle
  joint's the stiffer, so the tip curls after the knuckle has pressed. The servo turns the finger open again.

## The drive

- A finger has its own micro servo in the palm: 23 x 12 x 27.5 mm, 20.6 g, 0.44 N m at stall, on a serial bus
  that tells its place and its load. Two stages of stock wheels, 16-16-40 twice, make 6.25 : 1. To grip it gives
  0.19 N m; to hold, the wheels' friction with it, 0.136 of the 0.147 it is rated to give for good. A finger
  shuts in 1.9 s.
- On the second stage's shaft sits a slip clutch: the big wheel between two bronze rings, a plate on two flats, a
  disc spring of 16 x 8.2 x 0.6 mm, a snap ring. Pressed with 392 N it slips at 0.56 N m, 1.3 times what the
  grip asks. The servo can turn it round, and at its stall it would break the finger.
- In the robot's walk the clutch keeps the teeth's load at 1.3 times the grip's. With the drive stiff on the
  chain the same walk struck them 3.0 to 3.6 times.
- How hard the clutch presses is set by shims under the snap ring, and its slip is to be measured on each: with
  a friction of 0.15 in place of the 0.10 it is reckoned with, it slips at 7.8 N m, past what the lids bear.

## Palm and thumb

- Two fingers share a bay, their servos one over the other, their stages at either side. The palm is 80 mm wide
  and 27.9 thick. Each lane is a box and a lid, held together by four M3 rods; the servos' lugs are clamped
  between the two with no screw.
- The thumb is a fin on the palm's heel, turned by no drive: 14 mm from the wrist, 65 high, 28 wide, 14 thick,
  leaning 10 deg to the fingers. Without one nothing stands against the fingers, and what is wide goes.
- What is wide is pinched between the fingertips and the thumb, not wrapped: its hold is friction.
- The wrist ends in a spigot of 25.8 mm for the forearm's 30 x 2 tube.

## The pads

- What meets the held wears a pad of soft urethane, 3 mm on the fingers and the palm, 4 on the thumb, printed
  with a little infill so that it sinks in, a handlebar grip's blocks on its face. A pad is slid on its rails
  from the side.
- A pad's stiffness is reckoned from what is sold: a 60 Shore A filament's modulus solid is 3.5 MPa - a 70A's
  1.7 MPa at 20 %, by its maker's sheet, by the two's stresses at 100 %, 1.5 and 3.6. A printed 82A reads 86
  Shore A solid and 44 at a tenth of infill. So a 60A at a fifth is 0.88 MPa, 24 Shore A: a mountain bike
  grip's rubber is 15 to 25.
- Friction: a soft urethane film at rest on dry steel is told as 0.8 to 1.5; a printed 82A sliding on steel
  0.5. So the hand is read at 0.7 and at 0.5. No measurement was found of a wet, glazed mug: that is a printed
  pad's to try. What the pattern does to water is not reckoned.
- Between the pads is bare print, read at 0.25. The holds are the same with it as rough as the pads: they lie on
  the pads.

## As solids

242 parts, 508 g: steel 250, print 163 (solid), servos 82, soft 9, bronze 4. The palm with its drives and its
thumb is 359 g, a finger 37.

- Every part is one closed body, and none stands in another: the hand laid, and a finger of either kind of lane
  folded by 55-40-20, 110-25-15 and 80-105-75 deg, its wheels rolled on tooth by tooth.
- No print hangs, 58 of 18 kinds, the soft ones with them: each stands on a flat side with no support, its broadest
  overhang 5.1 mm of the 7 a printer bridges. The boxes and lids lie on their side, so what bends the thumb goes
  along the layers.
- The first phalanx is a tray and a lid, the second two cheeks with a floor and a roof, the tip one print with
  its wheel bonded in, the teeth its key. The physics has the solids' weights, middles and inertias.
- `hand_solids.py --step` tells the whole as one STEP file, `--prints` a folder of STL files stood as they are
  printed.

## Steel and print

At a grip of 4 N m, and as the clutches slip at 5.2:

| | bears, MPa | as they slip | may bear |
| --- | --- | --- | --- |
| a tooth's root, 12 teeth, steel | 204 | 265 | 340 |
| an idler's 2 mm pin, a hardened dowel | 500 | 650 | 950 |
| the walls that pin lies in, printed | 24 | 31 | 50 |
| the ears at the middle joint, printed | 30 | 38 | 50 |
| the lids' bosses round the second idlers' pin, printed | 33 | 43 | 50 |
| the thumb's root, printed, in the walk | 7 | 9 | 50 |

The lids go first, at 6 N m: after the clutches have slipped, with 15 % to spare. The smallest tooth is good
for some 1.7 million full grips. The pins must be hardened dowels (ISO 8734): of plain steel they would bend.

## How it holds

4 N m, five places a bar 12 mm either way and up to 10 off the palm. Strength: the pull, N, that nine ways out of
the hand and along the bar bear before the bar has moved 10 mm, the least of them; the median. The walk: the
robot's own at 0.69 m/s for 8 s laid on 2 kg, a full mug of 0.65 or a full bottle of 1.55 - its hand feels up to
7 g at a landing -: how many of five stayed. All four hands wear the same pads and the same drive.

| | ear 12 mm | lever 22 | rail 32 | mug 80 | bottle 88 |
| --- | --- | --- | --- | --- | --- |
| a capsule, let turn | 54 N, 5 | 53 N, 0 | 48 N, 0 | 0 N, 0 | 0 N, 0 |
| four stiff fingers, no gear | 112 N, 5 | 135 N, 5 | 80 N, 5 | 0 N, 0 | 0 N, 0 |
| four geared fingers | 164 N, 5 | 126 N, 5 | 99 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, and the thumb | 164 N, 5 | 126 N, 5 | 99 N, 5 | 101 N, 5 | 98 N, 5 |
| capsule, friction 0.5 | 47 N, 0 | 0 N, 0 | 0 N, 0 | 0 N, 0 | 0 N, 0 |
| stiff, friction 0.5 | 98 N, 5 | 116 N, 5 | 56 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, friction 0.5 | 151 N, 5 | 108 N, 5 | 74 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, the thumb, friction 0.5 | 151 N, 5 | 108 N, 5 | 74 N, 5 | 90 N, 5 | 90 N, 5 |

- What the thumb kept slipped 9.2 mm at the most, the bottle; the bars 2.4.
- A full bottle on friction 0.5, the arm hanging, creeps along its own length, 0.7 mm a second of walk, and does
  not stop: at a landing it asks 106 N and both sides' friction is some 70. At 0.7 it settles and stays, 20 s of
  walk read; so it does at 0.5 carried with the elbows bent (below).
- An earlier model told a mug's and a bottle's hold falsely: the thumb, a post on a hinge, stood with its root in
  the palm's box, and the two pressed each other with 279 000 N; so held, as in a vice, it kept what the grip did
  not. Now the thumb is the palm's own, and the suite holds that a hand presses nowhere on itself.

## On the robot

`gynoid_mesomorph_medium_hands` is the robot's own build with a hand on each arm: 33.6 kg, 1.02 more than with the
two empty shells.

- The robot's law holds a hand as the lump it weighs, and its gripper still. In the robot's world the hands are
  there whole, each a tree of its own welded to the forearm: the law reads the world's joints by their order, so
  fingers in the arm would shift them. The world steps at 0.5 ms, as the pads ask; the stock's stays at 1 ms and
  is what it was to the letter.
- Given a thing as it stands (`World.hands.given`: someone holds it in till the hand has closed), the robot walks
  off with it (`tools/sim/given.py`): on friction 0.5 a bar of 2 kg moved 0.3 mm in the hand over 5 s.
- Who gives a thing reads where it lies off the world's state, never off the poses MuJoCo works out of it: a
  step's first half writes those on a thread beside the pass (`machine/world/steps.py`). With that thread late, a
  thing just given still read 20 m off, where it had waited, and was thrown with 16 kN: 14 of 14 such givings
  crowded on two cores, 0 of 213 others. Read off the state: 0 of 170, and a run the same to the bit, crowded or
  alone.
- A bottle of 1.5 l lies 320 mm across the hand: at the side of the leg the thigh stands where it is held in, and
  it is lost. So the build's text has a gait of its own, `carry`, the elbows at a right angle and the arms still:
  on friction 0.5 a mug moved 3.4 mm over 5 s, and a bottle 5.9 at first and no more in 15 s and 9.6 m.
- No joint turns the forearm: what lies in the hand lies across, 18 deg off level, and a mug stands upright only
  with the arm 72 deg out.

## Not shown yet

- Not drawn: the hand's own small board - 6 V and the servos' bus -, the leads' way, what fastens the spigot in the
  forearm's tube, skins over the palm's side of the joints, the hand on the robot's pictures.
- The prints' strength is reckoned by hand at the places above, not by finite elements; the wheels' hardness is
  the least such steel has, not read off a bought one.
- What is held is round and straight, the palm flat. The robot reaches for nothing yet: a thing is given it.
