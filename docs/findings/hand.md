# The hand: fingers of three joints on one drive, and a thumb

`machine/body/hand.py` has the mechanism and its sizes, `tools/sim/finger.py` what it bears, `tools/sim/grips.py`
how it holds; `tests/test_finger.py` keeps them. A build of the robot wears it (`machine/world/hands.py`,
`tests/test_hands.py`). The thought is a film's (Mishima and Ozawa, a finger with gears in
series, IROS 2014); the train, its sizes and its shape are this tree's own.

## What stood

The robot's hand is a ball of 30 mm and one capsule of 14 mm on one joint, and that joint is held at
80 deg: it grips nothing. The drive gives 51.3 N m at the knuckle.

## The finger

- One chain of gears runs from a hub on the knuckle's axis to a wheel fixed in the last phalanx: 50, 26
  and 13 teeth of module 0.4 mm, three idlers between each two. The joints' torques stand as 1 : 0.52 :
  0.26 whatever stops a phalanx, so the others close on round what is held: no sensor, no second drive.
- The wheels give the lengths: 39.2 and 23.4 mm, a tip of 15.5; the hub, 20.8 mm over its tips, lies
  flush with the palm.
- The shares were chosen of 108 trains that can be cut, by how far a bar slipped as the robot walked. A
  larger share on the middle joint (0.6 and over) loses the mug: the tip curls before the knuckle has pressed.
- The knuckle turns to 110 deg. Stopped at 95 it stood on its stop with the bar off the palm, and most
  trains held no better than the capsule.
- A spring of 8.6 N m/rad a finger stands between the drive and the chain. The drive's rotor is 0.063 kg m2
  at the knuckle; stiff on the chain, a mug's ear that rattled in the walk struck the teeth with 5.5 times
  the grip's torque, more than they bear; with the spring 1.1.

## The pads

- What meets the held wears a pad of soft urethane, 3 mm on the fingers and the palm, 4 on the thumb,
  printed with a little infill so that it sinks in, a handlebar grip's pattern on its face. A mug presses a
  finger's 0.65 mm, the thumb's 1.4.
- A pad's stiffness is reckoned from what is sold: a 60 Shore A filament's modulus solid is 3.5 MPa - a 70A's
  1.7 MPa at 20 %, by its maker's sheet, by the two's stresses at 100 %, 1.5 and 3.6. A printed 82A reads 86
  Shore A solid and 44 at a tenth of infill. So a 60A at a fifth is 0.88 MPa, 24 Shore A: a mountain bike
  grip's rubber is 15 to 25.
- What they give the hold is friction. The ear, the lever, the rail and a full mug stay through the walk
  down to a friction of 0.15; a full bottle wants 0.4: at 0.3 one of five stayed, at 0.25 none.
- Friction: a soft urethane film at rest on dry steel is told as 0.8 to 1.5; a printed 82A sliding on steel
  0.5. So the hand is read at 0.7 and at 0.5. No measurement was found of a wet, glazed mug, nor of the bare
  print on glaze or steel: that is a printed pad's to try. What the pattern does to water is not reckoned.
- Their softness changes no hold. Skins of 50 and 300 MPa kept mug and bottle as well at the same friction,
  80 of 80, at steps fine enough for them; and with the pads' modulus from 0.5 to 1.5 MPa and their
  stiffness along the face from 0.2 to 0.6 of that into it 112 of 112 stayed through the walk.

## The thumb

- A fin on the palm's heel, turned by no drive: 16 mm from the wrist, 65 mm high, 28 wide, 14 thick,
  leaning 10 deg to the fingers. Without one nothing stands against the fingers, and what is wide goes.
- What is wide is pinched between the fingertips and the thumb, not wrapped: its hold is friction.
- An earlier model of it told a mug's and a bottle's hold falsely: the thumb, a post on a hinge, stood with
  its root in the palm's box, and the two pressed each other with 279 000 N; so held, as in a vice, it kept
  what the grip did not. With that one touch taken out the same hand bore 0 to 23 N for the 108 to 133 told.
  Now the thumb is the palm's own, and the suite holds that a hand presses nowhere on itself.

## Steel and print

The wheels and their pins are steel. The phalanges and the palm are printed, PAHT-CF, with no support and
no overhang. A phalanx is a tray, one wall and the floor, and a lid, the other wall, each flat on the bed: so
the wheels go in too. The palm and its thumb are one profile through the hand's width, printed on its side:
what bends the thumb goes along its layers. The wheels' face is 8.5 mm, and with a wall of 3 mm on either
side it fits a finger of 15. At the middle joint two phalanges' walls lap, half a wall each, on a pin of 4
mm; the last wheel, too small for that, is to be one piece with its journals and a tang into the tip. At a
grip of 6 N m:

| | bears, MPa | may bear |
| --- | --- | --- |
| a tooth's root, steel | 169 | 500 |
| an idler's pin, steel | 208 | 650 |
| the walls that pin lies in, printed | 20 | 50 |
| the lapped walls, printed | 19 | 50 |
| a phalanx's tray, printed | 10 | 50 |
| the thumb's root, printed, in the walk | 11 | 50 |

The walls go first, at 15 N m, or 10 at the tree's margin of 1.5. The drive gives five times that, so
its torque is to be held.

## How it holds

6 N m, five places a bar 12 mm either way and up to 10 off the palm. Strength: the pull, N, that nine ways
out of the hand and along the bar bear before the bar has moved 10 mm, the least of them; the median. The
walk: the robot's own at 0.69 m/s for 8 s laid on 2 kg, a full mug of 0.65 or a full bottle of 1.55 - its
hand feels up to 7 g at a landing -: how many of five stayed. All four hands wear the same pads.

| | ear 12 mm | lever 22 | rail 32 | mug 80 | bottle 88 |
| --- | --- | --- | --- | --- | --- |
| today's capsule, let turn | 65 N, 5 | 62 N, 5 | 54 N, 0 | 0 N, 0 | 0 N, 0 |
| four stiff fingers, no gear | 148 N, 5 | 117 N, 5 | 96 N, 5 | 0 N, 0 | 0 N, 0 |
| four geared fingers | 198 N, 5 | 152 N, 5 | 96 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, and the thumb | 198 N, 5 | 152 N, 5 | 96 N, 5 | 126 N, 5 | 119 N, 5 |
| capsule, friction 0.5 | 58 N, 5 | 0 N, 0 | 0 N, 0 | 0 N, 0 | 0 N, 0 |
| stiff, friction 0.5 | 121 N, 5 | 81 N, 5 | 59 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, friction 0.5 | 184 N, 5 | 121 N, 5 | 70 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, the thumb, friction 0.5 | 184 N, 5 | 121 N, 5 | 71 N, 5 | 111 N, 5 | 102 N, 5 |

- Much of the gain over the capsule on a bar is the shape: four fingers a hand wide. The chain adds a third
  to a half on an ear and a lever.
- What the thumb kept slipped 2.6 mm at the most through the walk.

## On the robot

`gynoid_mesomorph_medium_hands` is the robot's own build with a hand on each forearm. A hand weighs 308 g,
its drive 337 and its board 120: 1.53 kg more than the two empty shells, 34.1 kg for 32.6.

- The robot's law holds a hand as the lump it weighs, and its gripper still. In the robot's world the hands
  are there whole, each a tree of its own welded to the forearm: the law reads the world's joints by their
  order, so fingers in the arm would shift them. The world steps at 0.5 ms, as the pads ask; the stock's
  stays at 1 ms and is what it was to the letter.
- Given a thing as it stands (`World.hands.given`: someone holds it in till the hand has closed), the robot
  walks off with it (`tools/sim/given.py`): a bar of 2 kg and a full mug at the walk, moved 0.3 and 0.1 mm in
  the hand over 4 s.
- Who gives a thing reads where it lies off the world's state, never off the poses MuJoCo works out of it:
  a step's first half writes those on a thread beside the pass (`machine/world/steps.py`). With that thread
  late, a thing just given still read 20 m off, where it had waited, and was thrown with 16 kN: 14 of 14 such
  givings crowded on two cores, 0 of 213 others, and the bar in two of the suite's five runs on a loaded
  bench. Read off the state: 0 of 170, and a run the same to the bit, crowded or alone.
- A bottle of 1.5 l lies 320 mm across the hand: at the side of the leg it is struck by the thigh and lost
  within a step or two. So the build's text has a gait of its own, `carry`, the elbows at a right angle and
  the arms still: 7.55 m in 12 s, the bottle moved 1.9 mm; on friction 0.5 2.1 mm.
- No joint turns the forearm: what lies in the hand lies across, 18 deg off level, and a mug stands upright
  only with the arm 72 deg out.

## Not shown yet

Nothing here is ready to print. Not drawn: the bearings, the covers, the last wheel's tang in the tip,
what divides the drive's torque evenly over four fingers, the pads' pattern and what holds them on, the
hand on the robot's pictures. What is held is round and straight, the palm flat. The robot reaches for
nothing yet: a thing is given it.
