# The hand: fingers of three joints on one drive, and a thumb

`tools/sim/finger.py` has the mechanism, its sizes and strength, `tools/sim/grips.py` how it holds;
`tests/test_finger.py` keeps both. The thought is a film's (Mishima and Ozawa, a finger with gears in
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
  at the knuckle; stiff on the chain, what rattled in the hand struck the teeth with up to 34 times the
  grip's torque, with the spring 1.5 at the most.

## The thumb

- A post on the palm's heel, turned by no drive: 16 mm from the wrist, 65 mm high, 20 thick, leaning 10
  deg to the fingers. Without one nothing stands against the fingers, and what is wide goes.
- Of six places and leans it is the one a mug and a bottle were hardest to pull out by, two neighbours
  within 5 N. At 12 mm from the wrist the fingertips and the thumb alone pinch a mug, and 49 N takes it.
- The thumb bends as its print does. Held rigid, the model wedged a mug between thumb and palm with 600 N
  and more, from a mug that came to the palm at 0.08 m/s.

## Steel and print

The wheels and their pins are steel. The phalanges and the palm with its thumb are printed, PAHT-CF,
lying on their sides, so that what bends them goes along their layers. The wheels' face is 8.5 mm, and
with a printed wall of 3 mm on either side it fits a finger of 15. At the middle joint two phalanges'
walls lap, half a wall each, on a pin of 4 mm; the last wheel, too small for that, is to be one piece
with its journals and a tang into the tip. At a grip of 6 N m:

| | bears, MPa | may bear |
| --- | --- | --- |
| a tooth's root, steel | 169 | 500 |
| an idler's pin, steel | 208 | 650 |
| the walls that pin lies in, printed | 20 | 50 |
| the lapped walls, printed | 19 | 50 |
| a phalanx, printed | 5 | 50 |
| the thumb's root, printed, in the walk | 4 | 50 |

The walls go first, at 15 N m, or 10 at the tree's margin of 1.5. The drive gives five times that, so
its torque is to be held.

## How it holds

6 N m, five places a bar 12 mm either way and up to 10 off the palm. Strength: the pull, N, of nine ways
out of the hand and along the bar, that moves the bar 2 mm the easiest; the median. The walk: the robot's
own at 0.69 m/s laid on 2 kg, a full mug of 0.65 or a full bottle of 1.55 - its hand feels up to 7 g at a
landing -: how many of five stayed.

| | ear 12 mm | lever 22 | rail 32 | mug 80 | bottle 88 |
| --- | --- | --- | --- | --- | --- |
| today's capsule, let turn | 81 N, 5 | 68 N, 1 | 60 N, 0 | 0 N, 0 | 0 N, 0 |
| four stiff fingers, no gear | 96 N, 5 | 153 N, 5 | 126 N, 5 | 30 N, 0 | 0 N, 0 |
| four geared fingers | 126 N, 5 | 156 N, 5 | 131 N, 5 | 29 N, 2 | 0 N, 0 |
| geared, and the thumb | 126 N, 5 | 156 N, 5 | 131 N, 5 | 130 N, 5 | 123 N, 5 |
| capsule, friction 0.7 | 41 N, 4 | 33 N, 1 | 20 N, 0 | 0 N, 0 | 0 N, 0 |
| stiff, friction 0.7 | 54 N, 5 | 130 N, 5 | 96 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, friction 0.7 | 122 N, 5 | 137 N, 5 | 83 N, 5 | 0 N, 0 | 0 N, 0 |
| geared, the thumb, friction 0.7 | 122 N, 5 | 137 N, 5 | 83 N, 5 | 116 N, 5 | 112 N, 5 |

- Much of the gain over the capsule on a bar is the shape: four fingers a hand wide. The chain's own is a
  thin bar, held by the finger's shape where the stiff ones hold by friction: 122 N to 54 on something smooth.
- A stiff hand made for one size beats it there: curled 70 and 45 deg it bore 243 N at 22 mm - and lost
  every mug.
- A mug and a bottle are the thumb's: it touches no bar, and without it a smooth one goes at any place.
  Neither slipped more than 3.3 mm through the walk.

## Not shown yet

Nothing here is ready to print. Not drawn: the bearings, the covers, the last wheel's tang in the tip,
what divides the drive's torque evenly over four fingers. What is held is round and straight, the palm
flat; the hand's own turning in the walk is left out, its acceleration alone laid on. The robot's own
model still has the capsule.
