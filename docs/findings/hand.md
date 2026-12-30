# The hand: a finger of three joints on one drive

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
- The teeth's roots bear 144 MPa of 500 at a grip of 6 N m, the idlers' pins 244 of 650. The hand bears
  16 N m; its drive gives three times that, so its torque is to be held.

## How it holds

6 N m, five places a bar 12 mm either way. Strength: the pull, N, of fourteen ways, that moves the bar
2 mm the easiest; the median. The walk: the robot's own at 0.69 m/s laid on 2 kg, or a mug of 0.65 -
its hand feels up to 7 g at a landing -: how many of five stayed.

| | ear 12 mm | lever 22 | rail 32 | mug 80 |
| --- | --- | --- | --- | --- |
| today's capsule, let turn | 67 N, 5 | 65 N, 3 | 57 N, 0 | 0 N, 0 |
| four stiff fingers, no gear | 90 N, 5 | 153 N, 5 | 125 N, 5 | 38 N, 0 |
| four geared fingers | 130 N, 5 | 155 N, 5 | 133 N, 5 | 32 N, 4 |
| capsule, friction 0.7 | 40 N, 2 | 30 N, 0 | 20 N, 0 | 0 N, 0 |
| stiff, friction 0.7 | 50 N, 5 | 130 N, 5 | 96 N, 5 | 0 N, 0 |
| geared, friction 0.7 | 125 N, 5 | 137 N, 5 | 87 N, 5 | 0 N, 0 |

- Much of the gain over the capsule is the shape: four fingers a hand wide. The chain's own is a thin bar,
  held by the finger's shape where the stiff ones hold by friction: 125 N to 50 on something smooth.
- A stiff hand made for one size beats it there: curled 70 and 45 deg it bore 243 N at 22 mm - and lost
  every mug.
- A mug wants 10 N m: then all five stay through the walk, for both. At friction 0.7 no hand here keeps
  it: nothing stands against the fingers. A thumb would.

## Not shown yet

The bar is round and straight, the hand's palm flat; the fingers share the drive's torque evenly, by
whatever divides it; the hand's own turning in the walk is left out, its acceleration alone laid on. The
robot's own model still has the capsule.
