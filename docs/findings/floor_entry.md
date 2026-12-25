# Findings: down onto the floor, folded, its head last

Told to lie down on the floor (`lie_floor`, motion.lisp) the robot stoops by its
law to the crouch its rise stands up from, and a move whose phases end by what
the robot senses takes it down from there (`floor-entry`,
`host/lisp/humanoid/suite/floor_entry.lisp`, `machine.moves.sensed`).

## What it did before

Squatted, tipped back and let go limp, the robot's head met the floor at 3.7 m/s
from every stand: a fall from 0.7 m. From eleven ways of coming to a stand - at
rest, out of a walk, a turn, a spin, a step back or aside - it lay down from
seven and fell over in its squat from four.

## Down over its heels

- Tipped back from a squat with its trunk straight, its seat falls the last 18
  cm and lands at 8.3 times the robot's weight. With its spine folded as far as
  it goes, 82 deg, and its arms held out ahead, its centre of mass stays over
  its heels till its seat is 6 to 10 cm over the floor: it lands at 2.6 to 3.5
  times the weight.
- The ankles hold the capture point over the soles through the squat and the
  fold, then open and let the seat down.

## Back over its hands

- The seat landed, the robot rolls on back over it. With the arms begun back
  once it sat still, that never came from 4 starts of 11 under a steady 4 N
  aside: the robot went over with its arms ahead and met the floor with its back
  at 11 times its weight, its head at 6. Begun as the trunk comes up past 26 deg,
  the seat just landing, the hands are behind it in time: none of 33 since.
- The hips open till the hands bear, the elbows bend and take the trunk down
  onto them, and the back comes down as they slide out and the legs stretch, one
  after the other. The head bears nothing at all, and goes 0.55 to 0.79 m/s at
  most within 0.3 m of the floor.
- One hand first, the other arm ahead as its counterweight, is how a person does
  it; it sat still so by itself, but under 4 N aside it fell from 4 starts of
  12.

## The soles abreast

A walk's stop leaves one sole up to 7 cm ahead of the other, and the robot leant
25 deg aside in its squat from there. So the robot treads on the spot till they
are abreast within 1.5 cm first, and stands still (`machine.way.kept`).

## The floor it takes

0.63 m ahead, where its hands reach, 1.24 behind and 0.57 to each side. Beside
the chair a hand came down on the seat and threw it. The robot turns to where
that much floor is free of what stands up off it (`cocoon.lies`), goes up to 1.2
m on ahead to find it, and is refused by name where there is none; about half the
places it can stand in the lodge have one, the middle of the room.

Held to the heading it had turned onto, 6 deg off its soles', the robot turned on
them as it stooped: that heading is let go first.

## Checks

- Told in the midst of eleven motions it lies down from 11 of 11, 23 of 23 with
  a steady 4 N aside, 7.7 s from a stand and 11 to 15 where it stops, treads and
  stands still first; no joint past 580 deg/s. One of the pushed landed its seat
  at 7.9 times its weight.
- Risen from there it stands at the first try in 7.9 s, 11 of 11.
- The C as the python, bit for bit.
- At rest the robot goes limp in 0.1 s. Over 0.8, its law lifted both legs and
  dropped them.
