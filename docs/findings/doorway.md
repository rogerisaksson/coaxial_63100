# Findings: the robot's arms at a doorway

Walked into either post of the lodge's doorway (0.3 to 1.2 m across, at z 3.5) so
that an arm strikes it, and sent out through it by its errand, in the simulated
world (`machine.way.caught`; test_errands).

## An arm caught round a post

- Every joint of the robot's arm turns about the same axis, across the robot: the
  shoulder and the elbow, the wrist and the fingers fixed. The arm yields fore and
  aft at 8 N m and nothing in it gives sideways. A hand outside the post with the
  upper arm inside is a hook: the hand stood still within 2 cm for 0.5 s as the
  robot walked on, the post pushed it out at 250 N and the upper arm in at 220,
  and the robot was thrown back at up to 2.5 m/s and stood, or came loose.
- Aimed at the right post (heading 0.148 rad), 121 starts each: past it within
  7.5 s 111 on the tree before the stack's own products, 107 on it. What tells the
  caught arm is the pinch, the hand pushed out and the upper arm in at once, not
  the force: over 61 starts the 36 that never felt one all passed, on up to 120 N
  on the upper arm alone; the 25 that did were all thrown back, 8 of them left
  short of the door.
- Felt so (`caught.pinched`, over 50 ms), the robot stops, backs off by as far as
  its hand hangs behind it and its toes' reach, stands 0.12 m aside of the line it
  was caught on and goes on as it was told, its key or its errand: past the post
  41 of 41 starts, 17 of them caught, none twice, none fallen, in 9.1 s at the
  median and 21.6 at most; the left post 41 of 41 and none caught. Backed off by
  its fist's width alone its toes struck the post on the way aside. Told a point
  something holds it off, it goes on from where it comes no nearer: one start in
  31 trod against the pane beside the post for good.
- Walked at the post with its trunk it stops and waits, as before.
- An arm that rolls out at the shoulder would yield sideways: built on
  `feat/shoulder-abduction`, where the law holds the roll at its rest until a text
  asks it.

## The line through

- Said to go out from 36 spots and headings of the lodge, the robot is out 36 of
  36, none fallen, 18.7 s at the median. The line planned is 1 cm off the
  opening's middle; the robot crosses the sill 3.4 cm off it at the median, 8.7 at
  most, 11 of 36 over 5 cm, and an arm brushes a post in 9 (31-112 N), none
  caught.
