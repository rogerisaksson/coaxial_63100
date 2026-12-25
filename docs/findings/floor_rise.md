# Findings: up off the floor over its front

Told to rise from the floor (`rise_floor`, motion.lisp), or an errand while it
lies there, the robot turns onto its front, comes up on its knees and hands,
rocks back onto its soles and is stood up by its law (`floor-exit`,
`host/lisp/humanoid/suite/floor_exit.lisp`, a move whose phases end by what the
robot senses, `machine.moves.sensed`). Measured from 30 lies: limp on its back,
its front, its sides and between, its limbs at random.

## Why over its front

- From its back between hands and heels the robot does not come over its feet:
  its centre of mass stands 0.28 m behind its heels, its ankles at their stop
  hold its toes 40 deg up, and the arms, 0.6 m, leave the floor 29 deg before
  the robot is over them, 1.2 m/s short.
- Over its front each pose on the way stands by itself: knees and hands, knees
  drawn in, toes and hands, the squat on flat soles.

## The turn

- The far arm goes over the head before the push. At its side that arm lay under
  the robot, bore 0.6 of it, and no push turned it over: its chest stayed 61-73
  deg up of 90. Out of the way, 7 of 8 lies turned at the first try.
- The near foot presses down, its knee bent. Stretched, the leg slid the robot
  27 cm along the floor.
- What the robot begins from does not matter: it draws both knees up first, its
  near side the one on top. Not over at the end of a push, it tries by the other
  side; back on its back on the way, it begins anew.
- On its front with its arms down its sides it folds them back and presses
  itself up. Swung over its head they pass under it: they rolled it onto its
  side, and it folded up there.
- Let go limp a few degrees off that lie, the robot came to rest leant 34 deg
  past its side, its lower arm behind it, in 21 lies of 24. That arm, told over
  the head, passed under the robot as its knees came up, caught between its
  thigh and the floor, and crept on for 5 s till the robot rolled over the other
  way: 16.5 s to stand at the median, 20 of 24 over 12, the arm snapping free at
  over 400 deg/s in 15. Leant 25 deg past its side, that arm behind it, it folds
  its arms back where they are now, as from flat on its front: 8.9 s, none over
  9.2, none snapping. Before the robot the arm goes over its head as ever: folded
  back it lay under it, 13.1 s from its side where 9.3.
- Pressed up while it still rocked, one arm took the robot's weight and the
  other pushed it over; on hands 12 deg and knees 12 deg apart it leant 25 deg
  to the arm that gave. Now the robot lies still first, its hands 30 deg out and
  its knees 24 apart. Of 48 lies at random 1 takes over 12 s where 8 did, of 60
  more 4 where 6.
- Each phase says how the robot has to lie for it ([onward](onward.md)): 48 of
  48 at random and 59 of 60 more are risen from, where a leg turned 173 deg out
  had been the end of it. The one left has a hip folded 234 deg: the robot's
  hips have no stops in its text, and its thighs pass through its trunk.
- Sat, it folds its arms and lies back, its knees drawn up. With the hips opened
  at once the robot bridged 0.34 m up and fell on its back.

## Among the room's things

Where it lay down the robot has room to lie, not to roll and reach: the lodge's
stool, its wall and its bed are near. Told to stand up to 3 s into a scoot, each
joint knocked at random, 85 of 100 stood within 14 s, 10 took 15 to 35 s and 5
fell or never came up; one runner's bits left a start lying after 22 s in each
of 77 runs. Then 94, 3 (22 s at most) and 3; now that a scoot begins by sitting
up ([floor](floor.md)) 98 within 14 s, 9.0 s in the mean, 1 in 27 s, and 1
fallen.

- The near side was chosen as the move began. The trunk's twist, let go, then
  turned the robot onto that side, its arm under it, and it pushed from below.
  The side on top is near whenever the robot lies on its side.
- The push carries the robot over by the swing it gives. Stopped on its side it
  has none: its chest came 15 deg past the plumb and no farther, its legs
  stretched and it lay there as a log, and began anew for good, 8 tries in 40 s.
  A person turns over from there without a swing, and so does the robot now: the
  near foot and hand set out on the floor ahead of it, then the knee and the
  elbow fold and pull it over them. 4 of the 6 longest starts, 15 to 33 s, came
  up at the first try, 11 to 13 s; done each time, not only where the plain way
  stops, it cost 2.4 s a rise.
- On that runner it rolled toward the wall 0.9 m from its head, where it leant 9
  deg, and its upper arm came down on that. The side with more room is the one
  it rolls toward now (`machine.way.sides`), and only with room on both the one
  it leans to.
- An arm held fast under the robot or by the bed crept after its goal for 14 s
  before the phase was over. A joint blocked at all its drive's torque is as far
  as it goes.
- Left: the bed's edge behind it stops its pelvis as it rocks back onto its
  soles, 3 of 100; it falls back and gets up anew.

## Onto its soles

- The hands push the robot back till its capture point comes within 6 cm of its
  soles' middle. Pushed on, it sat down backward.
- The ankles hold that point 3 cm behind the middle while the knees open; the
  hips and the spine go along the poses that balance. Held 2 cm ahead of it, the
  robot's law sent the point on past 0.11 m as it took over, and the robot
  stepped, in 12 rises of 48 with a light hand on it (up to 4 N). Held behind it
  the point comes 0.09 m ahead at most, and none of 48 steps.
- The robot's law takes over with the pelvis 0.45 m up, flat on the soles: 0
  steps. Taken on to 0.69 m by its ankles the robot stood on its toes, its heels
  33 deg up, its centre of pressure at their edge, and stepped back 1-4 times.
- The rise's text says that the soles alone bear the robot before its law takes
  over. Told as it lay, its legs' springs were melted, and it sank from 0.69 m
  at 0.5 m/s. A latch there read one foot 1 cm up as a leg lifted and held the
  legs' modes where they were.
- Pushed aside by 5 N all the way, 12 of 12 stand; by 8 N, 3 of 6. Turning the
  hips against the robot's lean or its capture point aside, and one side waiting
  for the other, helped nothing measured.

## Up by itself

- Fallen, the robot lay 3 s and its world was laid anew, the robot standing at
  the middle of it. The robot gets up where it fell now
  (`machine.process.fallen`): its drives let go for those 3 s, then every state
  of its law laid anew as it lies, and its rise said. Knocked over at rest it
  stands 8.7 s later, 0.6 m from where it fell; over from a walk, an arm under
  it, 15 s.
- The errand it fell on goes on once it stands. Three falls running, each
  within 10 s of the rise before, and its world is laid anew as before. The
  page's robot does so; a test's session has to ask for it (`gets_up`), and its
  falls count.
- Risen, the robot was judged by nothing: all of it had been told to bear it,
  and knocked over again it lay there no fall. Once it is up and its soles alone
  are told, they alone may be (`machine.world.referee`): no move played, its
  pelvis over its knees' height, none of it on the ground. By the last alone a
  bounce of a millimetre as it lay was taken for up, and its back on the floor
  again for a fall, 2 of 100.

## The wear read into the limbs' weight

- Two lies of 30 fell on their knees whatever the gains: one hip lagged 21 deg,
  its drive at 134 N m a radian for 1141.
- The robot's wear had said so. A window as it rolled over read a hip that gives
  8.5 times its torque an amp, a viscous friction of -45 N m s, and told the
  drive a ninth of its stiffness from then on.
- One foot's edge bore 223 N on the other shank then. The rows of a limb that
  touches another are left out (`campaign.self_hit`), but a box was tested as a
  rod as thin as its thinnest side: 6 cm for a foot 9 wide. A box is tested
  whole now, filled with capsules side by side (`momentum.robot_capsules`).
- Still one lie of 42 was not risen from, and Linux's bits lost another: four
  drives trimmed in each. The wear is read upright alone now, its pelvis no more
  than 60 deg off the plumb (`worker.LEANS_COS`), as its bands were measured: 42
  of 42 stand, no drive trimmed and no step taken.

## Checks

- 30 of 30 lies stand, 7.3-14.6 s after the say, none with a step to catch
  itself; 28 of 30 before the wear was put right. Off the floor's mattress and
  from its seat too. Of 106 more, drawn anew and dropped limp from just over the
  floor, 106 stand, 7.0-21.7 s, 9.2 at the median.
- Told to sit on a chair as it lies on the floor, the robot rises, looks for the
  chair, walks there and sits, 35 s after the say; told to walk, it rises and
  walks.
- The C as the python, the chair's moves bit for bit as before, 16 000 passes.
- Left: an arm pinned under the robot snaps through at 921 deg/s as it comes
  free in 1 lie of 30, at 425-482 in 4.
