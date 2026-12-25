# Findings: the robot on the floor

Sat down onto the floor from a stand, scooted there by its twist, and lain on
it, in the simulated world (`lisp/humanoid/motion.lisp`'s `scoot_floor` and
`lie_floor`, `machine.moves.scoot`; test_floor). Lying down and the bed:
[lie](lie.md).

## Sitting down, and the scoot

- The crawl take as the robot's scoot: `scoot_floor` sat, then S held - the
  twist's move (`machine.moves.scoot`), sat on the fists, the heels stroking the
  robot, the elbows locked at their stop and the trunk up off the fists over a
  stroke back: 28.7 widths off, travel -1.06 where -7.03, back 37.5 where 68.8,
  knees 130 where 126, hips back 0.50 where 0.78 (straight elbows buckled and
  the robot spun; held at the lean, the locked arms braked the robot to -0.06).
  The robot's clocked strokes before the move, 35.3 off, stalled on fists that
  never bore.
- `scoot_floor` sits from every start: 25 of 25, 19 before (5 over backward, 1
  lain; on the tree before the stack's own products 19 too). Two causes, each
  measured alone. The tip lets the support's polygon go over its blend, and the
  law asked a catch step of a robot tipping on purpose: a leg folded in a full
  squat has no room to swing, its sole pushed the pelvis up from 0.22 to 0.34 m
  and the trunk went over backward, or did not, by the step's touch-down. The step
  now ends as the text lets the polygon go (`latent.HELD_TO`), and without it the
  tip went over backward from 25 of 25: the arms, begun back in the tip, met the
  floor 8 cm behind the shoulders at 0.9 m/s and the shoulders ran on past them.
  Told back in the squat, the fists land 21 cm behind the shoulders. S then goes
  -0.53 to -0.64 m in 8 s, W 0.83 to 0.96 (-0.24 to -0.55 and 0.68 to 0.85). Of
  the 77 scenarios 70 play as before to the bit; the seven let a polygon go: the
  lie on the floor 9 of 9 as before, its pelvis's jerk 698 to 400, the crawl
  back on its seat with no fall from 13 starts where 6 fell.

## Lying there

- At its rest the robot lies limp, its seat 0.01-0.13 m off the floor: past its
  latch's reach (0.07 m) in 6 of 50 starts, and a walk told there was refused as
  a rise its legs are too short for. The rest itself takes the twist now
  (`joints.scooted`): 0 of 25 refused, none fallen.
- From its back the scoot got nowhere: the pelvis hung 0.2 m up between fists
  and heels and went 3 cm in 5 s. The robot sits up first now (`floor-sit`,
  `host/lisp/humanoid/suite/floor_sit.lisp`), 5.5 s: its elbows dig in beside
  its waist, its trunk comes up on them, its legs swing down and out and carry
  it up onto its hands, and its heels draw in. Then it scoots, 0.37 m in 5 s.
- The swing of the legs is what lifts it. With its knees held bent its elbows,
  their 27 N m, stood at 85 deg under the trunk for good, its feet in the air;
  the belly alone, the spine bent 62 deg, stood there too.
- Of 20 starts pushed up to 8 N each way all the while, 3 fell as they stooped
  to lie down, 17 sat up, and 16 of those scooted on; the last hung on its hands
  and feet. Told to stand as it sits up it rises from there.
