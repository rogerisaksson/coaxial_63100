# Findings: the room on the robot's shield

Room-box protection in the dual-domain kernel ([kernel.md](kernel.md),
[protocol](../todo/protocol.md), host/lisp/humanoid/kernel/).

## Early elbow-only experiment

The robot's things (the map's boxes, read at the text's 120 Hz) against the
arms' capsules through the elbows alone (the text's limb synergy the robot has),
each box's patches by the text's affordance kernels, open by the approach window
where scheduled or felt: tried and undone. At the doorway's jambs (test_errands'
measure, deterministic) the robot's arm struck at 95.5 N with the shield and
94.0 without on the left, 240 and 208 on the right; the shoulder yielded -0.31
rad with the shield where -0.53 without on the left (the test's -0.40), -0.75
where -0.56 on the right: the elbow spared no strike and halved a yield.

- The robot's legs held off the room through the hips (the self-collision
  barriers' DOFs): walking into the wall at +0.2 mm the knee was held 466 passes
  31 mm into the wall and the robot fell at 7.13 s where the base meets the
  wall. The arms alone, the robot meets the wall.
- A synergy's trunk joint moved for an arm (the yaw of the robot's waist): the
  Sit To Stand take's replay (falling on the base at 7.12 s) fell at 9.23; the
  robot's own side's, 6.19; the arms alone, 5.83 - the forearms held 6 mm off
  the chair's back behind the robot 19 passes.
- The shield's cost a law pass on the lodge: 2.2 ms with bounding spheres (a 3 m
  wall's reaches every capsule: 73 pairs) and 40 golden steps on none; 0.54 ms
  with the box's distance to the capsule's middle (0 pairs walking the lodge),
  21 steps (a thousandth of the skin), the boxes laid once a refresh, the
  kernels as a matrix. test_errands ran past the 300 s wall on the first.
- A capsule's axis against a box by golden section: 24 random pairs within
  2.1e-5 m of a 20 001-point walk, the bracket's share of the segment.

## 22-capsule C schema and ankle-null QP

In C (`wbc_schema.c`, `wbc_schema_geom.c`, `wbc_schema_qp.c`,
`machine.law.room`), all 18 body capsules (with `hand-carpal` spanning
`wrist -> gripper` across the 1.39 rad rest finger curl, 75 mm off a
straight-hand rigid guess) and 4 spliced payload slots (+28 mm margin) sit on
64-byte aligned arrays posed in the things' frame (`inekf` under stereo eyes,
`furniture.where` on stand-in props, eliminating unanchored bed-roll drift),
foliated across the text's 3 SDF slabs `[0, 0.26], [0.26, 0.98], [0.98, 1.92]` m.

- Exact piecewise-analytic `wbc_schema_cap_box` matches a 20 001-point walk
  within 5.4e-10 m (`C == Python` 2.2e-16); a warm C pass takes 179 us active
  and 94 us idle across 50 boxes.
- Permeability gates affordance fixtures over the 160 mm approach window, opens
  hinged doors on forward walk, and drops a box's barrier only when live
  capsule tactile force along the box's outward normal reaches 9.5 N within
  28 mm (`2 * floor_room`), preventing medial hip brushes from disabling room
  protection while preserving doorway jamb yield.
- The Khatib dynamically-consistent contact projector and Householder
  ankle-null QP on the text's 7-DOF limb-retraction synergy (`spine_roll`,
  `spine`, `waist`, `shoulder_roll`, `elbow`; 9 with `neck`, `head`) matches
  Python to `< 1e-11` across double stance, single stance, and flight with
  0.0 N m and 0.0 rad/s^2 on all 4 ankles, spilling saturated trunk/shoulder
  shortfall past 0.92 into the centroidal balance bus (`+1.50 m/s^2`).
- Swinging the left arm into the lodge table corner `(0.90, 0.74, -0.45)` in a
  walk strikes 354 contacts at 148.8 N (-5.0 mm geom) unshielded and stops
  short with 0 contacts, +13.9 mm geom clearance (+13.9 mm room), and 0.0 N m
  to the ankles shielded; doorway jambs still yield (-1.70 right, -0.72 left,
  <= 10.1 N m) and pass.
- Each torque is boxed by the step's own bounds (`shrunk.box`): the drive's
  clamp as derated, within the back-EMF. Told the back-EMF alone, 300 N m an
  elbow, a row no drive could meet asked the elbow 280 N m as the robot came
  through a door; the elbow turned at 11 rad/s into the post, 480 N, and drives
  held the arm by 13 to 30 N m at 4 of 26 headings. Boxed so, 14 of 14 headings
  pass and the arm is held by 8.8 N m at the most.
