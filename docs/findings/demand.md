# Findings: demand

Each drive's demand on the robot's loop against the drive's parts - the scenes,
the chair's stunts; the drives themselves in [drives](drives.md).

`tools/sim/demand.py`: each drive's amps, speed and heat on the robot's loop as
run by the page, a share of the parts' limits - the board's amps (48.4 A a U8,
the winding's top), what the drive holds for ever, the gearbox's momentary
torque, the no-load speed at 48 V, a node's span to the ceiling. Worst of the
sides.

| Scene | Drive | Peak, of the amps | Passes past 2/3, % | rms, of what the drive holds | Gearbox | Speed | Heat |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Walk, 51 s | hip | 1.00 | 2.66 | 0.59 | 0.84 | 0.36 | 0.32 |
| | knee | 1.00 | 0.53 | 0.40 | 0.84 | 0.56 | 0.19 |
| | spine | 1.00 | 0.05 | 0.14 | 0.84 | 0.08 | 0.15 |
| | spine roll | 0.77 | 0.02 | 0.07 | 0.65 | 0.12 | 0.14 |
| | hip roll | 0.72 | 0.01 | 0.28 | 0.61 | 0.09 | 0.16 |
| | ankle pair | 0.70 | 0.01 | 0.39 | 0.59 | 0.40 | 0.18 |
| Hop | spine | 1.00 | 0.98 | 0.29 | 0.84 | 0.18 | 0.14 |
| | hip | 1.00 | 0.77 | 0.27 | 0.84 | 0.53 | 0.14 |
| | knee | 0.99 | 0.70 | 0.35 | 0.84 | 0.59 | 0.14 |
| | shoulder | 0.89 | 0.10 | 0.12 | 0.36 | 0.09 | 0.11 |
| | neck | 0.74 | 0.05 | 0.11 | 0.30 | 0.13 | 0.11 |
| 38 N, 8 ways, stood 8 | knee | 0.12 | 0 | 0.08 | 0.10 | 0.01 | 0.11 |
| 80 N, 8 ways, stood 5 | ankle pair | 0.22 | 0 | 0.14 | 0.18 | 0.02 | 0.11 |

- The robot's rms, speeds and heat are inside 2/3 everywhere; the peaks are not:
  walking and hopping, the hips, knees and spine are at the clamps.
- The chair's stunts against the robot's knees (108 N m at the board's amps, 128
  the gearbox's momentary; 31.1 kg, thigh 0.39 and shank 0.38 m, two legs, the
  hip over the ankle): down off the seat (0.45 m and a 0.05 m hop, 3.1 m/s), a
  constant force over the best absorption (0.30 m) peaks at 125 N m a knee at
  the deepest bend, 108 deg; held at 108 N m throughout, the force falling as
  the knee bends, the knees take 219 J a radian, 344 over 20-110 deg against the
  275 the drop brings - met only at the knees' peak, none of the 50 % margin. Up
  onto the seat (2.2 m/s at take-off from a 0.17 m push begun at 90 deg) 101 N m
  at the push's start, 0.93. Speed binds neither: the board's amps hold to 0.93
  of a knee's 960 deg/s.
- The peaks are the loop's own torques: every pass past 2/3 is past on the feed
  alone, the PD under the feed never half the torque.
- The performance build
  (`machine/humanoids/gynoid_mesomorph_medium_performance.toml`: the U12 II
  KV120 - 7.9 N m at 48 V, 4.5 kW, 778 g - on box A for the spine, hips, knees
  and ankles, 3.7 kg more; the robot's text extended): the build's hop asks the
  hips 144 A, 1.44 of the amps, the knees 114 A, 1.15, where the robot's own
  asks 76 A, 1.58, and the spine 1.11; the box 0.93 of the momentary where 1.33;
  the robot's standing jump rises 0.03 legs on the build for 0.01, 0.01 of
  flight either way, the human's 0.55 and 0.91. The hop's ask is the law's, past
  any drive: a jump needs the throw laid from what the drives give.
- Walking, a hip's peaks are the leg's lift: the pass the sole goes from
  standing to swinging, the sole is asked 33 m/s^2 at once, bearing 50 N still;
  the hip gives -108 N m for 15 ms, the knee 80, then 10 to 20 as before. 16 ms
  a step, each step.
- On the bench's scenarios (`demand.py --scenarios`) the hips, knees and spine
  reach 1.45-1.58 of the board's amps and 1.2-1.34 of the gearbox's momentary
  torque: a twist from a key grants a held drive 1.45x the clamp, past the
  parts' peak, where the walk in the robot's text gets the peak. The robot's
  rms, speeds and heat stay under 2/3 but in the turns' play (knee rms 0.85,
  heat 0.87).
- The turns need the grant: in a right turn the inside sole's heel is asked up
  0.3 rad by the other's landing (0.1 straight), falls behind the ask, and the
  sole's load goes 265 -> 34 N; the robot saturates the hips 0.43 s with both
  soles bare. Without the grant the turns' play and the weave fall at every
  wobble; granted to every driver, the walk's head goes 38 mm aside (35) and
  strikes 455 N.
- What unloads the inside sole: the turn reversed (left to right), the robot's
  centre of mass goes 0.145 -> 0.410 m across from the new inside foot in 0.54
  s, the hip's roll 0.09 -> 0.50 rad, the yaw held near 0 (posed as is: no
  change); the outside foot lands at 5.94 s, after the stance has let go. The
  stance leg's drives are under half their clamps until then: a step landed too
  late, not a weak leg.
- Hurrying the robot's rhythm by the capture point's run sideways (off the
  standing sole's edge, as e^(omega t), due before a stance's width) never acts
  on the plain walk (0 of 6 666 passes); in the reversed turn the hurry
  quickened every mode with the swing, the pelvis's turn among them, and the
  robot spun 1.9 rad and fell. A swing's timing needs the swing's own clock,
  apart from the angle of the robot's rhythm.
- With each swing's own clock the turns hold without the grant (13 of 13
  wobbles), the turnabout too and better (13, against 7 granted: saturation
  damps what the robot's law over-asks there); the weave falls at 4 of 13
  without the grant, at 1 granted only while a swing leads or the robot's
  capture point is past a lone standing sole's own side - never in the plain
  walk, 0 of 6 666 passes. Granted by the gait under way, whoever said the gait:
  the bench as before, walking 80 N shoves 28 of 32.
- The standing jump's push at 2/3 of the knees' clamp (108 N m) through the
  knee's lever to the leg's line at the human's crouch (0.31 m): 466 N, 5.2
  m/s^2 net for 0.34 s, take-off 1.74 m/s ideal and 1.5-1.65 realized; the
  human's 1.66 (11.7 axial/s). The landing's absorption at the same clamp: 1.9
  axial units of squat for 12.3 axial/s, the whole crouch (stunts.md).
