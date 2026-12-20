# Findings: the anti-spasm insert

The robot's errands said from every spot (`tools/sim/house.py --said`, 112 runs
a verb; a spasm an arm past 87 deg/s, the neck past 37 - the walk's), traced
pass by pass, against the insert's five roots (`machine.law.supervisor`,
anti_spasm_supervisor.lisp):

- A regime switch at the last landing of the robot's brake (sit_chair from -0.1,
  -0.4, 0): the sole lands at 6.312 s and the step's strides go 1.00 -> 0.00 in
  one law pass; the sole bears 599.5 N, the left shoulder's torque 1.2 -> -54.6
  N m, the clamp, the arm at -1 208 deg/s 100 ms on: the standing rounds trade
  what the soles cannot give onto the shoulder (W_POSTURE 1).
- A contact let go and back with the switch, reclining on the bed's edge
  (lie_bed from -0.1, 0.8, pi/2): the bed bears 0.60 of the robot on two points
  of ~90 N; a sole lets go while the other stands bearing 0.0 N, strides 0.23 ->
  1.00 in a pass, the bed's points [99.7, 82.1] -> [248.9] -> [73.9, 37.4] N;
  the neck 5.2 -> 50.5 N m (the neck's WEP, 51.3), 1 282 deg/s in 60 ms.
- A limit cycle seated (-0.1, -0.4, 0): the seat's force flips each 6 ms - 116,
  33, 151, 33, 52, 37, 56 N -, the step's scale 0.44 to 0.93 and back, neck and
  head at +-51.3 N m pass by pass; the seat let go, the neck slams to -120.8 deg
  at 2 114 deg/s. Neck, head, shoulders and ankles have no stop in MuJoCo, their
  setpoints a room of the law's own (the neck -20 to 26 deg; now
  `drives.TRAVEL`).
- Standing at a corner of the robot's way: the left shoulder at the 58 N m clamp
  for 0.3 s, the arm wheeled -8 -> -232 deg (the arm's room ends at -65).
- No count to hunt, nothing ringing: the robot's encoders are MuJoCo's exact
  angles (an A1335's 12 bits through 30:1, 5.1e-5 rad), the gearboxes rigid
  (`physics.BOXED` 0; boxed, a rotor on the wind-up rings at 14.8 Hz in the
  ankle to 41.4 in the shoulder). The 3 ms passes of the robot's law step the
  drives' feed: the walk to 237 kN m/s a drive, the insert's 850 N m/s cuts the
  rate 280-fold.
- The robot's tank, a reaction mass's energy in the mass's own inertia past a
  budget handing the drive to a damper that meets the clamp at the budget's rate
  (outside the tree first): budgeted by the 99.9th percentile of the robot's
  lodge walk (neck 101, shoulder 326 deg/s), the chair's 120 runs fell 39 -> 26
  (24 saved, 12 new), the neck where both held 618 -> 178 deg/s at the median, 1
  940 -> 203 at p90, 2 877 -> 334 at most, the arms at most 932 -> 394; the
  bed's 96 fell 5 -> 7, the neck 1 259 -> 123, the arms 1 105 -> 395. Re-laid
  with the tank on, that budget moved (the head 0.32 -> 0.05 J: strike shakes
  and the room's far wall made the old budget). Across a joint's whole room
  (neck 169, shoulder 790 deg/s) the arms were never held: 50 chair runs fell 15
  -> 13, the neck 742 -> 294. The walk's own budget, the rate over a sole's
  settling: the robot's head 4.5 deg/s, the walk holding the head still.
- Outside the tree, two and three spots: a Schmitt latch on each borne segment
  (on at 15 N, off under 5, 45 ms dwell), the segment's point held while
  latched, fell at the brake's spot, seated, at 24.0 s; the strides of the
  robot's step carried on a critically damped second order at 10 /s took the
  brake's arm swing at 6.43 s and left one at the corner's stand, 1 098 deg/s,
  the seated neck 1 966 -> 1 354; the neck, head and shoulders held
  (`motion.control`'s w_up) past their rooms or energy: 2 of 3 spots fell.
- The insert as the robot's master bus (`wbc_bus.c`, the drives' 1 kHz pass),
  the walk on the loop, 51 s, each stage alone against none (0.70 m/s, 408-410
  J/m): gate 411, low-pass 410, jerk 409, bridge 417, handover 409 J/m; all but
  the slew 0.72 m/s, 416 J/m. The tank alone drained to the 0.5 J floor in 2.6 s
  through one Q 0.5 band-pass biquad: the stride's 1.8 Hz leaked at -12 dB, the
  walk's own 4.5 W; a 6 Hz high-pass then a 35 Hz low-pass hold the tank. The
  bridge's preload told to the drives' observer as given torque was a bias: 455
  J/m.
- The slew at 850 N m/s alone felled the robot at 11.9-13.1 s, on the law's
  command or on the drive's feed; the law asks the hips 10 kN m/s at p99, 19 at
  most, and a let-go 114-117 N m in a pass; the ducked, narrowed walk fell at
  118.6 deg. Each drive's own instead: the peak x 2 pi x 2.5 kHz.
- The robot's damped least squares on the insert's raised cosine: the standing
  leg's sigma_min is 0.023 at the median, under 0.045 90 % of stance. On both
  legs 0.61 m/s, 483 J/m, 2.23 off a woman's (as built 0.70, 408, 2.52), the
  last bits stable; on the swung leg alone 0.68-0.69, 416-420, 2.68-2.85; larger
  with 0.02 there 0.68, 420, 2.95. On the swung leg the damping acts in the
  swing's first 20 ms alone: the trailing knee leaves at 13-16 deg (sigma_min
  0.035-0.044, lambda to 0.063), at landing 26 (0.07). With the bus the robot
  walked on stilts (2.87 off, knee at lift 18.5) till the heel's cap was a
  woman's at lift, 2.58 ([feet](feet.md)).
- The buffers before the robot's stops: 0.70 m/s, 407-408 J/m, 2.51-2.52 off;
  the ducked walk bit for bit with and without them.
- The robot's strides handed over through three 85 ms lags each way, on ice the
  parry waited - a stride's rise 0.31 -> 1.0 handed 0.95 -> 0.64 - the robot
  tilted 9-27 deg and fell at 4.54 s (slip, every wobble); at a third of the lag
  each, 4.56. A rise at once, a fall lagged: slip, chair, sprint, rug, snow,
  stutter, moves and hole stand, the walk 0.70 m/s, 407 J/m, 2.61 off.
- The jerk at 12 000 rad/s^3 on the drive observers' ask alone: the observers
  pushed against the rest, the robot's arm yielded 0.24 rad at a jamb where
  0.55; the drives' torque following the ask, the law's 3 ms asks ramped out: on
  stilts, 465 J/m, 2.80 off, the leaps and viewport errands red. Each drive's
  own instead: the slew over the rotor's inertia.
- The bridge's 1.2 N m preload as a bias in the command's sign - one reversible
  drive a joint, no antagonist to pull against - with the window's 65 % slew cut
  sat the robot on one sole in the chair (144 and 0 N, hips 13.3 and -12.3 N m)
  to fall rising at 10.69 s; either alone the robot rose. Gone: the window's cut
  alone.
- The soft clips' knee at zero (1.5 lim (u - u^3/3)) took 5 % of a hop's push at
  the drive's own jerk: the charge lengthened the robot's leap 0.10 and 0.08 m
  where 0.15, a jamb yielded the robot's arm 0.24 rad. The clips' knee 6 dB
  under the ceiling: 0.18 and 0.24 m, 0.55 rad.
- The bridge's window on every change inside held the robot's lumbar torque near
  zero at 35 %: the viewport's chair fell at 4.73 s on every nudge, on the
  lumbar alone at 5.71. On a reversal alone - the gap a transmission crosses -
  the robot sat.
- The tank tripped at the floor too: a hop's push drained the 4 J in 30 ms,
  every drive rolled back and the robot rose 669 mm off one sole. Tripped by the
  detector alone, as the text says - parasitic oscillation in the band - the
  robot jumped as before.
- The knee stops' damper on the bus's gated, low-passed rate braked a jump's
  knee lock late: the robot rose 410 mm (gate) and stepped on 0.84 m after
  landing, 0.41 (low-pass); on the encoder's own rate, every stage on, 331 mm
  and -0.06 m.
- Each alone - the D low-pass, the reversal's bridge, the handover with the rise
  at once - felled the robot walking a right turn (replay
  walk_turn_right_at_0.69, 8.4-8.9 s at every nudge; the base stands to 13.5 s):
  with the handover the law stood the robot at 7.58 s while the step still
  strode (0.96-0.88), both soles let go, and the robot landed on one at 360 N
  and tilted 17 deg. Out of the bus, open.
- The handover in the robot's law instead, restored: between the upright and
  closed-chain steps, at what bears the robot off the soles, out of a step held
  the comparators' 45 ms dwell, the handover took bed_leg at +0.0002 off the
  bench (99 of 210 against 100); each change carried, bed_leg fell at every
  wobble, the arm 1 086 -> 1 612 deg/s. The sit-up whip the handover was for -
  the capture point 0.65 m behind the soles as the upright step takes the
  robot - no longer arises at the house spot (lie_bed at 0.5 1.4 facing 1.5 pi:
  the robot reaches no bed there).
- The insert's comparators on what bears the robot off the soles, gating which
  borne segments the step plans on (on 0.18 of the weight, off 0.06, 45 ms
  dwell): the chair's pelvis bounced off the seat - the pelvis's share 0.32, 0,
  0.47, 0, 0.42, 0 -, each landing held out of the step up to 45 ms while the
  pelvis bore 0.3-0.47 of the robot, and the rise fell at 9.26 s; every manifold
  latched, the robot rose. A debounce on what the step plans on hides a force:
  hysteresis is a mode's, the robot's stance's.
- The buffers at their width alone stop an approach of 1.9 rad/s at most (0.06
  rad, 140 /s^2, zeta 1): in the standing jump's crouch the centres of pressure
  of the robot's soles sat on the heels and the step threw the head for the
  trunk's lean (the neck 55-73 rad/s^2, the posture's row the cheapest), the
  neck met the buffer at 13 rad/s, ran 0.36 rad past the stop and the robot
  landed 0.35 m on. Engaged as far again as the spring takes to stop the
  approach (v / (e w), 0.4 rad at 13 rad/s): 0.044 rad past.
- The torque steps of the robot's swung knee - -36 to +39 N m at the lift, -40
  to 0 at the rise's end, the clearance's cubic stepping the sole 37 m/s^2 -
  count three hot half cycles and trip the knee's tank: at a 0.6 rad heel's cap
  with the knee's lock buffered, 28 trips in 12 bed errands and, wobbled 3 poses
  x 8 headings, 13 docked, 7 fell. At a woman's heel (36.2 deg) the lock
  buffered, 12 of 12; the lock left to the drive pass's knee spring alone, 9 of
  11 shoves from behind, weaves and chairs fell. The clearance on a quintic, C2:
  2.80 off a woman's, 441 J/m; on a quartic, C2 at the top: 3.22, 455 J/m (as
  built 2.52, 409); neither kept.
- After the run leap the law asks the robot down 4-6 m/s^2 and on 2-6 m/s^2 on
  the ball of one sole (5.86-6.26 s); the step plans that sole 243 -> 0 N as
  asked. Unbuffered, the knee hits the lock at 7.8 rad/s and the robot lands on
  both (the base the same); with the lock's buffer reached ahead, the robot sank
  to 0.47 m and fell, 4 starts in 5.
- The robot's support off the soles on the insert's comparator (latched at 0.18
  of the weight, let go 45 ms under 0.06, the box held) where the share ramped
  to 0.15: reclining on the bed's edge the share had gone 0.66, 0, 0.17, 0.71 in
  a second and the robot slid onto the mattress; test_errands 19 of 19 (17), the
  viewport's chair and bed rise, scenarios 66 of 67 (snow, as on main). The
  support's slot first named SUPPORT, modal's ZMP mode of that name, 1.0, laid
  the support on the right sole's stance: slip fell at every wobble.
- The comparators on the robot's soles, outside the tree, as the loads the
  stance's modes read (on 0.18 of the weight, held through dropouts under 0.06
  for 45 ms, 18 ms blanking): the stance's toggles within 45 ms, bed 27 -> 7,
  jump 40 -> 2; but a sole held standing while unloading is pushed on as the
  sole leaves. Let go as the sole rises: every leap's flight 0.05-0.11 s where
  0.18-0.22, 3 errands red. Let go as the robot's centre of mass rises past 0.1
  m/s: the walking leaps and the jump hold, the run leap at no charge flies 0.06
  s, snow falls at every wobble (1 of 3 as built). Let go 18 ms after: 3 of 4
  leaps 0.045-0.072 s. Not kept: the robot's step plans on the stance, and a
  contact held past the unloading is a force planned where none is.
- The robot's drives damp a step of their rates once the D channel settles: a
  pass after the step 0.3 % of the damping and the preload's sign, +2.5 W; at
  the gate's attack and the low-pass's 2 % time (26 ms), -6.64 W where -6.55
  bare.
- The velocity gate on the robot's loop: under the encoders' step (0.05 rad/s at
  1 kHz) the gate shut a seated drive's rate, and the chair's rise ended on 0.78
  of the soles. Not kept.
