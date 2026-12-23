# Findings: stunts

The mocap takes as the robot's scenarios (`tools/sim/stunts.py`,
`scenarios.STUNTS`), each judged against the take; the scenarios' bench:
[scenarios](scenarios.md).

## The takes as scenarios

Each take under stunts/ beside the repo a scenario (`scenarios.STUNTS`), the
robot's rows measured as the take is (`tools/sim/stunts.py`, MOVES: lengths in
legs, times in sqrt(leg/g), speeds in sqrt(g leg)) over the take's seconds from
the telling, judged within a sole's length (0.22 legs), the list (8.6 deg), the
arm's cone (20 deg) and one natural time (0.28 s); the robot's head over the
whole run no lower than the human's, a fall's head under 1 m/s - a told take
whose text goes on into a program of the robot's joints (the bed's sit, then the
pull from the landed stage) judged to where the program begins. How such a
program is found is a tool apart (`tools/sim/puppet.py`): poses solved from the
lengths of the robot's figure, a regime of sensed phases played on the servos in
memory, the gain a stroke measured over a grid, the lazy crab up the bed
regulated (the trunk held by the anchored hips) where every open-loop crab fell.
The takes (a leg 0.89 m, a tick 0.30 s), kept in tests/takes/stunts.json:

| take | the move |
| --- | --- |
| Stand To Sit | drops 0.52 in 2.4 ticks, hips 0.48 back, trunk 43 deg forward, knees 95, feet down |
| Sitting on Bed | drops 0.46 in 3.2, hips 0.41 back, seated 9 deg off plumb, knees 99 |
| Sit To Stand | rises 0.52 in 2.8, trunk 53 forward |
| Lying Down from Sitting | hips 1.07 back in 6.9, lying 94 deg |
| Situp To Stand | rises 0.98 in 3.5 from the head at 0.05 |
| Crouching Down, Crouch Up | drops 0.66 in 3.7 (knees 140), rises 0.58 in 2.3 |
| Kneeling Down, Kneeling Up | drops 0.73 in 2.4 (knees 155), rises 0.66 in 3.9 |
| Standing Jump | hips up 0.55, feet 0.91, in place |
| Jumping Up, Jump Down, Jumping Down | 0.70 up or down, 1.4-2.6 ahead |
| Running Jump | feet 1.08 up, 3.96 ahead at 1.59 |
| Jogging, Running Forward | 0.74, 1.64; backwards 0.49, 0.93 |
| Moonwalk | 0.39 backwards, the feet 0.06 up |
| Hip Hop Dancing | bounces 0.38, the arms 80 deg, in place for 34 s |
| Standing Yawn | the arms 123 deg, 13 deg back |
| Turning in Bed | rolled 88 deg, lying |
| Backflip, Run To Flip | pitched 720, 367 deg; feet 1.87, 2.59 up; hips 0.65, 1.08 |
| Falling on Butt, Tripping Forward, Slipping Backwards | the head to 0.27, 0.04, 0.04 |
| Ascending Stairs, Walking Up The Stairs | 0.55 up over 0.57 ahead in 1.2-1.4 s |
| Edge Tripping Backwards | caught: ends level, the head 0.94 |
| Crawl Backwards | sat on fists behind, feet 0.78 ahead: 7.03 back in 10 s, trunk 46 deg back (69 most), knees to 126 |

- The robot's first run: 2 of 31 met - the slick patch and the ice, crossed
  standing -; 6 refused for want of a text (backflip twice, kneel twice, yawn,
  turn_over); 23 short. Shoved back 200 N standing the robot fell onto the head,
  0.02 legs at 1.6 m/s, where the human sits down to 0.27; shoved ahead walking,
  head 0.11 at 1.1 m/s (the human's face to 0.04); backed off a step's edge,
  head 0.02 at 1.8 m/s where the human catches himself at 0.94. A crouch drops
  the robot 0.11 legs where 0.66, knees 54 deg where 140; a sit's hips 0.20 back
  where 0.48, the trunk 25 deg forward where 43; on the bed 0.15 back where 0.41
  and the robot's head later to 0.69; the chair's hop down leaves the robot on
  the chair (ended 0.00 where -0.69), the hop up falls, head 4.3 m/s; a standing
  jump lifts the robot's soles 0.10 where 0.91 and the hips 0.01 where 0.55; W
  runs the robot at 0.34 sqrt(g leg) where a jog is 0.74 and a run 1.64, S backs
  the robot at 0.07 where 0.49; the dance bounces 0.05 where 0.38, arms 27 deg
  where 80; rising from the chair the robot is 0.19 up where 0.52 by the take's
  end; lying from sitting the head went to 0.17 where 0.60 (the roll); the
  stairs fell; the floor rise 0.17 up where 0.98.
- A posture's take told as the take's own rows (`stunts.modes`, `takes.wire`;
  the take read into the robot's modes as `modal.reading` reads the robot's, off
  the take's standing frames, the centre of mass by the robot's segment shares
  on the take's bones; `{'take': key}` in STUNTS). Streamed whole, the human's
  stance felled the robot: his feet widened and shifted through a crouch (head
  0.02 legs), his pelvis's 20 deg list or his heels' rise in the crouch (0.04,
  0.24), his arms' swing (0.05, hands' jerk 29 000 m/s^3). The axial, sagittal
  and pitch modes alone: the crouch 0.62 legs down where 0.66, knees 128 where
  140, the kneel 0.69 where 0.73, knees 144 where 155, both met (far 0.0; the
  sagittal from his hips instead of his centre of mass put the robot's capture
  point at the heels, hands 8-12 000); the sit's hips 0.06-0.56 back where 0.48
  run to run, the trunk 45 deg forward where 43. 4 of 31 met, 235 widths off in
  all. The jerk of the robot's hands, the spasm, where the walk's is 1 400-1
  800: the sit 20 800, rising from the sit 19 800, the dance 20 200, turning in
  bed 16 000, the bed's edge 12 700, rising from a crouch or a kneel 8 800-8
  900, the runs 770-1 400. The dance's bounce of 0.38 legs streamed as axial
  felled the robot (0.98 down, 1.9 m/s); told to lean back 13 deg standing the
  robot leans 3.7.
- The trunk's pitch zeroed at the robot's stand (`fr[PITCH0]`) instead of the
  take's standing frame: the rig stands with the neck 3-6 deg behind the hips,
  and zeroed there the robot leant 5 deg past the human and a crouch toppled the
  robot (forward 106-130 deg at every wobble). Off the robot's stand the crouch
  stands 0.58 legs down, knees 126, forward 45.6 where the take's 44.3, the
  hands' jerk 2 300 (5 400); the yawn's lean back 13.6 where 13.5. Not kept: the
  step's upper rows at W_TURN - the sit's hands 20 800 to 4 800-6 700, the
  crouch's 5 400 to 900, but the walk 2.75 off a woman's (2.55), the pelvis
  rolling 3 deg where 5; the arms' rows alone at W_TURN - the walk as before,
  but the crouch's spine folded for the lever instead and the robot fell. 3 of
  31 met, 255 widths off: the crouch within every width but the descent's time,
  0.53 s from a tenth to nine tenths of the way where the human's 1.03 - his
  hips curve back and then down, the robot's own drop straight.
- Seated, traced at 10 ms: the robot's height lagged the take's braking (4
  m/s^2) by a/kp = 7 cm and met the seat at 1.2 m/s, a 1.5 kN hit; the seat held
  the hips above the legs' asked length, the springs pulled both soles up 2 cm,
  each was swung and landed as a stand the centre of mass was behind, and told
  the robot to step - the hips slid 0.31 to 0.07 m off the seat, the chair's
  share 670 to 33 N, the arm 939 deg/s. Three laws changed. The prop counts by
  share of the robot's weight, not whole at 0.15 (that switch made the span and
  the relaxation come and go), and spans the robot's support once the prop
  pushes as a touch the robot counts (by share, half of the robot on a chair
  left the centre of mass outside and the robot stepped, a sole 12 cm up till
  the robot toppled); the soles' lift by the excess is gone. A take's rows, each
  beginning where the last blend ends, blend as a Hermite curve with the row
  after's rate (Catmull-Rom), so the robot's rate and acceleration are the
  curve's own; curving the texts' blends too felled seven held scenes (moves,
  strafes, spin, weave, sill, ice, snow). The bed's sit by the take then: the
  bed 0.95 of the robot, hands' jerk 17 000 to 1 800, hips 0.13-0.30 legs back,
  but the feet hang - a seat of 0.45 m over shanks of 0.455 with the thighs
  level - and the 5 % of the excess left unrelaxed lifts the feet; the chair's
  sit by the take perches (hips 0.16, soles 0.75 of the robot) and fell at one
  wobble, so the held chair keeps the texts (3 of 3). Not kept: the take's legs
  scaled to the seat's height (the robot hovered 6 cm over the seat, the hips
  not back); the seat told to the robot's law as a support before bearing the
  robot (the hips went back onto the chair where the human's go, 0.36 m, and the
  robot rolled off sideways; told the whole mattress the robot lay down). No
  rise from the bed stands the robot: the text's from the take's lie leaves the
  robot on the bed, the sit-up take's rows are held by `risen_back` (a raise
  waits while the capture point is off the soles), the chair's rise by the take
  fell at 2.7 m/s with the hands at 18 000. Told at 8 s after the sit-down take,
  the rise's rows play to a lean (sagittal -3.1 to -1.1, pitch 1.9) and the rest
  wait on `risen_back` for ever: seated, the robot's soles slide 0.3-0.5 m ahead
  (the read sagittal -3.7 to -6.8, both loads 0) and the capture point never
  reaches the soles - the human rises with his centre of mass still behind his
  heels. Measured, not kept: the prop counted by share with the support spanned
  from PROP_ON (the rise fell at 1.3 m/s, 9.5 widths), and the soles not lifted
  by the excess besides (no rise, 6.5; errands 16 of 19 - the viewport's bed and
  door, the south_face dock). The crouch-down take tells the robot's hips 0.17 m
  ahead of the soles' middle (sagittal +2.05, past the toes: the human's heels
  rise) and the legs 1.06 m/s shorter (8.4 axial/s): the knees fold ahead of the
  robot's fall and both soles unload at 2.95 s (60 -> 0 N at 0.4 g), and as the
  robot lands in the squat the parry steps (NEED 1 at 3.05 s) - a human squats
  on his toes and steps nowhere; crouch_up tells the hips 0.45 ahead at most.
  The C mirror's striding solve on two soles, nothing pinned, as a stride began
  at a share of 1e-8: the torques 2.2e-2 N m off the python's; the test judges
  two soles by the robot's accelerations and loads, 3.6e-3 apart. The bench then
  4 of 31 met (the slick patch, the ice, the kneel, the rise from a crouch), 226
  widths off from 255: turning in bed -15.5, the dance -5.4, the rise from the
  chair -4.3, lying down -2.8, the bed's sit -2.2; the rise from a kneel +2.5
  (fell at 3.1 m/s).
- The lie by the takes on the page, measured and not kept: the law back to the
  seat round's, the lisp's lie_bed the page's text, `machine/texts/takes.py`
  telling a take for the bench. Kept: a take's legs hip to ankle, the straight
  leg their zero (hip to sole included the ankle's 0.05 m; the takes' standing
  ends' median fell 3.7 cm short of a straight stand); a take enters over pi
  sqrt(leg/g) = 0.88 s; a blend's arriving rate over the next row's own span
  (over the current row's, a 0.88 s row after 31 ms ones dipped the robot's
  axial 1.8 to 0.5); a raise waits only told over the soles (the lying take's
  legs, straightening behind the soles, froze the rows). At axial 1.8 the
  robot's hips 0.284 m behind the soles' middle sit at 0.585 m, the seat;
  balanced over the soles, 0.09 back, the robot hovers at 0.63 - the robot's law
  never lets the centre of mass behind the heels. Told past the soles as a
  support the robot trusts (the capture point's box, the parry, the surety), the
  robot tipped back from the hover at 0.34-0.4 m/s onto the bed; the ZMP's box
  grown over the told point asked the soles a ZMP behind the heels. Landed on
  target (sagittal -2.52, told -2.71) with the spring of the robot's legs
  relaxed by the gap in their reach (relaxed as the hips' height, the spring
  drew the robot 0.15 m forward off the chair), a sole 2 mm up was swung 5.6 cm
  by the clearance, the knees bent to the told axial folded the hanging legs up
  0.27 m, and the pelvis's pitch task on a point contact went to the arms -
  elbows 2.05 times their clamp, the step shrunk to 0.1-0.4, hands' jerk 48
  000 - and the robot rolled 57-157 deg or fell at every wobble; the pelvis's
  turn let go to the seat tipped the robot 82 deg in 0.6 s. The lisp's lie_bed
  since the soles' lift went: a 27 deg recline, the bed 0.39 of the robot and
  the soles 0.61 (the step splits the weight evenly over three contacts) where
  the bed bore 1.08 with the soles 44 mm up; reclined 57 deg the robot rolled 90
  deg at 2e-4 rad. The lying take's hips go back 1.07 legs: a shuffle the
  robot's loop has no mode for. The chair by the texts 5.8 s, the walk 0.70 m/s,
  409 J/m, 2.55 off throughout. The bench after: 5 of 31 met (the slick patch,
  the ice, the kneel, the chair's sit and rise), 214 widths off; the crouch
  takes, half a unit deeper with the straight leg their zero, bottom out at the
  human's full squat (knee 140 deg, drop 0.93 legs where 0.66) and sit down at
  0.3 m/s; hip_hop, standing_yawn and turning_in_bed (630-1320 frames) thinned
  to every second or third for the table's 512 rows (wbc_wait.c). The viewport's
  bed errand, broken since the seat round: at the dock the robot's shank brushes
  the bed's frame, 0.07 of the weight up, and, the prop counted by share alone,
  the parry steps the robot back into the frame and over the edge (2.3 of the
  robot's weight on the bed, the surety 0, no lie said); the count and the span
  whole from 0.15 of the weight (PROP_ON, the ramp as before the round; spanned
  by the share against the soles the robot fell the same), the robot stands at
  the dock and lies, bed_rest at 26.2 s. The soles' lift by the seat's excess
  kept after all: down, the soles bore 0.61 of the reclined robot to the bed's
  0.39 and the page's rise from the recline fell at the click. The chair's
  'lean', the one text row begun on as the row ends, curved as a take's frames
  are, bent the rise with the arriving rate's span and the robot fell: a row
  curves only flagged a curve's sample (`ortho.CURVE`, a take's). Then the bed
  holds at 0 and 2e-4 rad (rolled 8.0 and 0.3 deg, 13 at -2e-4), the chair at 0
  and 2e-4 (2.6, 5.1 s); at -2e-4 the robot's perch slides off the chair and the
  robot falls at 9.06 s, as at the base before the takes. Measured, not kept:
  the robot's soles lifted by the prop's share instead of the count (the chair 3
  of 3, 4.4-7.5 s, the bed 3 of 3) brushed the bed's frame docking and stepped
  the robot over the frame.
- The standing jump laid from what the drives give (`leap.standing_leap`,
  `pushed`, `absorbed`): the crouch the human's own frames (`takes.frames` to
  the crouch, 0.465 s, by depth), held one period of the load row's spring (2 pi
  sqrt(m/K), 0.45 s) so the push begins from rest - told a line to the crouch
  the robot fell 70 ms free and the parry stepped a sole; told while sinking,
  the robot was caught up at 14 m/s^2 by the step -; the push a curve of rows 20
  ms apart from the knees' clamp at 2/3 through the knee's lever at the crouch,
  36.3 axial/s^2 (5.2 m/s^2 net, 466 N) for 0.34 s at full charge, the throw's
  share of the push the crouch's share of the human's (at the whole clamp a tap
  left at 10.5 axial/s of a hold's 12.3; the clamp's share so, a tap's push fell
  short of the robot's weight): take-off 1.5-1.65 m/s, rise 0.43-0.51 legs of
  the human's 0.55. Four faults of the law on the way, each measured. The
  latent's curve left a row at the Hermite's end slope of the row before though
  that blended linearly (the push's first row from a held crouch at 4.6/s,
  709/s^2) and began each row from the reference at the tick that met the row:
  20 ms rows on a 3 ms tick held one tick in seven, the acceleration -228 to +98
  for the row's -36; a row's blend begun at the row's own time instead tipped
  the chair's rise (a 3 ms phase, a knife edge) and was undone. `touch.step`
  overwrote the latent's acceleration with the sway's term: no curve's feed
  reached the impedance; the feed reaches the impedance only with no polygon
  held, a throw's rows - held, a take's frames 31 ms apart bent 118 sagittal/s^2
  and 56 pitch/s^2 of noise and the sit-down take fell seated at 6.9 s (3.8
  widths, 0.6 now; the standing jump 3.9 -> 3.0). The whole-body step's knee
  rows damped against still, so the step's height band pinned the push at 3
  m/s^2 under the ask with the knees at 0.2 of their clamp; the knee rows damp
  against the told height's rate, its told acceleration fed through the
  damper, where the rows let the polygon go (`modal.BEND_RATE`, the ask's
  `knee_rate`: told the rate alone, the band still held a tap's push at its
  floor and the soles left the floor 0.4 mm) - under a held polygon the seats'
  texts, laid against that damping, sat the robot onto the bed at 1.86 of the
  weight or had the bed bear 0.00, and at the robot's own rate past AHEAD a
  stride's instant throw flew 0.20 s for 0.23. The surety read a mode's phase
  (out[57], the ZMP's slot in the table) for the polygon the rows hold, a sixth
  of every rhythm sure of the air: the held polygon is read beside the phase,
  the phase read kept - without the phase read the bed bears 0.00 of the robot.
  The landing, measured to the law: told the human's pre-folded squat the robot
  had 0.07 m to brake 1.6 m/s in and sank to the floor; long-legged on a spring
  till the clock's touchdown the robot met the floor 0.1 s early at the apex
  (973 N) and bounced to a second fall; a parabola from the push's end speed
  yanked the robot down at 23 m/s^2 where the robot met the floor slower; the
  human's own rise told as rows carries his rebound (a second squat at 1.3-1.5
  s) and the robot jumped again off the landing; the crouch's frames quickened
  by their depth dropped a tap 0.2 m off the soles. Kept: legs long and soft in
  flight (no height spring), the absorption a damper told the bottom the drives
  brake the robot to from straight legs (`bottom`: the clamp's work along the
  squat against the robot's landing speed, the whole crouch for a hold's 12.3
  axial/s, 0.1 of the crouch for a tap's 5), rows that lower the robot waiting
  for a floor underneath (`waits.landed_rows`), the rest over the seconds of the
  human's rise: the robot stands, 2.9 widths off (rise 0.49 of his 0.55 from the
  crouch, travel -0.16, head 1.07, flight 0.04 of his 0.91 - the tuck is beyond
  the robot's drives), the same in two runs, but on one leg: the push's last
  rows loaded one sole (0/497 N), the robot landed and stood on the other (1
  449/0 N) - the capture point 0.14 m past the toes at the push's end had the
  parry step a sole. The parry steps the robot only while the rows hold the
  polygon (`a[NEED]` by out[HELD]; let go through the absorption too, no step
  saved a landing on the tip and the robot fell: the absorption holds the
  polygon again): off and down on both soles, 3.9 widths (travel 0.42 legs in
  the bench's scene, 0.04 m in the page's), the soles 11 mm clear; a tap hops
  0.07 m from the dip and stays on the spot; the apex over the robot's stand is
  0.015 m, the legs 0.5 axial short of straight as the robot leaves. A sole let
  go is out of the parry's support under any sway (`lifted`, `1 - still`): the
  sole a stand's sway hung 2.0 mm up, the sway's phases blended in with the gain
  ([feet](feet.md)), was parried in place, 15 mm up and down at 172 N, the
  robot's capture point 2.5 cm past the one sole left while the other lies under
  the point. Measured, not kept: counting the sole unless the robot's drive
  strides left a sole still in the air at a sprint's end in the support and the
  robot fell (sill, hole, snow, sprint, turns); counting the sole within a
  sole's give (5 mm) of the floor let a sliding sole on snow count (snow +-2e-4
  fell at 9.35 and 7.61 s), the run's leap held 0.55 m for a tap's 0.73, 1.5 kg
  on the robot's back read 0.00 kg off the insoles; the swing's clearance scaled
  by reach over a sole's half-length (none where the sole lies) still lifted the
  sole 10.8 mm and landed the robot's weight on the sole at 265 N, the parry's
  landing 5 cm off. Counting the sole while resting (under `leap.REST_M_S`) in
  the give (5 mm) of the floor, under a sway with no drive, held the stand's
  sway (0.057, 0.19 and 0.50 N m rms, test_sysid_live 7/0) and kept the robot's
  walk (0.70 m/s, 410 J/m), the wear, the scenarios and the replays; the run's
  leap fell at 6.41 s - after the brake a sole let go 1.7-3.2 mm up on 0-13 N at
  rest counted at 3.80-3.81 and 4.27-4.34 s where the parry had stepped (need
  0.51, 0.61) - and the viewport's chair at 16.87 s (not kept,
  scratch/sway_rests_not_kept.patch). The leap from a stride laid from the
  drives, kept as a patch (scratch/stride_leap_from_drives.patch): off the sole
  that lands next (`stride.beat`'s phase to PHI_W), a half-cosine dip to the
  depth one knee pushes out of in half the stance, the push `pushed` on one leg
  at the whole share, the robot's rhythm frozen through the push (HZ 0;
  `stride.hurried`'s rate floored at TINY, a rhythm at rest made the ask NaN)
  and the swing's hurry only under a held polygon, so the swing holds and lands
  the robot after the flight, the gait on from the landing. A tap stands on the
  walk and the run and lands on the other leg (the running jump 24.3 -> 20.5
  widths, travel 0.36 -> 0.95 legs) but rises 9 cm with no flight: one knee at
  2/3 of the clamp. A hold's deeper dip saturates the knee (the drives' scale
  0.48) and the landing's damper, laid for a fall from flight, drops the robot.
  The leap the patch replaces stops the robot 0.85-1.05 s and hops in place on
  both soles, and test_leap's stride checks are that hop's (0.15 s air, 45 mm
  clear). Measured, not kept: the push integrated with the lever's force along
  the push (the knee's lever growing as the robot rises, 18 axial/s at take-off
  for the parabola's 12.3) flew the robot 0.21 s with 20 mm clear and stood 3.5
  widths, but a tap's late burst left the legs 0.5 behind and never off the
  floor; on the motor's torque-speed line through the lever (10.5 axial/s, no
  lever for a straight leg's turn) the robot fell at 7.3 and the hold flew 0.13
  s: the stack's lag at the push's end, not the drives', caps the apex. The
  robot's walk unmoved: 2.53 off a woman's at 0.70 m/s and 409 J/m, 2.55 at the
  commit before.
- A take said at the beats, the squats and the dance on the legs and the trunk
  alone, the jogs, the runs and the moonwalk by their patterns over the robot's
  walk: 5 of 31 met, 185.3 widths off ([sequencer](sequencer.md)).
- The crawl take as the robot's scoot: `scoot_floor` sat, then S held - the
  twist's move (`machine.moves.scoot`), sat on the fists, the heels stroking the
  robot, the elbows locked at their stop and the trunk up off the fists over a
  stroke back: 28.7 widths off, travel -1.06 where -7.03, back 37.5 where 68.8,
  knees 130 where 126, hips back 0.50 where 0.78 (straight elbows buckled and
  the robot spun; held at the lean, the locked arms braked the robot to -0.06).
  The robot's clocked strokes before the move, 35.3 off, stalled on fists that
  never bore.
- The takes' knees at the robot's size (hip, knee and ankle from the fbx, 30 ms
  means, times by similarity): the jog 10.9 rad/s, the run 17.5, the running
  jump 20.5, the standing jump 13.1; the no-load of the robot's knees 16.8 at 48
  V, their peak torque to 14.7.

## From a take to the robot's text: the puppet

In [puppet](puppet.md).
