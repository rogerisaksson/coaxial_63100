# Findings: the 700 class helicopter

A helicopter of our own in the 700 class beside the 550 class one, every part a
CAD solid laid from one page of numbers (`machine.aircraft.heli_form.form`), no
part a stand-in. `heli_solids.py` builds, weighs and tells it to a STEP file,
`heli_prints.py` stands its prints, `heli_checked.py` looks it over, held by
`test_heli700.py`. The terminal's HELICOPTER flies it
(`machine/aircraft/heli700/`), held by `test_heli700_flown.py`; the 550 flies as
it did, by `terminal/views/show_helicopter.py`.

## What it is

| | |
| --- | --- |
| rotors | 1.578 m and 0.304 m, blades 700 and 115 mm, 2 200 and 13 200 rpm |
| drive | a 4530 class motor on the 63100 board, 11.56 : 1 in one ring of 57 teeth, 21 + 18 and 27 + 15 |
| tail | a belt inside the boom off a pulley on the mast: HTD, 3 mm pitch, 687 teeth, on 66 and 11, 6 : 1 |
| pack | 8S and 7S of 5 Ah in series, 63 V, side by side on a deck |
| weight | 6.75 kg, balanced 7 mm ahead of its mast |
| inertia, kg m2 | 0.346 pitch, 0.394 yaw, 0.125 roll |

The board, the motor, the gear, the pulley, the mast, the swashplate and the
head stand on one axis. The belt's length says where the tail stands
(`heli_drive.belt_long`).

## A head goes its own way

A blade is a gyroscope. A head without hinges follows its frame only by its
blades' stiffness, and resists the frame's turning (`solver.aero.disc_held`,
within 2 % of the blades' own equation of motion stepped): a whole cyclic of
159 N m turns the frame 838 deg/s and no faster, however light it is.

- The law lays that resistance ahead of its loop (`law.steered`). The loop is no
  stiffer than a disc that comes round in 17 ms lets it be, 164 1/s2 where a 550's is 901.
- The figures turn as fast as eight tenths of the cyclic turns them
  (`solver.tumbles`): half a turn over in 0.517 s, the tic-toc at 1.96 Hz.
- The learner of what its actuators give must be told all they are asked for
  (`airframe.asked_turn`). Told the frame's turn alone, it learnt 1.75 of a
  cyclic that gave 1, and the rolls trailed by 50 degrees.
- A pirouette through a flip goes at one rate. Paced as the flip is, it peaked at
  1 125 deg/s and bent the mast by half as much again.

## A faster head for its tail

At 1 930 rpm a pirouetting figure asked 98 % of its tail. Slower figures were
no way out. The head turned at 2 200 with the same motor, by its second stage:

| head | tail | a whole cyclic turns it | hover |
| --- | --- | --- | --- |
| 1 930 rpm | 71 N | 734 deg/s | 419 W |
| 2 200 rpm | 92 N | 838 deg/s | 550 W |

No figure asks more than 81 % of the tail now, in any air. The blades are sold
for 2 600 and 15 000 rpm.

- The disc leans off its mast by the cyclic, and the tips reach the boom at 9.0
  degrees. The law holds them 15 mm off (`airframe.held_back`) and the mast's
  bending under 100 N m; the plant tells a strike on the boom.

## What its board gives

The board is bounded by its amps, so the motor turns as fast as the pack's volts
allow. Straight up on war emergency power, the real pack, the heat in the loop:

| | held for long | climb | after 4 s |
| --- | --- | --- | --- |
| the drive's own observer told no heatsink | 54 A | 16.9 m/s | 60 m |
| told its board's | 64 to 90 A | 20.5 m/s | 71 m |

- The laps showed it: planned on the 90 A the board said, the drive stood at 55,
  the head sank to 1 900 rpm and two laps of six struck
  (`docs/HARDWARE.md`, the drive's own junctions). Six of six are whole now, 22.6 to 23.2 s.

## What its governor may order

The page's second show struck, for three reasons, one behind the other.

- The stand-in board heated the winding by the bench motor's 50 mohm, whatever
  turned there; this one has 6. At what it took for 101 C it held the motor back to
  34 A of 90, in a tic-toc 0.7 m up. The firmware reads its record
  (`board_thermal_losses_from_cal`), and so does the stand-in now: 38 C. The iron's
  heat, 150 to 220 W by its maker's unloaded rows, is in neither.
- Past its pack's volts a motor's current is no longer its board's, and that trips.
  Twelve cells and 10.13 : 1 stood at 0.98 of there on a fresh pack, and tripped
  on one two fifths spent.
- The pull was reckoned on 90 A whatever the volts. At its boost twelve cells had 80
  full, 41 a fifth spent, none half spent.

Fifteen cells and 11.56 : 1 have all 90 up to the boost till two fifths are spent.
The head is asked no speed the pack has less at (`airframe.governed`), and boosted
no further than its blades are sold for, less a twentieth.

| | 12 cells | 15 cells |
| --- | --- | --- |
| the most from the pack | 3 400 W | 4 100 W |
| back-EMF, of what the volts leave | 0.98, 1.01 on an old pack | 0.92 |
| two shows and laps in a row, six airs | struck at 208 and 308 s | whole |

- A figure is weighed against the pull there is (`budget.weighed`). Short of it the
  helicopter flies on with more air under it, its tips off the ground, 1 to 3 m late
  in a show. Under 0.55 the figure is broken off and it stands upright till nine
  tenths are back.
- Each flight is begun on a fresh pack. Changing one takes a pair of hands a minute
  and a half: drawn in three seconds, the board cools for all of them. Begun straight
  after its laps, a show was throttled from its fifth figure.
- Heated thirteen times what it is, the winding leaves a third of the amps: the show
  lands all the same. The laps do not: what they are planned on goes faster than they
  can brake.

## What its rotor takes on its way

A disc that moves in its own plane meets more air to push, and draws less torque
for the same pull (Glauert's momentum theory, `airframe.drawn`). Left out, the
lap was planned on what the rotor holds standing, 28 s for two laps.

- The plan's pull (`airframe.bends`) counts what the head gives as it slows 6 %
  over a bend, and how fast it turns now. Told the governed speed always, a head
  that had sunk in the climb was asked too much in the dive after it, and went
  1.2 m off its line, into the house.
- A falling bend is planned no faster than the pull left along its way holds the
  craft (`course.braked`): with nothing left its weight sped it up through it.

## Tips on the ground

A tip gives 48 mm before it breaks. The show has them in the ground three times:
down the runway in a tic-toc and back up it in a weave, 4 to 27 mm, and round
the pad on its back, before it climbs 12 m in a second still on its back.

- The ring's lean carries it round, so the height that lets a tip touch leaves
  the lean nothing to steer by: told as deep as on the runway it swung out to
  2.7 m. Told twice as deep and stood lower, a tip is on the pad 50 to 80 % of
  the way, 34 mm deep at the most.
- The ground only bore a tip up. Now it holds it back too, 0.35 of how hard it bears,
  carbon on asphalt, assumed (`helicopter.sky.Sky._scrubbed`): that pulls at the
  hub, holds the head back a blade out and loads its drive through the gear. A
  tic-toc's tip bears 35 to 95 N for a tenth of a second: 10 to 25 N m on a head that
  takes 3.5 to hover, and 13 to 32 N across. Round the pad it bears 7 to 14 N, and
  the motor takes 30 A for 23.
- The 700's law took that hold for its own actuators' as it wove and ringed, and read them
  0.16 off for 0.06: it learns nothing of them while a row has its tips down.

## Past the spectator

The spectator stands 10 m off the runway's line, and what a figure's tone does is
what the helicopter does toward them and from them. The funnels went round 3.5 m
at 12 m/s, the tic-toc down the runway at 6 (`doppler`, cents, a halftone 100):

| | was | now |
| --- | --- | --- |
| a funnel | -61 to +67 | -107 to +114, 28 m across at 21 m/s, twice round |
| a tic-toc down the runway | -23 to +14 | -65 to +100, 21 m/s in, 12 out |
| a dash back up it | none | -72 to +111, 24 m/s |

`wide.py` lays them, 5.5 m from the spectator at the nearest; `test_heli700_flown.py`
holds them in a gusty and a turbulent air.

- A tic-toc has its cyclic at its stop for the rocking alone. Asked along the
  runway from a stand it came to 3 m/s in five seconds; flown into at 21 it
  carries that past, and is asked no more than its drag leaves.
- Both tic-tocs went down the runway broadside, their nose to the spectator and the
  disc's face to their way. They lie along it now, nose first and edge on, and the
  helicopter comes round half a turn for its way back. Rocked over that nose its pull
  goes from side to side across its way, not along it. So a miss of its line taken
  back at 1.5 a second threw it 1.5 m aside and a tip too deep, 9 runs of 9; read
  over a beat and taken back at 0.4 m/s at the most it struck in none of 24. The
  tips went 11 mm deeper so, and the runway's tic-toc is flown that much higher. The
  fast one slows more: 9 m/s at its end for 13, so it is flown from 24 m out to 24
  past, for 30. Leant ahead 10 m/s2 for its speed, the frame came round 6 rad/s about
  its mast each time the disc went through its edge, and the tail was asked 0.96 of its
  pitch in a gusty air. Leant 5 the tail is asked 0.78, and the speed is the same.
- A ring told by the clock ran away from the helicopter: come to in 1.7 s the
  drive's 90 A were not enough, the head lost 15 % of its turns, and the law chased
  a point long gone, out to 32 m and into the ground. Told by where the
  helicopter is, and come to in 2.6 s, it holds within 0.6 m.
- Rings of 24 m at 21.5 m/s, 3.9 g, left the board so hot that the course ended
  in its first lap. At 28 m and 21 m/s, 3.2 g, both laps are flown.

## A tail lost

- B breaks the tail rotor as it flies. Nothing but the gyro tells of that: the tail is
  asked to turn the nose so hard, and what it gives short of 0.45 of that is summed. A
  nose 0.8 rad/s behind has no tail: 0.02 to 0.18 s on. Over a whole show in four winds
  it was 0.07 behind at the most. A count of the time it gave too little, 0.03 s, took a
  whole tail for dead once its show was flown later in the same wind.
- With no power on it the head turns the nose by little: what its blades' drag asks comes
  out of the air it sinks through, and the motor's torque, 0.9 N m at the most, either
  way, is all the rudder there is. The 700 glides at 11 m/s, sinks at 6 and faster as its head
  slows, and brakes to a stand 0.45 m over the ground on what that has left.
- From 1.5 to 30 m up and from 0 to 20 m/s it stands on its skids again, ten of ten, 0.29
  to 0.37 m/s down and 0.9 to 1.2 along as it touches, its head at 0.65 to 0.82 of its
  speed; and at eight moments of its show, eight of eight.
- The fin is held to the wind by its lift, span over chord; the tail's blades sound no
  more, and the belt turns on.

## The sides

Two prints 10 mm thick, 196 g each, shaped by eight loads (`heli_plate.py`, the
robot's optimiser): 8 g up the mast and its bending, a hard pitch, the tail's
101 N, a landing on one leg, the packs at 20 g, a stalled servo. The outline as
it is laid, solved anew, carries each 2.0 times or more (`--laid`).

- The legs' edges are kept, 10 mm broad: left free, the optimiser drew each leg
  as one thin strut.
- A side is one voxel through: conjugate gradients took 26 s a load case where
  one sparse factor takes 0.4 (`topo_solve.moved(thin=True)`), 4e-6 apart.

## How it swings

By finite elements, the sides as thin shells, the boom, the mast and the bows as
beams, the rest as masses, held by nothing: 45, 48 and 61 to 70 Hz. The two
blades beat twice a turn, 73 Hz, over all three.

- A boom reckoned alone, its root held stiff, misled: 67 Hz for the 40 x 38 mm
  tube, 94 for 50 x 48. With the sides that hold it the broader one swings at 62,
  nearer the beat, and shakes the tail three times as much.
- A power line's damper hangs under the boom's end, two M8 nuts on arms of urethane, laid to
  the swing the beat comes nearest, 68 Hz.
- Out of its funnel the frame goes over at 12 rad/s and rolls at 11, and being long
  it comes round by that alone: that took some 40 N m of the tail's 90, as much as
  the turn it was asked. Both together asked 0.80 to 0.87 of its pitch in six airs.
  The smooth target now asks of the tail what the frame leaves of its share
  (`airframe.YAWS`): 0.60 to 0.63, and a gust that had the tail at its stop on the
  dash back leaves a third over.

## The canopy

A head with flat panes that ends square round the eyes' dome, a hood behind the
mast on quarter turn fasteners, one of them upright so that it cannot shake loose
into the rotor. The bubble snaps on two sprung buttons.

- Flat between its sections, eight sides each: every pane is a flat print of clear
  polyetherimide in an L shaped rebate, and the kernel builds the shell in 10 s
  where a lofted one took minutes.
- One filament a print. The hull is grey ASA, the frame black carbon filled nylon,
  the ring round the dome orange PETG; a wing's mark is its first layer.
- Hollowed by several near parallel cuts the shell came out inside out: one cut.

## The leads

Twenty leads, each from one terminal to another (`heli_wired.LEADS`).
`heli_leads.py --write` lays them by what they need (`banded.py`): a field of
distances round all parts, 0.8 mm fine, each lead an elastic band pushed out of
them and off the others, all at once.

- What it asked first was not a better line: the servos' plugs stood in another
  order than their leads came down in, and the supply's pair had no hole through
  a bridge.
- Every size in it that comes of a division is held to a most before any memory is
  asked: a place that is no number, a step of nought, a line told in um.

## The eyes

The heliquad's stereo camera, servos and dome (`docs/findings/heliquad.md`), their
axes crossing 260 mm ahead of the mast: there all that turns goes by the packs
with their deck over it. Under the deck, as the ball before it stood, a sight 60
degrees up met it, and the dome asked for a nose 20 mm over the ground.

- The dome goes off with the bubble; the servos stand on the frame, on a wall
  screwed to the ends of the deck's own. No wire goes to the bubble.

## The law and the floor

The helicopter learns in flight what its cyclic gives. In the pad's ring the blades' tips
bear on the floor all the way round, and that push was told as the cyclic's: in
nine airs the law came to think it 6 to 28 % more or less than it was. In a row
that skims it learns nothing now, and is 2 % off at the most.

## Prints and room

- One set of rules for every craft's prints (`craft_prints`): every corner broken,
  none asks for a support, each on a bed of 250 mm.
- What hangs is told by how far it is from what bears it, bridged over 7 mm at the
  most. Told by how broad the patch is, as first, ten had passed: a hood's gills
  at 48 degrees, a hole's flat end 33 mm long in a 2 mm skin, a yoke's rim begun
  in the air, a tray's walls a millimetre off the bed. A window ends in a point.
- A face bears what hangs beside it where the solid goes on under their edge, or the
  bed does: an angle between two faces. Read off the third corner of the triangle
  beside it, one wall with a window was a bridge of 40, 20, 4 or 2 mm as its faces were
  cut, and a Mac, that cuts one the other way, was the first to say 12 of the bubble.
  Seven prints of two crafts had passed so on every system: a scoop's hole, its point
  under the canopy's slanting middle and not over its own, 48 degrees on one side; a
  yoke's rim and its strip, 18 mm broader in 15; the roots of the heliquad's pins' eyes.
- `heli_checked.py` asks the kernel wherever two parts' faces cross. Tried without
  the shells, as it was first, it passed a hood with no holes for its wings'
  screws and one stud's head under a plate.
