# Findings: heliquad

The quad of variable pitch, 9.8 kg (`machine.aircraft.heliquad`): four coaxial
boards and their motors in one hull, a belt out through an arm to each rotor,
its solids in `tools/render/heliquad_*.py`. The quad of fixed propellers stands
beside it: [quad](quad.md). The helicopter's findings: [aircraft](aircraft.md).

## Rotor and drive

- Two bought blades of 385 mm, 43 mm of chord, on a 4035 outrunner of 250 rpm a
  volt as it is sold, through a belt two to one, their tips at 200 m/s; three
  packs of five cells, 3 Ah and 100C, in series. The motor has volts to spare at
  150 m/s and gives no more amps for them: turned faster it gives more on the
  same 90 A. A lap takes 8.18 s at 170 m/s, 7.98 at 180, 7.79 at 190, 7.64 at 200.
- The shafts lean 18 deg, the front pair's back and the rear's ahead, so at 28 m/s
  the front discs meet 15 m/s less air than the rear. What evens that is pitch and
  no pull: law and search took it for a load, cut the pull from 7 g to 4.4, and
  every lap struck the seventh gate whatever share of the drives it was laid on.
- In the hardest bend the rear pair carries nearly all, the front one is driven by
  the air. Aslant, up to half way from an X to a plus, the two are nearer: the
  nose, free, lies 35 deg off its way in the mean and saves 0.2 s a lap; its eyes
  look 60 deg to either side.
- A blade's servo is a tail's: 0.050 s and 1.5 N m for 0.070 and 0.9. On the
  slower one the craft was 0.4 m off the line it now holds to 0.2.
- A gear of two to one under two blades: one turn of a motor is one blade's
  place on to the next, so the board's angle sensor, absolute within a turn,
  knows where the blades stand from the first moment.
- The belt, a GT3 of 254 teeth 9 mm wide, a length that is sold, bears 208 N at
  the most, 1.9 times what its maker rates it for by the hour, as a helicopter's
  belts are run; it hovers on a tenth.
- Each arm lies in line with its own motor's pulley, 7 mm off its pair's middle:
  laid on that middle its belt went aslant and rubbed the tube. The craft is the
  same half a turn on, and a roll pitches it by 1.3 %.
- A blade is a beam bolted at its root: 1.34 swings a turn, bent up by its pull,
  held flat by what it is flung out with, and leant once a turn by the craft's
  turning and by its speed. That holds a turn back by 8 to 10 1/s and lifts the
  nose at speed. With 50 mm between disc and boom the show struck its own booms;
  there are 77 now, and 15 are left at the least (`heliquad.blades`, held to one
  marched round element by element: 2 % off).
- Two blades pass a disc's gyro moment on by their roots from none to twice its
  mean, twice a turn. The shaft is 15 mm, for a 12 mm one gave 5 mm at a tip.
- The two discs of a side lean 18 deg from one another and cross along one line.
  In step their blades are never nearer than 129 mm there; slipped by 60 deg 52
  mm, by 75 deg 16; they meet from 80. A tooth of the belt is 10 deg.
- Nothing but the motors' step keeps them so, and each pass of a flight looks how
  near they come, arms and blades bent as they are (`crossed`, 2 us in C). Where
  blade meets blade they break, and the craft falls.

## Frame

- All of it is printed but the tubes: the arms are four half metres of 45 (41)
  mm as they are sold, uncut but for one saw's cut in the inner end, the skids
  two of 12 (10). On 40 (37) a hub gave 10 mm in the hardest bend, on these 6. The hub stands where that arm and that belt have it.
- Two barrels closed all round bear the drives, a hatch closes the pack's bay: a
  whole turn's moment twists them 1.9 deg from arm to arm, 14 with the hatch
  off. An open box, reckoned by hand at 1.6 to 1.9 deg, gave 40.7 by its
  elements: its warping is not held.
- Tips at 200 m/s for 150 took the same pitch of a turn from 75 N a rotor to 155,
  and the barrels of 2 mm to 3.4 deg and 36 MPa. The show uses 70 N of it and the
  laps 108: a turn is 114 now, 3 % over what its loop asks, and the walls are 3.2
  mm, 3 % under the 2 deg they may.
- The hatch and the four plates are shaped by what they bear and pocketed for
  the rest: the hatch weighs 62 g, bears 5.6 times its load and is as stiff as 2.2
  mm of bars at 45 deg. A pocket in a plate takes of the twist too: it held its
  1.7 deg once the turn's shear was a load of its own.
- The craft stands on two arches from skid to skid, a helicopter's bows, thickest
  amid and thin at their feet, that spring as a leaf does. Straight legs 9 mm
  thick broke as it fell 11 cm on a hard floor, these stand 31 and give 7 mm at
  1.5 m/s (`heliquad_gear.landed`); open under the belly, they let the pack's
  scoop breathe.
- The worst corner of any print stands under 21 MPa of the 27 that four walls
  and a gyroid's fifth bear across their layers, with a room's water in them.
- The kernel that joins the solids left a housing's tower out, where a ramp ended
  on that cone's own round, and called what was left a valid solid: no bearing at
  the shaft's upper end. On an Arm it drew the tower, and so found the lever
  in it. What two bodies join to is held by their volumes now (`summed`), and a
  bearing by what stands round it; of two thousand joins that one was wrong.
- The arms give in flight as the board's heat does in its observer, by a few of
  the elements' own swings: 24 at the four hubs, 21.4 Hz the slowest, 18 of them
  stepped each pass and the rest there at once, 17 us a pass. A roll at 25 rad/s
  leans every disc 5 deg by its own spin, 44 N m, each against the one beside it,
  and of that none is left for the craft; of the air's hold on the blades all is,
  137 N m. What a hub gives comes back to its rotor:
  the thrust goes along with a shaft that leans, the disc meets the air it is
  moved into. The show and two laps are flown within 11 mm and 4 deg of a stiff
  frame's in still air, and in no air is anything struck.
- What its swings sound of themselves, its barrels' skins and its arms, is 29 dB(A)
  a metre off at the most, a whisper beside four rotors: not played.
- Leant so, a blade's tip passes the other rotor's housing by 39 mm, 63 as built.
  A side's blades pass 129 mm apart as built, in step; a roll takes that to 84 on
  the one side and 168 on the other. Slipped by the 15 deg the rotors part at the
  most it is 76, and they meet from 80, leant or not.
- A tenth of a gram between two blades shakes a hub 0.1 mm at their 75 turns a
  second, 2.2 g. The helicopter's damper, 12 g an arm, takes nothing of that and 60 g
  a quarter, for no arm swings there by itself; with the whole frame damped five
  times as much the course is flown the same. Balance the blades.
- What a printer bridges is a window's breadth, not its wall's: judged by how
  broad a hanging face is, thirty straight heads went by, a wall 2 mm thick over
  40 mm of nothing. A round chamfer's facets lean a hair past its 45 deg.
- A print is what is drawn in a filament's ink: by how a name begins, the hatch's
  two steel pins with their rings and the mouth's four screws were judged as prints.

## Air and heat

- What holds a board's current back is its shunts, not its switches: the sink
  stands on a glued block on each, and the board's own reckoning of its heat had
  no such way, 8 K/W down the laminate where there are 3.8. An even 59 A filled
  them to 0.83 of their room in 18 s and 79 A were left; now to 0.56, and 72 A are
  borne with all 90 there for a peak (`thermal_app.c`). More air does little: twice
  the wind took a hundredth off.
- A motor's turning bell has six windows, open ahead and at its rim: a plain
  radial fan. The grilles in the belly lie under that rim: a leaf each, flush, its
  slats leaning in (`louvred`), printed on its outside. Outlets twice as large
  gave a twentieth more air: the way in and the fins hold it.

## Eyes

- A stereo board as bought, 85 mm wide, on two micro servos; their axes cross in
  the middle of a dome camera's spare dome, 100.6 mm. Nothing that turns comes
  farther than 47 mm from there, and the glass lies alike before the lenses
  wherever they look.
- Behind flat panes in the hull's own facets the two lenses looked through
  different ones, each shifting the picture its own way: no depth to be had.
- The two lenses are 60 mm apart, their pictures 66 px of what is a metre off and
  less by its distance, matched to 0.08: a gate is told to 0.12 m at 10 m, to half
  a metre at 20, to a tenth of the way at 83. The camera's picture says so, and
  of the ground amid its sight where there is no gate. Outside either eye's 73 by
  50 deg nothing is told.
- A servo turns 667 deg/s and the craft up to 1 400: in a flip the frame carries
  the sight along. No motor rolls it, the picture is turned as it is read.
- A flat ring made the nose a plate with a ball on it. A bezel holds the dome: a
  facet from each of the hull's up on the glass, 3 mm ahead of its middle beside
  it, 8 over and 14 under. Level and up to 40 deg aside both eyes keep their whole
  picture, and wherever they look one of them does.

## Law

- A turn is made by the shafts' lean and by the rotors' drag. The two add only
  where a rotor turns against its shaft's side (`heliquad_form.way`): drawn the
  other way round, the machine as built had taken the one from the other.
- A pitch's moment pushes the frame ahead by 0.14 m/s^2 a N m, its shafts leant.
  Upright that helps the lean; on its head the craft goes the wrong way first, a
  zero at 12 rad/s inside the place loop's 6 to 11, and it swung 19 deg either
  way at 1.7 Hz for good. Held is the point 7 cm from the middle that is not
  pushed (`airframe.PUSHED_M`), no gain changed: a push dies out in 0.8 s either
  way up, and the show stands 0.07 m off its line where it stood 0.13.
- A stiffer attitude loop asks more of the pitch than the drives follow: a whole
  tilt at 9.3, 12 and 16 deg of miss parted a side's rotors by 77, 56 and 42 deg
  at the most in seven airs; held at the point that is not pushed, by 15.
- Bent blades hold a turn back, and the moment that makes that good pushes the
  frame too, by its speed. Left in, a push on its head grew to 20 deg either way;
  taken out of the speed the law steers by, it is still again in a second.
- One electronic shaft a side: a roll loads the whole of one side, and on one
  shaft for all four it parted the pairs by 77 deg. The shaft waits for its
  slower rotor and trims each by 120 rad/s a rad: on 45 a shuttle's stop parted
  them 72 deg, on 120 by 20.
- A rotor turns with 1.5 N m s, and its blades' load goes from none to 3.5 N m in
  40 ms. On a helicopter's loop, 3 Hz, a side's two parted 90 deg in the course's
  second bend. At 16 Hz, its ask let change by a drive's whole torque and the
  load told ahead by what the law asks (`shaft.Shaft.fed`), they part by 26 at the
  most. Told the plant every 20 ms and not each pass, the same load threw it off as
  well: the drives' own pass takes it now, in C (`world_drives_pass`).
- What leads the step is each board's own position sensor, the magnet on its
  motor's end (`shaft.Placed`). The drive's observer counts the same turns: where
  the sensor parts from that by 0.35 rad the count leads, and a show with one
  stuck is flown whole, 4.6 deg out of step at the most.
- A dead drive counts nothing. Where that told its sensor for broken, the rotor
  beside it was led into its blades: there the sensor is believed.
- The page's angle was a motor's speed at each pass's end times the pass. Kept in
  step by that, the motors themselves went 42 deg of a rotor apart in 12 s of the
  show, and nothing showed it. The angle is the plant's shaft now: 3 deg at the
  most in the show, 26 in 24 laps' hardest bends.
- Let out of step (Y on the page) a side's two stay near until the first hard
  figure loads one more than the other, 6 s into the show, and meet there.
- Short of torque a rotor sinks, a slower one asks more pitch, and that loads it
  more: on a tenth more margin 92 % of its speed is the least where it was 85.

## Blades on the pad

- The simulator's contact held back what else the craft did: with a tip in the
  floor it stood on that as on a foot. A turning blade gives: 14 N a rotor 26 mm
  deep, by what it is flung out with, damped by a sixteenth of its Lock number
  (`heliquad_blocks.grazed`).
- With a tip on the floor the law's counter moment pushes the frame aside, and
  the place loop leant it further into the floor, twice as far every 25 ms. On
  its head a line's lean is held to what the tips have left to the floor over
  their reach: 0 strikes in 17 airs where 17, the tips on the pad for 1.6 s.
- The floor bears weight, and the push observer took that for wind: the thrust
  was given up for it. The estimates stand still while the tips are within 3 cm.

## Show

- One line of 48 figures, 52 s, solved whole for what the drives hold
  (`tools/sim/heliquad_lines.py`): two accelerations a figure, their six numbers
  found by Broyden's steps on the line's own equations. In seven airs nothing
  struck, 0.29 m off at the most. A figure that misses its place is refused: a
  funnel that never closed was kept 0.7 m off and flown so.
- A tic-toc begins at the end of a swing: begun at its middle its thrust threw
  it aside from the first beat, 5 m in 2.2 s. The swing's middle leans as far
  over as takes back what is left.
- A funnel of 3.8 g took all the drives had, and nothing was left to come back
  to the circle by: 2.9 g, 8.8 m/s round 2.9 m.
- Flips whose axis the nose goes round (chaos) take pitch for the turning: at
  two rounds in 2.2 s 0.83 of it, and the craft fell 6 m; at one in 2.6 s it
  stays within 4 m.

## Course

- Two laps of the sixteen gates in 17.3 s from the pad to the stand, 7.8 s a lap,
  33 m/s and 7 g at the most, where the quad's own way of laying it gave 21.5 and
  9.9 and a 700 class helicopter takes 22.6. On its four boards 24 airs of 24 are
  flown whole, gusty and turbulent, 0.21 m off the line at the most.
- The line is sought by linear programmes (`tools/sim/heliquad_race.py`): places,
  axis, pull, nose and each span's own seconds are unknowns, and what each rotor
  gives in its own air, its blades' room over its boom, how fast its pull may
  change, how hard the nose is turned and what a board bears in heat are bounds,
  each straight near the line. Nine tenths of a lap lie on the drives' bound.
- A line of the least time has nothing left for a gust. On 7 to 10 % less than the
  drives hold it struck the house behind the hardest bend in one air of eight: 6
  m/s down on a craft at 7 g take a kilowatt a rotor. Each rotor is left its
  drive's whole pull in a gust of 4.5 m/s up its shaft, for 0.2 s a lap.
- Between two nodes 50 ms apart the cubic dipped to a quarter of the pull either
  had: no span is over 1.25 of the mean. Seconds kept to a microsecond shook the
  axis 3 deg over nodes 20 ms apart at 34 m/s: they are kept to a nanosecond.
- What goes through a gate aslant sweeps its reach over the cosine: told only
  where its middle goes, the craft struck one in 41 airs of 41.
- Flown by rows of place and speed it struck the first gate in rough air. Told its
  line whole, 12 ms ahead for its servos, and leant for a miss by the pull that is
  coming, not the one it has, it keeps to it.
- A miss is steered back by the pull there is: the line keeps 0.9 g over the
  crests.
- A line of the least time leaves its pad on all it has at once: its clock comes
  to its pace over 0.36 s, and the thrust and the frame come up with it.

## Held still

- `tools/dev/crafts_held.py` tries the solids at a commit that changes them: 280
  pieces, none in another at rest or at the ends of their ways, no print that
  hangs or is left with a sharp corner, no bare pole within 1 mm of another's.
- A figure's worth of memory: the kernel's work is shared out to processes held
  to 3 GB each; a broken solid or a mesh out of all proportion is refused before
  the elements or the flow ask for any (`cad.sound`).

## A rotor lost

- A rod, a drive or a rotor's blades broken as the craft flies (B on the page,
  `Heads.lose`), nobody tells it so. Three signs do (`watched`), of what each
  board has: the craft is thrown by what its four rotors do not turn it by; that
  rotor's drive turns nothing, or hunts as only a motor without its rotor can; its
  board's own instruments rattle. The part and the rotor are named in 10 to 40 ms,
  and in the show and the laps, in rough air, nothing wrongly.
- What knocks about throws the craft too: with a rattle for a sign of its own a
  belt that lashed at one rotor was told as a rod broken at the one across.
- Three rotors hold lift, roll and pitch, whichever is lost; the nose is left
  (`limp`). A rotor whose rod is gone turns on in step, its two blades free: they
  lie flat and bear as air comes up through their disc, for they are pitched
  about 0.275 of their chord. A hair further back, or with 6 g on their grips for
  3, they ran to their stop in 20 ms, 350 N on one corner.
- One whose drive is dead is turned by the air, 0.3 to 0.6 of its speed in 5 m/s
  from below, and its motor with it by the belt: so that board still tells how
  its blades stand, and the rotor beside it is led by that, clear of them.
- Bare, a corner bears nothing: the craft turns at 15 rad/s about an axis leant 6
  deg, so that the rotor across bears too, and holds its height so.
- A belt gone, nothing tells how that rotor stands. A side's blades cross, and
  meet 0.18 s later, 80 deg out of step. Reckoned by its own drag alone the rotor
  beside it was led clear of it for 2 s: one hundredth of drag more or less, or
  four thousandths of its speed at the start, takes that. No way home, then.
- The way home goes over the trees and ends on the show's pad, for a gate stands
  over the course's. A free or a bare rotor needs no height for that. One the air
  turns does: from four metres and more the craft stands at home or on the way
  there, from two in a figure it strikes.
- Down, a rotor that nothing drives would turn for a minute yet: the four press
  the craft on the floor with 40 N each, that one's pitch brakes it in 1.5 s, and
  the one beside it goes down in step.
- A motor that has lost its rotor has a fifteenth of the inertia its loop was laid
  for, and hunts at 90 A till it is let go.
