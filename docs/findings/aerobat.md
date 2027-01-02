# Findings: aerobat

The 3D monoplane on two boards (`machine.aircraft.aerobat`,
`machine.aircraft.wingborne`); the helicopter's and the ornithopter's, and their
motors': [aircraft](aircraft.md).

`machine.aircraft.aerobat`, `machine.aircraft.wingborne`: a 1.40 m, 2 kg 3D
monoplane (wing 0.346 m^2 derived from `aerobat_form`, 58 g/dm^2; 0.016 m^2 of
parasite drag; a 17x8 propeller; a 0.671 m tail arm derived from `aerobat_form`
with a 0.046 m^2 stabiliser and a 0.035 fin; a fuselage 0.14 m deep, the form's
0.157 m^2 of side; inertias 0.078/0.044/0.104 kg m^2) on a taildragger's wheels
(0.26 m legs, the prop clear when level, the nose 12 deg up at rest).

- A 64-inch 3D plane's wing: on 1.30 x 0.26 m (59 g/dm^2) the aerobat stalled at
  9.4 m/s and turned on 32 m at 14 m/s; on 1.60 x 0.32 at 7.6 m/s. One size with
  the others on 1.40 x 0.28 m: the 9 m turns of the aerobat's opening asked a CL
  of 0.95 of the wing's 1.1: the aerobat ran wide and came to the knife 14.2 s
  on where 5.1; on 11 m turns 5.5 s.
- The aerobat's propeller a 1.4 m 3D model's 17x8, fixed, run on speed (static
  CT 0.08, CP 0.04): 477 rad/s and 321 W hovering, 455 and 136 W at 12 m/s, the
  top 776 rad/s on a full pack's 63 V, 2.65 g; the thrust none at 1.05 of the
  pitch speed. The aerobat's surfaces in the slipstream, `0.5 rho v^2` along the
  nose and the thrust over the disc (`slipstream`): as quick hovering as on the
  head governed at 365 rad/s, 0.85 of that at 12 m/s, 2.2 at 20. That head on a
  pitch had four 16x14s' thrust, 7.5 g; the 16x14 grown to 20 in, 2.5 g on 60 A.
  Idled through a waterfall's top, the aerobat read 5 Pa at the tail where a
  hover's 97 and fell 4.5 m, belly up: the propeller is held for 0.7 of the
  surfaces' throw (`AUTHORITY`). The aerobat's routine lands in 9 airs of 9
  where 7, the course in 8 (gate 2 at seed 3) as before.
- The aerobat's page on the 17x8 turned by the boards, the air's tour from six
  seeds, 400 s each: 47 crashes where the suites' ideal rotors had none - 30
  waterfalls, 15 knife passes, 2 prop-hangs. The aerobat's propeller turned
  within a few rad/s of the ask: no lag; a tumble lost 2.5 m where 2.2. Gusty,
  the aerobat's figures higher by `GUST_S` 0.6 s of the law's gusts - the swing
  of the law's own wind about the 5 s mean past 0.3 m/s, the noise in still air
  0.10-0.17 -, the knife pass too; the waterfall one tumble from 6.0 m; the lap
  at 16 m/s, which the pack sagged to 48 V holds (at 20 the 17x8's top of
  600 rad/s could not, and the aerobat hung nose-high at 4-9 m/s into the
  pylons): 2 crashes in the 2 400 s, gates 2 and 6 in gusts.
- The wing bears the weight at 10 deg at 9.3 m/s (`Wing.rotate`). The run: on
  the aerobat's wheels at 1.2 g, the tail up at 0.4 of that speed, rotated at
  that speed no further than at rest, the nose 22 deg up once the wheels are
  off, 1.5 W of lift; airborne at 0.85 m, the hover's spot laid where a brake at
  the lean ends. The aerobat stands 13.1 m short of home on the runway
  (`RUNWAY_M`).
- The wing's lift across the air and drag along (`Wing.lift`, the planner's
  twins `se3mpc` and `mppi_plane.c`): along the back the lift was a drag of L
  sin a, and level at 12 m/s and 9 deg the thrust bore 0.39 of the weight;
  across the air 0.24; on 0.010 m^2 of parasite drag (the fuselage's front and
  the gear; 0.03 was three times a 3D plane's) 0.15. The thrust gives along the
  nose what the wing does not.
- The aerobat's own moments trimmed always (`Wing.trimmed`) and known to the
  spin observer (`aerobat.observer`): untrimmed, the stabiliser's 1.9 N m at
  9 deg held the angle 2.6 deg short with a 0.1 m/s sink; trimmed and left to
  `turn_hat` as well, the aerobat held 2.5 deg over and would not come down the
  final. The wing's damping trimmed as the aerobat turns: 3.5 N m a rad/s at
  17 m/s, a roll onto a side at 15 deg/s.
- The wind read through the wing too (the wing's Jacobian in the wind observer):
  on the drag's alone a hover's push came out 6 m/s of wind in still air, and
  wing-borne none was read; in gusts now 0.5-1 m/s off, a second behind. On the
  wing the aerobat flies the air's speed (`Core.plan`): on the ground's 14 m/s a
  7 m/s tail stalled the aerobat in the course's climbing turn.
- Wing-borne (nose first at the wing's speed, `Core.wingborne`, on the aerobat's
  air in the plane of symmetry whatever the pitch, none past 60 deg off the
  nose, and on the horizontal airspeed so a vertical climb stays on the hover's
  law) the nose goes on the air and over by the angle the wing needs for what is
  asked across the path, solved across the stall blend up to 15 deg, the back
  rolled to that; no thrust pulled back nose first (a coast to the apex). On the
  aerobat's air along the nose the share swung 0.4-1.0 with the pitch the share
  set, 6-35 deg at 2 Hz, from a hover into the circuit at 8 m/s.
- The aerobat speeds up on the propeller's sphere and turns on the wing's
  (`Core.plan`): held to the wing's under the stall's speed, hung nose-high at
  7 m/s from a hover into the circuit; on the propeller's, 12 m/s through the
  air in 1.5 s, the pitch 8-9 deg.
- Flown, not forced: on the wing the aerobat's height loop no quicker than
  `PATH_POLE` over the climb's lag (`path_pole`, 1.4 rad/s at 12 m/s). On the
  hover's 6.4 the aerobat swung the pull 6.7 m/s^2 at 1.8 Hz in a 1.5 g turn
  over 10 cm, the angle 6-26 deg, past the stall; on the hover's past 0.5-1 m
  off, so again off the hoop. With the aerobat on a side the hover's: a tip
  touched at 0.45 m on the wing's. The aerobat's push over `PUSH_S`: dropped, a
  turn's lift 14 % short sank the aerobat 1.2 m. The aerobat's take-off climbs
  no faster than the height loop stops (at 12 deg the climb rose 1.3 m over the
  lap's line into the limbo 30 m on), the heading turns no faster than the lean
  (at the line's 115 deg/s, the nose at 64, the pull ahead asked against the
  nose: a stall into the house). In the air grown and subsided ([air](air.md)),
  six tours of 400 s: 3 strikes, gates in gusts, where the committed law's 7;
  the aerobat's circuit's pitch 1.4 deg about the 1 s mean where 3.1.
- The opening: the run climbs out on the wing to 3 m; a teardrop at 2 m (45 deg
  out at 60 deg/s and 14 m/s, 4-9 deg, a leg of two turn radii, 225 deg back)
  lays the aerobat on the runway's line the other way; a line-up at 0.52 m and
  20 m/s, a roll onto a side (`knife-in`), the knife-edge back down the runway
  (`knife_pass`), a pull-out on the wing, the prop-hang. Over the runway, 12 to
  -21 m along at 19.2 m/s, the nose 11 deg over the path, the wings within
  16 deg of upright, the lower tip 0.023 m over the runway median and 0.018 at
  the lowest, 1.1 m off the centreline at most. At 12 m/s on a 0.08 m deep
  fuselage the nose stood 39 deg over the path and the wings leaned back as far;
  at 70 deg/s the teardrop stalled at 18 deg.
- With the aerobat on a side (`plane`'s `knife`) the attitude is rolled a
  quarter turn about the nose and the side plate bears what the wing did, at the
  slip `tan b = need / (rho S v^2 / m + along)`: 11 deg at 19 m/s. The fin's
  weathervane, 4.5 N m, takes 65 % of the surfaces' boosted reach; left to the
  law's 33 N m/rad (no `Wing.trimmed`) the aerobat held the slip 8 deg short and
  the tail sank 3.7 cm in 1.8 s. At 18 m/s the weathervane passed the reach and
  a tip struck. The airspeed latches the aerobat wing-borne, the nose's share
  being cos b. The sampling MPC (`plan` 1) flew nose-high at 7 m/s: the law
  flies the aerobat.
- Nose first the aerobat flies a speed, not a place (`Core.plan`): chasing the
  spot along the path, the aerobat lagged the teardrop's turn by 12 m and the
  line-up ran to 18 m/s to catch up. On a spot laid on the aerobat the teardrop
  holds 13.8-14 m/s and the final glides on the centreline at 11.5 m/s, where
  the final swung 35-80 deg at 10-16 m/s.
- Low the aerobat lines up on the runway's way nearer the heading (`lined`), a
  hover up the runway, no faster than the lean turns the aerobat at speed: at
  2.4 rad/s the line-up stalled, 27 deg at p90. The course's grid heading is a
  hover's: crossing gate 0 at speed the aerobat swung the pass 55 deg and a tip
  struck.
- The pages watched by a spectator beside the field (`show_quad.watch`): the eye
  where the spectator stands, the gaze 0.15 s ahead of the craft filtered over
  as long, the lens framing the craft by the drawn radius a third of the frame
  high over the horizon - the horizon's claim fading from 20 to 45 deg up: kept
  at 60 the claim held the burn at an eighth of the frame -; the chase on the
  course's laps only. `lined` read any line as the course: the aerobat's opening
  chased the whole routine on the course's 1.5 g sphere with the gates up, 33
  rows of 33, now 5.
- The helicopter's and the ornithopter's figures at 4 m where at 8, full tilt
  1.4 s where 2 - the burn from 15 m where 22 -, their sweep past the spectator
  at 12.4 and 11.0 m/s, 1.5 m up; the ornithopter's dive attack's tumble 0.8 s,
  at 1.2 from 4 m the catch dipped to 2 cm (now 1.7 m). The four pages watched
  from one spot by the runway's middle, each craft a quarter of the frame: at a
  third the quad stood too near at the start.
- On the deck, each figure's lowest point - skids, blade and prop tips, wings,
  tail - 0.2-0.5 m over the runway, off the drawn frames and the rotors' swept
  rings: the hover at 0.3 m, the orbit 0.45, the high 0.75. The helicopter
  inverted at 0.2, the disc 0.12-0.13 m over the runway still and in six winds;
  the inverted pirouette climbs to 0.95, where from 0.55 the tic-toc after
  brought the tips to 0.12. A tumble starts high: the ornithopter's wing-rock
  and slash at 2.4, the slash 0.33 over at the foot; the helicopter's chaos fell
  1.3 m from 2.4 and struck from 2.0. The quad's roll and flip over a 0.7 s toss
  at 2.0-3.0 m where 3.3-4.9: tossed 0.6 s the catch dipped to 0.55, 0.5 s to
  the floor; spent mid-roll the quad strikes, at 0.7 s as at 1.0. The Extra
  hangs at 0.9, the tail 0.33 over, the high 4.5, the knife pass's tip 5 cm; the
  circuit at 1.8 - at 1.0 struck in the tour's turbulence.
- The air and the ground at the floor (quad.md's air): the helicopter holds
  inverted at 0.2 on 0.21 collective where 0.27, the floor bearing a quarter of
  the weight. In six winds over 250 s the quad struck none, twice without the
  floor's air and ground, both spent: in the 0.45 m orbit in a changing wind,
  leaning 30 deg at 3 m/s onto the floor, and in the roll; the helicopter once
  and the ornithopter twice into gate 7. In 36 turbulent seeds two each, three
  and one before the deck; without the floor's air and ground the ornithopter
  struck the floor once.
- The crossings were laid for the quad's own misses: on them the helicopter
  crossed gate 7 0.4-0.5 m right and 0.3-0.45 m low, into the gate off the pad
  in still air at 2.0 g and in turbulence at 1.75; through the gates' middles at
  1.5 g, held within 0.22 m of gate 7's in six winds. `course.braked` had
  planned any line on the course's bends - the sweep's among them.
- Each rotary craft now plans the course on what the law's corrections leave
  (`course.correction_reserve`, `course.craft_sphere`, `course.craft_card`):
  4.63 g for the quad (`PULL = 0.4631`, 12.49 / 12.51 s), 2.70 g for the
  helicopter (`HELI_WAYS`, 18.24 / 18.06 s) and 3.05 g for the ornithopter
  (`ORNI_WAYS`, 18.08 / 17.88 s), using per-craft inflow ceiling, drag, attitude
  swing and lead; all three complete 49/49 ideal winds (still, 12 kept and 36
  turbulent) plus live-board runs with 0 strikes. Previously, shared `TWIN_WAYS`
  at hardcoded 2.2 g inherited quad's inflow (`42.0 m/s`), swing and drag,
  saturating collective and striking above 2.5 g.
- The spectator 10 m beside the runway, each craft framed at 0.4 of the
  view's half, 0.3 at the least under the horizon's claim: from 14 m at 0.25
  and 0.12 the four drew 33-52 cells of a 100 x 36 page, the helicopter 33;
  now 58-98, the helicopter 58. At 0.2 the least a snap roll drew 47 cells
  of the page's 50.
- Close to the runway, a spectator 14 m off: the card within 62 m of the
  spectator where 105, the 3D figures within 23 m, the circuit at 3.5 m where 9,
  the burn from 31 m (44), 92 s (124). The opening's turns on 8 m, or the run
  6 m, bled the aerobat to 4.5 m/s; rolled onto a side over 12 m the wings swung
  23 deg off upright; the teardrop flown as timed turns ran 54 m out and 19 m
  beside the runway, the prop-hang then walking 50 m home in 15.4 s - laid, the
  teardrop hands over 1.5 m from home.
- The airfield (`machine.aircraft.airfield`): the trees 85 and 100 m off the
  runway's line and 165 m along, a teardrop's 64 m across at 14 m/s; the gates
  stand only on the course. The course, a lap of 543 m at 14 m/s airspeed on
  27 m turns: an air gate, a limbo bar at 2.8 m, a hoop at 10 m at the far
  turn's top, a slalom of three pylons 4 m off the line, a knife gate twice the
  wings taken with the aerobat on a side 4 m/s faster - one line of arcs a metre
  apart, flown and drawn. Flown by L1, a point 1 s ahead (`2 sin(eta) / T`):
  calm, every gate within 0.4 m, 38.2 s a lap; gusty, within 0.7 m, down 9.5 m
  along the 16 m runway and 5.7 m off the centreline (unsteered). On the tangent
  crabbed over a second (`lined`) the aerobat passed the hoop 3.9 m off in
  gusts; a slot of 1.5 m, narrower than the wings, 1.6 m off.
- The tail is destabilising tail first, by the physics: the burn's 12 m/s tail
  slide turned the aerobat over and onto the floor at 8.8 g. The aerobat's burn
  is a parachute at 4 m/s (`parachute`, the floor 0.74 m: the Extra's rudder
  hangs 1.0 m under the middle in a prop-hang, the quad's 0.1 m sat the Extra on
  the tail).
- Full tilt to 14.0 m, 18.7 on 7.5 g, the aerobat's tilt within 1.7 deg; the
  parachute held at the floor's 0.74 m.
- A propeller pulls one way (`f_des >= 0`): the inverted hover, the flat spin
  and the lomcevak are gone from the aerobat's card; the waterfall's two tumbles
  fall from 5.0 m to 0.56, caught there. Wing-borne is not a dive (`DIVE_M_S`):
  nose first down out of the waterfall the law followed the air into the floor.
- The landing: the circuit and the final laid lines flown as the lap is
  (`airfield.CIRCUIT`, `APPROACH`), the course's off the last lap: up the
  runway's line, slowed 1.5 m/s^2 to 12 m/s by the first turn 20 m along, round
  to the near side on 20 m turns 1.8 m up, the final a glide of 0.035 to 2.5 m
  past the threshold, 11.5 m/s into the flare at 0.22 m. On 12 m turns at
  12 m/s - 12.3 deg of the stall's 15, the angle swinging 6-27 deg in gusts -
  every gusty course stalled in the last near turn and hung on the aerobat's
  propeller down the final at 2-9 m/s; on 20 m, 9.6 deg, no final of 13 past the
  stall, the circuit 0.3-1.0 s. At 10.5 m/s turns at 50 deg/s had asked CL 1.20
  past the stall's 1.10; the far side's gates stood 1.3-2.9 m off a 20 m turn.
- The flare: throttle closed, the nose up as `1 / v^2` through the air to 16 deg
  (`HARRIER_RAD`), the aerobat's sink the height over 0.5 s, 0.15 m/s at the
  least; the roll-out tail up, down on slowing, the tyres gripping across at 0.8
  of the load, 2.35 m/s^2 along. On the ground's speed a 1.1 m/s tail wind left
  the aerobat's lift 16 % short, a touch at 0.34-0.50 m/s; held off at 5 cm to
  the stall: a float of 12-38 m. Still air: a touch at 0.22 m/s and 11.0 m/s,
  0.04 m off the centreline, stopped 8 m along. Gusty, a 1 m/s tail wind on the
  floor: 13 of 13 at 0.11-0.22 m/s, 0.19-0.68 m downwind, stopped 15-22 m
  along - past the strip's first end at 16 in 10; the end now 30. Of the 13
  gusty touches five land 0.50-0.68 m downwind of the centreline: the line's
  crab eased out under 0.2 m, the aerobat's float drifting in the floor's 1 m/s
  crosswind.
- The landing, softer: flared from 0.40 m with its sink the height over 0.8 s,
  its nose let down over 0.8 s once its wheels are on, not by how near the
  floor it is: the last centimetres let go of the lift at once. In twelve airs
  it touches at 0.15 m/s in the mean and 0.20 at the most, 0.23 and 0.46
  before; its bank 0.8 deg and 3.9, 4.3 and 11 before. The aerobat's weight
  comes onto its wheels over 0.8 s and they never bear more than that, 2.9 of
  it before.
- MuJoCo kicks what slides on it: a sphere with friction that goes at 10 m/s
  is given 200 N for a step of 2 ms some 14 times a second, its cone a pyramid
  or round. The aerobat hopped 19 times over 1.4 s of each landing. The wheels
  have no friction there now (`condim="1"`); what holds them back along,
  across and as they turn on the spot is `wing_substep`'s own, by what they
  bear.
- The aerobat's tail dropped 0.17 m at 1.4 m/s in every landing, however soft:
  let down under 4.4 m/s, where the elevator has 1.4 N m for the 1.8 its
  weight takes. Let down from 8 to 5 m/s, where that has 5.5 to 2.1, it comes
  to rest at 0.3.
- A propeller of a fixed pitch does not brake: the law turned its pull about
  as it rolled out, at 0.22 g, and it hissed 20 dB over the glide. The
  propeller turns with the air it meets now, 300 rad/s to its idle in 2.5 s,
  no faster than 140 a second; the wheels brake at 0.35 of what they bear, and
  the aim is 2.5 m nearer: it stands 3 to 4 s after, 27 m along at the most,
  the runway's end at 30.
- The aerobat's page flown whole, show, laps and both landings, in sixteen
  airs, struck the limbo bar or the floor in most of them on those legs, where
  the suites had flown 75 s of it and landings told true heights. Held on its
  brakes for its run-up its law was not stepped: it began on a heading of none
  and turned the aerobat 50 deg off the runway in 0.3 s, 15 m off the line at
  its near end. And its height is told 1 to 3 cm too high with its satellites
  lost a while: its wheels touched at 12 mm, it counted itself down at 10, and
  floated on them 40 m at 8 m/s; then their drag was read as 5 to 11 m/s of
  wind on its nose, its tail held up and its propeller turned for that till it
  stood, and the stick, held back at once, dropped the tail at 2 m/s on its
  own hull. Now the law stands on the brakes with it, a touch is counted 37 mm
  up, a landed aerobat holds the wind it had, its tail is down by the time it
  rolls 0.6 m/s, and the stick comes back once that is: nothing struck in
  sixteen of sixteen, 0.15 m/s as it touches (`test_its_page_flies_the_laps`,
  `test_it_knows_its_wheels_bear_it`).
- Legs that give: its wheels' contacts were stiff, 0.03 s to rest, and a craft
  put down at 1.5 m/s stayed where it came down. Each wheel stands on a spring
  now, as stiff as it bears, so that all sink as far: 11.7 mm as it stands
  (`leg_sag_m`), 4.6 swings a second as a filmed one's, damped by 0.08 as a
  carbon leaf on foam is taken to be and by the air over its wing by as much.
  MuJoCo gives a contact its own share of what it bears, its impedance: at 0.9
  a craft stood 1.2 mm into such a spring, at 0.05 as far as it weighs. In
  twelve airs it lands as it did, 0.14 m/s in the mean and no hop; down at 1.9
  m/s it is thrown 12 cm up for 0.3 s and comes down twice more, and over 2
  its propeller meets the floor. The legs hang longer in the air, so the
  aerobat levels its wings from 0.125 m and not 0.09: a low wheel met the
  ground at 12 deg of bank.
- Out of a turn: off a 15 m turn in still air the aerobat rolls past level 2 deg
  at 12 m/s, 6 at 16, 12 at 19; straight in gusts the bank spreads 12-20 deg.
- The wing stalls (`wingborne.STALL_RAD`): the airfoil's lift to 15 deg, a flat
  plate's normal force past 23, blended between, the plate's drag too; at 10 m/s
  21.5 N at 15 deg, 14 N at 45, 40 N of drag at 90.
- With the drag of a quad (0.15 m^2) and a 0.17 m^2 wing the aerobat could not
  reach the wing's speed: 12 m/s at the thrust's 0.85 g; the main wheels 0.15 m
  ahead of the middle, the elevator's 2.45 N m could not lift the tail (0.09
  now). The aerobat's rudder, the ornithopter's and the helicopter's hold at
  2-3x their loads.
- On the aerobat's instruments the knife pass at 0.52 m struck the runway in two
  draws of eight - a pull's tilt left the height 2 cm off -; at 0.545 m none of
  ten, the tip 1.8-4.6 cm over. On the 1.4 m wing at 0.47 m the aerobat's tip
  3.3-4.3 cm over, the wings 0.94 upright at the least; at 0.45 the tip struck.
  Full tilt's 0.2 deg of tilt on the 147 N left the aerobat 0.6 m off the spot,
  0.15 m/s off in speed, and the burn's coast - no thrust, and hovering, a row's
  5 m/s short of wing-borne at 9-17 m/s - leant 28 deg after full tilt against
  1.6 on the truth.
- The aerobat's figures one into the next, a stage change's most angular
  acceleration in still air: wing-borne carried whole over 0.4-0.6 of the share
  (snapped at half) and the wing's attitude eased in alongside, the teardrop's
  leg 133 -> 42 rad/s^2 and a turn's 96 -> 43; the yaw lined up low eased in as
  a row's turn and slide go, the run-in 159 -> 30; the plan turning the heading
  as the law does (the plan turned to the quad course's gate), the final 184 ->
  48, the pull-out 102 -> 13, the line-up 109 -> 76; the run's pitch by the
  speed, the lift 72 -> 49. The turn-out's roll at the stop is 108, the stunts'
  entries 150-276, the wheels' contacts 179.
- The aerobat's course on all the propeller has, 2.65 g: on 1.5 the climb to the
  hoop had 0.5 and the aerobat struck gate 2 in a gusty air of eight; on all,
  none in nine. The quad's on 3.6 g of 11.1, the line laid for that: on 5 and
  6 g the laps 12.1 and 11.3 s where 13.9, the ideal rotors into gate 0 in 4 and
  6 of 6, the boards none; on 7 g into gates 0, 13 and 14.
- The aerobat's turns on the wing's lift short of the stall, not the propeller's
  sphere of 1.5 g, which held turns to 1.1 g across: the course at 20 m/s on
  12 m turns (3.4 g, 7.6 g there to the stall), a 180 deg turn 1.9 s where 6 at
  14 m/s on 27 m; every gate within 0.44 m, the pylons 3.5-4.4 m off, the knife
  gate at a belly of 0.00. From 20 m/s the aerobat's final needs the 90 m the
  lap now starts short of the runway: from 56 m the aerobat floated 18 m past
  the strip, at 9.5 m/s ballooned to 5.5 m; the stop is 3.2 m short of the
  middle. The routine's teardrops at 18 m/s and 130 deg/s (4.2 g), the circuit
  at 100 deg/s; the turn-out's roll at the stop is 166 rad/s^2.
- The aerobat's opening a laid line (`opening.opening`): 12 m on from the lift,
  right a quarter turn straight into a left three quarters round on 11 m turns,
  onto the runway's line and down the line on a side at 19 m/s, the lower tip
  4-6 cm over the runway, the top to the spectator (0.90 toward the spectator
  abreast, -0.50 the other way round); a teardrop to the far side and up the
  line to the prop-hang. Flown as timed turns, the opening ended 22 m beside the
  runway at 6 m/s.
- With the aerobat on a side the span stays up, the wing bearing what is asked
  across: the gusty course's knife gate at a belly of 0.00 on both laps, where
  the span rolled to every ask rocked the belly 0.07-0.86 and passed the gate at
  0.29.
- Aerodynamics derived from `aerobat_form` (`polars.aerobat_geometry`,
  `crafts.toml` 74 -> 72 keys): wing area 0.346483 m^2 (mean chord 0.2475 m,
  `ROTATE_M_S` 11.03 m/s), stabiliser quarter-chord arm 0.670573 m (inertias
  0.078/0.044/0.104 kg m^2); `opening._DROP` holds knife-pass lower tip at
  0.040 m median (0.037 m min, `span` >= 0.958, 12/12 wind openings), and
  deferring tail-pin pull-back to `[TAIL_UP, TAIL_UP + RUN_EASE] * ROTATE_M_S`
  eliminates rollout relaunch (-0.40 m/s still, -0.25..-0.35 m/s gusty).
- Spent-pack landing across the quad card (`aerobatics.fly`, `aerokin.step`):
  geometric tip-clearance cap `(h + DISC_M - DISC_HALF_M) / quad.reach()` clears
  all 226/226 `spent_at` cuts across the 52.02 s card with zero strikes
  (`test_quad` 26/26, `test_aerobat` 11/11).
- Turn-exit roll and gust bank rejection (`design.py`, `helicopter/kit.py`,
  `so3_step.py`, `wingborne.py`, `wing_step.py`,
  `aerobat/{observer,step_obs,law,step}.py`, `airfield.py`):
  predictor-corrector spin ESO, regularized fin crosswind observation
  (`fin_k`), ground-track alignment (`align_rate`), critically damped
  `wing_blend` with `a_ff`, and curvature feedforward cut 12-19 m/s step-turn
  overshoot from 8.49 to 0.14-1.45 deg, 15 m turn overshoot from 16.28 to
  0.12-0.22 deg, and gust bank from 24.8 to 3.56-4.18 deg
  (`test_aerobat_speed_bank`).
- Still, constant-wind and gusty landings (`wingborne.py`, `wing_step.py`,
  `airfield.py`, `aerobat/{law,step,step_obs}.py`): wing-low sideslip bank
  (`bank_ff`), tyre-contact leveling (`on_gnd`), `flare_tail_up = 0.25`,
  descent-gated speed brake (`plane_brake_up_lo = 0.95`), predictive flare
  (`flare_lead_s = 0.40`) and `final_track_wn = 1.8` deliver 36/36 DOD landings
  (-0.235..-0.420 m/s touch, 0.035-0.348 m off centreline, stopped +1.7..+27.4 m
  in `RUNWAY_ALONG`, 0 strikes; `test_aerobat_gusty_landings`).
- Live two-board page in wind (`design.py`,
  `aerobat/{observer,step_obs,law,step}.py`, `wingborne.py`, `wing_step.py`,
  `airfield.py`, `terminal/views/helicopter/flight.py`): updating `Core.plan`
  on the inner step (`along=None`, eliminating 50 Hz rudder porpoising),
  shortest-angle roll unwrap with damped `wing_roll_pole = 14.0`,
  dive-attenuated fin crosswind observation (`dive_vh_share = 0.35`,
  `fin_wind_gain = 25.0`), scaled `kd_wing` (`wing_kd_scale = 1.25`,
  `wing_neg_g = 0.5`) and damped tracking (`track_wn = 1.2`, `track_zeta =
  1.2`) cut page strikes from 16-21 to **0/22** across `still`,
  `calm`/`constant`/`changing`/`gusty`/`turbulent` (seeds 1/3/7, 220-240 s)
  and six 400 s tours (seeds 1..6; `test_aerobat` 14/14 including
  `test_aerobat_page_in_wind`, retiring `todo/flight.md` aerobat-in-wind).
- Full-runway knife pass, stabilized rolling harrier, tail-pinned torque-roll
  and peak-envelope course (`design.py`, `wingborne.py`, `wing_step.py`,
  `airfield.py`, `aerobat/{airframe,observer,step_obs,law,step}.py`,
  `flights/aerobat.lisp`): symmetric 3-pass layout puts knife-edge (`PASS_M`
  114 m, `-33.9..+42.3 m`, top to spectator), 4-point roll-quadrature rolling
  harrier (`11.4 m/s`, `0.90 Hz`, `roll_kd_share = 0.35`, `roll_track_wn =
  1.05`, `plane_roll_lat_share = 0.75`, `-17.6..+35.9 m`, pitch ripple cut
  from 44.1 to 3.6 deg still / 2.5 deg in 4 m/s wind, tail vertical bob 1.02
  to 0.35 / 0.18 m, cross-track 0.77 to 0.22 m) and full-runway torque-roll
  (`-20.6..+30.3 m`, `lean = 15.0`, `2.2 m/s`, `2.8 s` ramps, `mid = 0.6 cm`,
  `full = 4.1 cm`, `0.71 deg` still; `3.5 / 10.0 cm / 1.24 deg` in 4 m/s wind)
  back-and-forth along all of `RUNWAY_ALONG = (-20.5, 30.0)`. Tightened 447 m
  course laps in 21.2 / 23.4 s at 20.6 m/s and 3.60 g with 0/22 live-page
  wind/tour strikes (`test_aerobat` 17/17).
- Continuum: `JERK` ramps `wing_blend` (`M_AAFF`, `M_AHAS_AFF`); `home` cuts
  `dash -> home` elevator 0.254 -> 0.093; smooth roll cuts `rolling harrier`
  0.658 -> 0.400, `inverted-harrier` 0.913 -> 0.400; `_osc_ang_np` clears
  `home -> waterfall`; `M_AWAS_STUNT` cuts `pop-top -> top` 1.630 -> 0.985;
  paced `piro` clears `wall -> lomcevak`. Zero threshold branches, zero
  stage-change faults (`land` 0.232 < 0.50). On `senses.eyes`, Dryden 15/2 m,
  1 m rise: page 0/3 strikes, 10/10 decks (0.898 m), course 18/18 gates.
