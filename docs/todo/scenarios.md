# Scenarios, by the general case

Each a test in MuJoCo: placed, commanded as a player would, judged by no
fall, the goal reached and the jerk (`tools/sim/scenarios.py`; the scenarios
held in `test_scenarios`: [scenarios](../findings/scenarios.md)). In order:
each a mechanism with the scenes served as the DOD; none an entry a case.

1. **Weight handed over, never switched**: a sole's share of the robot's
   support continuous in the height's reading, the support region and the
   step's bounds, where a flag now. Where the support flickers the robot's step
   makes the head and arms the lever: a sole let go on the toes, a hurried
   swing past a hip's clamp, a seat's touch flickering in a rise, a hop's
   landing, a row's blend stepping the asks, the head flung at a spin's stop,
   reversing and seated (`tools/sim/jerk.py`, [jerk](../findings/jerk.md)).
   DOD: every segment's peak through stand, walk, turn, strafe, back, stop,
   sit, rise, hop no higher than in the steady walk, held by a test.
2. **A landing on what is there**: a swinging sole that meets something
   raises the swings by the thing's height, one that meets nothing reaches on
   down, a sliding one lowers the friction asked. The floor ahead a plane of
   the robot's standing soles' pitch (`modal.under`): past a crest or down a
   descent a swing hangs over the floor; on every descent the centre of mass
   runs on past a lone standing sole while the next swing is late; the first
   step down a flight, nothing told, a drop; a floor 2 cm lower than the
   last step's fells 11 walks of 26, a leg landing straight
   ([scenarios](../findings/scenarios.md)); the climb's rhythm the
   impedance's, not the takes' ([stairs](../findings/stairs.md)). The flight
   told stood till the tank's detector took the climb's work for a limit cycle
   (74a69f6ff) and the step's torques were held to the drives' back-EMF
   (4fb5594e8): the climb asked the knees more speed than the drives have. Three
   wobbles each: sill, rug, hole, asphalt and a slope up and down 3 of 3; snow
   1; stairs down, the lodge's stair and a slope across 0. The sill, the rug
   and asphalt stand 13 of 13 wobbles and are held in test_scenarios again; a
   slope up 12 of 13, down 10. The flight up is climbed again, 3 of 3,
   within the drives' bounds (held in test_scenarios; 13 of 13 wobbles since
   the told floor is laid from the ankles, 9 before):
   a swing not yet clear is held
   short of the riser on its way and keeps its heel-up pitch till it is
   clear. By sight, nothing told, the lodge's loft stair is climbed from a
   stand by placed steps, 26 starts of 35 where the walk came up from 15
   ([a step placed](../findings/step_up.md)); left there are the pace, 15 to 18 s
   for five treads, and a hand that meets the timber beside. On a flight the
   robot is driven no faster than a run a step (`way.flight`): a stop on the
   flight stands 12 of 12, its step closed by a placed one. Down a
   flight the leg that stands above lowers the body as a human's does, the
   soles land heel-clear and toes over, a swing down is placed in a human's
   phases and goes on at once: told the flight and asked 0.35 m/s on a
   run-up the robot goes down it whole in 2 of 3 and stands the scene in 1;
   at 0.6 m/s over eight run-ups it stands 1 scene of 24. A told level
   floor made the walk limp - a landing drawn toward the reach's end -:
   drawn to a tread's own end alone the told walk is even, the climb as it
   was and its scene walked 8 s; the flight down stands 0 of 24 on it - a
   landing pinned to a tread is overshot, the first step down is a fall by
   the clock, the press is latched at the heel
   ([the flight down](../findings/stairs_down.md)). Left: a closing step
   for a stand on a flight, a climb asked under 0.55 m/s; down a flight the
   landings met with the climb's aims laid for it, the swing hung from its
   hip, the press held, a step's time that follows the body, the last steps
   laid to a brink, the start at the brink, by sight; the lodge's stair
   down; the slope across - with the floor's rise across laid in a walking
   swing's height (`swing.free`), told or read from the soles' own roll, the
   robot is down at 5.5 to 9.8 s where 3.8. Read so, the robot goes downhill
   across the ramp, 0.69 m in 1.5 m along, and steps off its low side: the
   first sole on the ramp pushes the centre uphill half as hard as on a
   level floor, its pressure 2 cm toward its inner edge, and the uphill
   sole's stance begins with the centre 8 cm off and leaving. Left: the
   soles' roll in the frame, a stance sole's press across on a floor that
   leans. DOD:
   stairs of 0.15 x 0.30 m up and down, a slope of 10 deg up, down and
   across; 3 times in 4 each.
3. **The robot's floor identified, a text over the general law**: what the
   standing soles meet - slip and sink under load - read from the sensors
   against what the law assumes (the step's friction, a rigid floor) and
   estimated as data; outside the assumed envelope a surface's text
   (`situations.lisp`) laid over the general law's - the friction the step
   asks, the rhythm, the step's length, the stiffness, the crouch and the track
   -, no branch in the law ([grip](../findings/grip.md)). Left: a floor the
   soles never slide on (asphalt, snow) read from what the holding soles use
   alone; the insoles reading the normal load alone; skates, a sole's room a
   line along the blade; carried faster than a stride can stop the robot on
   grip, a glide on both soles (the need to step read against the sliding
   soles, in `wbc_imp.c` too): a slick floor's reach now holds the pace -
   the slick patch 13 of 13 where 0, held in test_scenarios; begun at seven
   places the patch 11 of 21 where 2 and ice 12 where 5 -, and met at the
   walk's pace both still fell the robot; the law's speed through a slide,
   read with the slide's own. DOD: on skates the robot stands 10 s and goes
   2 m by strides across the blades; jogged onto ice untold the robot glides
   across on both soles, crouched, no spasm (`ice_jog`).
4. **Reachable landings ahead**: where each limb lands before the robot's
   capture point is past the limb, read from the limb's reach
   (`machine.body.reach`); none, the height lowered and a limb set to meet the
   fall - knees, then hands, the head off the floor
   ([body](../findings/body.md)). DOD: 200 N falls with the head under 1 m/s
   (`tools/sim/falls.py`).
5. **One jump** (`machine.moves.leap`, `terminal.views.humanoid_keys`):
   takeoff from the height and distance to land, the throw by `Space`'s hold.
   The chair's two texts reach no hop; off and onto a 0.45 m seat the robot's
   knees work at peak, past the drives' 50 % margin - the seat's height or the
   knees' drives to decide ([demand](../findings/demand.md)). DOD: down from a
   chair, two-footed up onto one (0.45 m), in place; landed standing.
6. **The drives for the scenarios**: in the turns' play and the weave the
   robot's hips, knees and spine ask past 2/3 of the drives' parts, a held
   drive granted the peak past the clamp (`ask['wep']`, `machine.stack.shrunk`)
   ([demand](../findings/demand.md)). DOD: each scenario's peak, rms, speed and
   heat under 2/3 of the drives' parts (`tools/sim/demand.py`).
7. **The takes as the robot's moves** (`tools/sim/stunts.py`,
   `scenarios.STUNTS`): each take a scenario, told as a player would, the
   robot's rows measured as the take's and judged within a sole's length, the
   list, the arm's cone and one natural time, the head no lower than the
   human's and under 1 m/s in a fall ([stunts](../findings/stunts.md)). Short
   of the takes: the seats, the lie, the jumps' throw, the runs' flight and
   brake at speed, the falls, the yawn's overhead arms; the lisp's gaits beside
   the walk (trip, jog, ballistic_walk, stairs_walk, ice_walk) not yet amounts
   on the one walk (`machine.law.gait`). DOD: every take met at every wobble,
   each stunt's jerk within the walk's; the runway patch
   (`lisp/humanoid/runway.lisp`) wet, track and all, 26 bars standing, the feet
   never into each other passing; three of the pack's walks
   (`machine.texts.dsp`, `tools/sim/suite.py`) at tempo and stride within 10 %,
   20 s standing.
8. **The robot's place a glazed mountain lodge** (asked, pictures given;
   `machine.world.room`, [lodge](../findings/lodge.md)): the descent down
   the wooden stair falls as item 2's stairs do; the loft stair and the
   stone step walked by no scene; the pictures' snow on the ground, the
   valley's horizon and the gable's glass over the eaves undrawn. DOD:
   lodge_down and a climb of the loft stair held in test_scenarios; the
   ground snowed and the valley drawn beyond the rail.
9. **An errand from every spot** (`tools/sim/house.py`,
   `machine.way.route`): said from every spot of the lodge's floor the
   robot's chair and bed errands fall or spasm - the chair's rise leaves
   the robot going on past the soles; sat up on the bed swing_out throws the
   trunk; turning and backing before the table the hands touch the loft; the
   arms at the stop, the neck seated and reclining; the bed's dock turns on
   the start's last bits ([spots](../findings/spots.md),
   [errands](../findings/errands.md)). DOD: the chair's, the bed's and the
   door's errands from every pose the robot sees each from and said from every
   spot, the page's prompt included, no fall, no spasm; the viewport's bed
   errand 11 of 11 starts 1e-4 rad apart, the chair's 5 of 5
   (`tools/sim/offered.py`).
10. **The anti-spasm insert's open stages** ([synth](../architecture/synth.md),
    [insert](../findings/insert.md), [kernel](../findings/kernel.md)): off the
    robot's loop - the insert's velocity gate, damped least squares on a swung
    leg (the heel's cap then a woman's at lift), D low-pass at 42 Hz, the zero
    crossing's bridge, C2 85 ms handover and Schmitt comparators on the soles;
    each alone, tried, felled a walk, a turn, a leap or a seat. DOD: each on
    the robot's loop at the text's numbers, every suite as green as the base.
11. **The law's own crouch below 0.51 m** ([lie](../findings/lie.md)): upright,
    the compression pattern binds the ankle at -45 deg there; its trunk 48 deg
    forward the robot's law holds it at 0.42. Down flat onto the floor and up
    off it the robot goes by moves of its joints
    ([floor_entry](../findings/floor_entry.md),
    [floor_rise](../findings/floor_rise.md)). Left: the heels-up redistribution
    (the kernel's :metatarsal-equinus-bilateral manifold) or a tibial kneeling
    bus. DOD: a crouch held at 0.30 m by the law, a load lifted from there.
12. **A sole's yaw as the world gives it** (`fix/sole-yaw-arm`): the whole-body
    step bounds a standing sole's yaw moment by an arm of 0.04 m where the world
    is built with 0.08 (`figure.sole_torsion_m`), and the trunk takes the rest of
    a walk's turns. At 0.08 the trunk and the head swing -3.1 to +3.3 deg over a
    walk at 1.17 m/s where -6.6 to +6.7, a person's 3 to 4. What had stopped it
    holds now: the C on its twin (test_wbc_core), the door (test_errands), the
    chair. Left: the weave of the keys (`w1 wa1 w1 wd1 w1 -3`) stumbles from 6 of
    16 starts and falls from 3, none at 0.04. A sole pushed across and turned at
    once slips there: a loaded one turns on the floor over 1 rad/s 2.4 % of the
    time where 0.1. The world's friction is one ellipse over both (condim 4), the
    step's a bound on each. And the door's line 4.5 cm off at the median of 36
    exits, 3.4 at 0.04, not measured again. Sought at 0.08 over 32 starts of the
    weave (0.04: none stumbles, one's least surety 0.59): the arm alone 14
    stumble, 1 falls; the yaw's bound what the push leaves of the ellipse 10
    and 8; a swing's ask given up before the balance's 9 and 3. Found on the
    way: the step lays a sole's room and yaw on the foot's own axes, and on its
    toes (35 to 60 deg) plans its pressure past the sole's side in 40 % of the
    weave's passes, up to 62 mm of 45 (69 % and 100 mm at 0.08). Laid on the
    floor, bit for bit in C: the plan's pressure inside the sole at every tilt,
    a straight walk's trunk -6.0 to +5.5 deg for -8.0 to +6.8, the weave's
    least surety 0.77 for 0.59; and the door's line under 3 cm in 25 of 36
    exits for 34, the walk's leap and W pressed in a stop red, a slope up and
    down 1 of 3 for 3. Not kept. DOD: the step's yaw bound what a
    sole's push across leaves of that ellipse; the weave and the door's line as at
    0.04; every motion's suite green.
