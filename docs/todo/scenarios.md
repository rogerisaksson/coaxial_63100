# Scenarios, by the general case

Each a test in MuJoCo: placed, commanded as a player would, judged by no
fall, the goal reached and the jerk (`tools/sim/scenarios.py`; the scenarios
held in `test_scenarios`: [scenarios](../findings/scenarios.md)). In order:
each a mechanism with the scenes served as the DOD; none an entry a case.

1. **The robot's support, whatever bears the weight** (`machine.senses.borne`,
   `wbc_borne.c`): a segment the skin feels pushed up grounds the robot and is a
   contact of the host's step (`machine.stack.wrench`, `wbc_step.c`); the
   board's step (`wbc_wrench.c`) knows the soles alone. The chair and the bed
   are sat on, lain on and risen from (test_errands); the floor mattress and the
   floor are lain on (test_scenarios, test_floor), and the rise off the floor is
   refused by name: item 12. The lodge's bench lays the robot along the bed from
   the bed's end 103 of 112 starts (`tools/sim/house.py`); test_errands judges
   the lie by the bed's share alone. DOD: up off the floor mattress and the
   floor, no fall called; the bed lain lengthwise from the errand's dock, the
   pelvis, the head and the soles over the mattress with the floor bearing none,
   and risen, held in test_errands.
2. **Weight handed over, never switched**: a sole's share of the robot's
   support continuous in the height's reading, the support region and the
   step's bounds, where a flag now. Where the support flickers the robot's step
   makes the head and arms the lever: a sole let go on the toes, a hurried
   swing past a hip's clamp, a seat's touch flickering in a rise, a hop's
   landing, a row's blend stepping the asks, the head flung at a spin's stop,
   reversing and seated (`tools/sim/jerk.py`, [jerk](../findings/jerk.md)).
   DOD: every segment's peak through stand, walk, turn, strafe, back, stop,
   sit, rise, hop no higher than in the steady walk, held by a test.
3. **A landing on what is there**: a swinging sole that meets something
   raises the swings by the thing's height, one that meets nothing reaches on
   down, a sliding one lowers the friction asked. The floor ahead a plane of
   the robot's standing soles' pitch (`modal.under`): past a crest or down a
   descent a swing hangs over the floor; on every descent the centre of mass
   runs on past a lone standing sole while the next swing is late; the first
   step down a flight, nothing told, a drop; the climb's rhythm the
   impedance's, not the takes' ([stairs](../findings/stairs.md)). DOD:
   stairs of 0.15 x 0.30 m up and down, a slope of 10 deg up, down and
   across; 3 times in 4 each.
4. **The robot's floor identified, a text over the general law**: what the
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
   soles, in `wbc_imp.c` too). DOD: on skates the robot stands 10 s and goes
   2 m by strides across the blades; jogged onto ice untold the robot glides
   across on both soles, crouched, no spasm (`ice_jog`).
5. **Reachable landings ahead**: where each limb lands before the robot's
   capture point is past the limb, read from the limb's reach
   (`machine.body.reach`); none, the height lowered and a limb set to meet the
   fall - knees, then hands, the head off the floor
   ([body](../findings/body.md)). DOD: 200 N falls with the head under 1 m/s
   (`tools/sim/falls.py`).
6. **One jump** (`machine.moves.leap`, `terminal.views.humanoid_keys`):
   takeoff from the height and distance to land, the throw by `Space`'s hold.
   The chair's two texts reach no hop; off and onto a 0.45 m seat the robot's
   knees work at peak, past the drives' 50 % margin - the seat's height or the
   knees' drives to decide ([demand](../findings/demand.md)). DOD: down from a
   chair, two-footed up onto one (0.45 m), in place; landed standing.
7. **The drives for the scenarios**: in the turns' play and the weave the
   robot's hips, knees and spine ask past 2/3 of the drives' parts, a held
   drive granted the peak past the clamp (`ask['wep']`, `machine.stack.shrunk`)
   ([demand](../findings/demand.md)). DOD: each scenario's peak, rms, speed and
   heat under 2/3 of the drives' parts (`tools/sim/demand.py`).
8. **The takes as the robot's moves** (`tools/sim/stunts.py`,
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
9. **The robot's place a glazed mountain lodge** (asked, pictures given;
   `machine.world.room`, [lodge](../findings/lodge.md)): the descent down
   the wooden stair falls as item 3's stairs do; the loft stair and the
   stone step walked by no scene; the pictures' snow on the ground, the
   valley's horizon and the gable's glass over the eaves undrawn. DOD:
   lodge_down and a climb of the loft stair held in test_scenarios; the
   ground snowed and the valley drawn beyond the rail.
10. **An errand from every spot** (`tools/sim/house.py`,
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
11. **The anti-spasm insert's open stages** ([synth](../architecture/synth.md),
    [insert](../findings/insert.md), [kernel](../findings/kernel.md)): off the
    robot's loop - the insert's velocity gate, damped least squares on a swung
    leg (the heel's cap then a woman's at lift), D low-pass at 42 Hz, the zero
    crossing's bridge, C2 85 ms handover and Schmitt comparators on the soles;
    each alone, tried, felled a walk, a turn, a leap or a seat. DOD: each on
    the robot's loop at the text's numbers, every suite as green as the base.
12. **The lie as a floor primitive** ([lie](../findings/lie.md)): told to,
    the robot lies down in place and rests limp (`se2.LIMP`); a rise from the
    floor is refused by the legs' reach (`machine.texts.maneuver`): below a
    pelvis of 0.51 m the compression pattern binds the ankle at -45 deg - the
    heels-up redistribution (the kernel's :metatarsal-equinus-bilateral
    manifold) or a tibial kneeling bus. DOD: laid supine the robot rises to a
    stand, 3 of 3; the lie flat, rolled within LIST.
13. **The robot's posture a 1-jet a manifold** (asked; the kernel's
    `canonical_posture_bundle.lisp`): `postures.poses` lays the legs as what bears
    the robot holds them (`latent.MANIFOLDED`); a hung leg's knee and ankle are
    asked where the joints stand and the thigh level on the seat
    (`cascade.opening`); the atlas's origins and columns are read by the scoot
    (`machine.moves.clocked`) and by no posture law. Sat, the ask's hip and
    ankle stood 6-8 deg off the robot's legs at 3f6d572f; test_postures holds
    the ask nearer than half the crouch's ([support](../findings/support.md)).
    DOD: sat, the ask's legs within 1 deg of the robot's, held by
    test_postures; no scene lost.
14. **A sole's yaw as the world gives it** (`fix/sole-yaw-arm`): the whole-body
    step bounds a standing sole's yaw moment by an arm of 0.04 m where the world
    is built with 0.08 (`figure.sole_torsion_m`), and the trunk takes the rest of
    a walk's turns. At 0.08 the trunk swings -4.2 to +4.2 deg over a straight walk
    where -10.1 to +8.0, its ends' sum +0.1 at the mean of 41 starts where -2.2.
    Left: the C step off its twin on two soles by 7.4e-3 rad/s^2 (test_wbc_core
    asks 5e-3, 7.1e-4 at 0.04); F's door walked into as test_errands does, the
    robot trod at its stage for good and never went out - red on x86 and arm64
    Linux and on the desk, from 1 of the ensemble's 9 starts (`offered.py door`):
    a tread that comes no nearer its point ends nowhere (`caught.come` ends its
    own); on arm64 the chair's sit and the tour's third rise red too; the door's
    line 4.5 cm off at the median of 36 exits, 3.4 at 0.04; the footprint's table
    laid anew. The fall onto the floor's seat and the caught arm hold with it, 25
    of 25 and 41 of 41. DOD: those held, every motion's suite green on x86 and
    arm64.
