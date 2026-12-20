# The somatic dual-domain kernel's protocol

Seven steps on the robot's loop and five tests in the lodge
(`tools/sim/house.py` runs the chair, the bed and the door): the robot's loop
the real-time domain, a tuner apart the background one. The kernel's texts as
given: host/lisp/humanoid/kernel/, a module a file. The robot's figure, drives
and pack are bound from `machine.body.figure`, `machine.body.drives` and the
robot's build; the lodge's door, table, chair, stool, bed and loft stair (5
steps of 0.15 m along the right wall) unknown to the robot at t = 0; no fingers
grip. Each mechanism's numbers are the text's (`dsp.read(dsp.KERNEL)`); what is
done: [kernel](../findings/kernel.md).

1. **Step 2, the discrete phase margin on the robot's loop**:
   `machine.law.margin` reads the loops' return ratio offline
   (`tools/sim/margin.py`, kernel findings), nothing on the loop. Left: the
   monitor as the loop goes, the gait's own torque taken out of the probe's; the
   rollback of the law's K_d and the barrier's gamma the monitor reads; the
   probe's amplitude through the gearboxes' play. DOD: the monitor on the loop
   reading what the tool reads, standing and walking, the walk as solved under
   the monitor.
2. **Step 3's leak walking**: the chest's yaw asked walking leaks into the
   robot's centre of mass and ankles where the soles' bounds bind (kernel
   findings); standing, the leak is under 1e-4 (test_kernel). DOD: under 1e-4 of
   the chest's acceleration walking, as standing; the walk as solved.
3. **Step 4, reachability**: the sole's centre of pressure goes onto the ball
   over rho 0.86-0.98 (`machine.law.somatic`); seated on a seat over the
   popliteal height the legs hang let go as passengers (`cascade.HANG`,
   `machine.law.release`; test_chair_seated). Left: the equinus window's ankle
   on the loop - the 0.58 rad plantarflex slew and the Achilles' series elastic
   (q 1.65) of `modulate-kinematic-reachability`, read by no code -, and the
   step down off the seat read toes apart from heel. DOD: stepping down off a
   seat over the knees the robot's forefoot catches first.
4. **Step 4, the Coulomb slide**: the regime is the step's (`somatic.CAPS`,
   `clipped.pushed`); the robot sits on the 0.45 m chair and rises at 2e-4 rad
   either way (test_chair_seated). Seats over the popliteal height are mounted
   and left on the arms (`chair-mount` strokes, the `chair-dismount` vault),
   the text's slide onto and off the seat unplayed; the text's 65 Hz dither and
   the stop on the ischia's centring are not on the loop (seat, hitch
   findings). DOD: sat a human's 0.31-0.47 legs back at 2e-4 rad either way
   (`tools/sim/seats.py --sim chair_behind sit_chair`); slid back onto a seat
   over the knees and forward to the seat's edge before the rise; the walk, the
   bed and the errands as solved.
5. **Step 5, the body schema on the room**: `machine.law.schema` holds the
   robot's capsule pairs, not the room's boxes (kernel findings). Left:
   the text's null space whole (the balance bus for the trunk and shoulders, the
   limbs' synergies), the affordances' windows, the three slabs, the 4 payload
   slots spliced, in C. DOD: an arm swung at a table corner in a run stops short
   of the corner, 0 N m to the ankles, the jamb's yield kept.
6. **Step 6, the wayfinder's rest**: `machine.way.wayfinder` twists the robot's
   trunk through the gap 0.6 s ahead. Left: the robot's flow bent by the rows a
   shield holds against the room (item 5), a box held past 140 ms baked into the
   route's metric, a gap under the contorted width marked impassable, the crural
   foothold guard over swing 0.05-0.38. DOD: no oscillation before a doorway; a
   foot placed off a chair's crossbar.
7. **Step 6, the robot's map's rest**: the map in voxels in the estimate's frame
   (`machine.eyes.voxels`), placed by the invariant EKF on the floor's visual
   innovation (`inekf.seen`, `machine.eyes.ground`); the registry
   (`machine.eyes.registry`), the things' affordances (`machine.way.affordance`),
   the route and docks on the affordances in both modes, a mover's velocity wake
   in the route's costs (`obstacles.shaped`, `steer.swirl`); the chair sat on
   the eyes' things (test_errands' viewport chair under `physics.SIGHT`). Left:
   the bed lain on the eyes' things; the lamp's switch told apart from the wall
   on the camera's own map; the funnel chain to a thing's affordance
   (`solve-minimum-action-funnel-chain`). DOD: the robot's lie on the eyes'
   things, as on the stand-in's.
8. **Step 7, the lowering and the tuner**: `machine.texts.lowering` folds
   a gait into a bank of the text's ABI (wbc_soa.h), the bank's biquads seeded,
   carried over the link's table; the loop reads none. Left: the loop's channels
   through a bank's biquads and fields, a bank taken at the barrier (`tap.due`)
   in a run of the room's schedule (`tools/sim/runtime.py`); the kernel's gaits
   refused on the loop by name till the insert's stages are on the loop
   (scenarios item 11). DOD: the room's schedule swapped in a run with no step
   in the torques; the tuner converged on the schedule.
9. **Test 1, door and sill, the rest**: the door ajar at 0.80 of the robot's
   shoulders passed (`tools/sim/doorway.py`, kernel findings). Left: a 40 mm
   bar in the doorway (the lodge's sill is 35 mm), a table's corner inside.
   DOD: the chest yawed ~60 deg and the elbows tucked 600 ms before the door,
   the swing over the bar by the sub band; past the table the trailing elbow
   clear of the corner, 0 N m to the ankles.
10. **Test 2, a chair shoved**: a chair across the robot's way to the stool, two
    legs on a rug, no fingers. DOD: the robot's forearms or carpal heels on the
    chair at 18 N or more (`ulnar-carpal-shove-bilateral` read against the
    robot's skin), the chair's quadric in the robot's cone and capsules, lifted
    25 mm where the rug holds the chair past 45 N, the robot's shins clear of
    the chair's legs, parked out of the robot's corridor.
11. **Test 3, the stool and the pulled seat**: a stool 0.75-0.82 m (the
    lodge's is at the robot's popliteal height); sat on and risen from;
    pulled back mid-descent - pulled at the seat's touch, the robot falls
    (kernel findings). DOD: on, the forefoot, the thighs perched, the carpal
    heels braced, slid back till the ischia centre, the feet let go; off, slid
    forward till the forefoot catches before the ischia unload; pulled, the
    seat's weight 0, a capture step to xi = c + c'/omega_0, the gaze level, the
    torques inside the back-EMF bounds.
12. **Test 4, the bed**: from the stool to the bed, slid 180 mm deeper,
    rolled, high-Z, risen with a carpal heel on the table 650 mm off. DOD:
    the mattress's f0 within 180 ms of contact, the notch, no rebound; 0 A in
    the robot's phases from w_dorsal 0.96; the knee and hip peaks 20 % under the
    unbraced rise's.
13. **The side-lie** (side_lie.lisp, refused by name in `acts._pendulum`):
    the robot's latent has no roll of the base onto a trochanter with the legs
    off the floor. DOD: the back to the bed, perched on the bed's edge, the
    trunk down onto the hip and the legs up along the bed, lying on a side, the
    bed bearing 0.45 of the weight or more, the neck under the walk's 110 deg/s.
14. **Test 5, the loft stair up and down**: five steps each way, a forearm
    skimming the wall. DOD: up, flat-foot strikes on concentric work; down,
    the robot's stance knee eccentric, the pelvis dropped, the forefoot catching
    each step, shin and heel 32 mm or more clear of each nosing; V_bus
    under 60 V.
15. **The Hitchin bus** (`hitchin_isomonodromic_bus.lisp`, ops in
    `kernel.MECHANISMS`): none of the bus's three finite pieces is on the loop -
    the Schlesinger transport (`schlesinger`) moving sliding contacts' wrenches
    without inner fighting (the stool's thigh scoot, the somatic shove), the
    Gaudin invariants on the Hitchin base (`hitchin-base`) as the autotuner's
    coordinates, the twistor rotation (`twistor`) in place of SVD damping where
    a closed chain nears rank loss; the text's infinite-dimensional rest never
    built. DOD: the three in the robot's loop and the C law, held bit for bit,
    the stool's scoot and the loft stair's brace measured on the three.
