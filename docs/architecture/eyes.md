# Architecture: Eyes and way

The robot's eyes, the map kept of the room and the way among the room's
things: what is seen, what each thing is taken for, where to go and how to
dock. The rest of the robot round the loop: [robotics](robotics.md).
Findings: [sight](../findings/sight.md), [errands](../findings/errands.md),
[spots](../findings/spots.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/eyes`,
`host/machine/way`). A row here says what the module does not.

## The eyes

| Module | Is |
| --- | --- |
| eyes/sight | the robot's eyes (`Eyes`): a stereo pair on the robot's head rendered from the world, laid on epipolar planes and matched by semi-global matching; the map kept (`Keep`): each look's floor laid onto the mosaic, the points into the voxels, the objects boxed by the segmenter; the page's picture, each thing the robot tells outlined once, a building seen from outside outlined whole (`hulls`); the way round what the map knows (`plan`) |
| eyes/sight_looks | the looks of the room's things for the robot's eyes, `sight`'s: each kind's colour and darker speckle (LOOKS, SPECKLE_M; glass seen through, ALPHA), each class's ink on the page (INK), the MJCF's speckled textures and materials (`assets`) and four ceiling lights (`lights`) |
| eyes/gaze | the robot's gaze: three servos turn the eyes by pushrods, across, down and against each other; a saccade a minimum jerk in the main sequence's time, the peak within the servos' slew (`saccade`), then a fixation held as the head moves; at each look (`asked`) a way's places scanned HELD looks each, an errand's dock fixed with glances along the way, the walk's ground ahead held, or each unseen sector (SECTORS) explored |

## The way

| Module | Is |
| --- | --- |
| way/affordance | what the room's things afford the robot (affordance_funnel_calculus.lisp): a seat, a bed, a chair's back, a door, the faces docked at; a look's telling in C (wbc_afford.c), numpy's twin bit for bit |
| way/furniture | the thing a verb goes to among the robot's things (GOES: a chair a seat with a back or the nearest seat, a bed what the robot lies on, a door), nearest a place (`nearest`): the edge's distance, the centre, the top, the slot and the faces the robot docks at; the furniture a stunt plays on (`seen`, `lain`, `at_hand`) |
| way/obstacles | each floor point's cost among the robot's things, whatever they are (smooth_interactive_wayfinder.lisp): blocked within a grown footprint, else 1 a metre and the text's layers (`costed`); shaped in C (way.c, `shaped`): ditches blocked, a passage's middle drawn, a mover's wake, a low step's roughness, a slope's grade, the touches felt (`wayfinder.crowded`) |
| way/route | the robot's way round the things to a stage: each cell's cost (`costs`; `squeezed_costs` a chest-high gap sliced or a low beam ducked), an A* path's corners shortcut where the line's Riemannian cost is no dearer and relaxed taut (`way`), the corners rounded in clothoids (`route_curves`) into a curve of pace and bend, the pace braked into each arc and the stop (`planned`, the corridor `free_floor.built` beside the curve), a pure-pursuit aim along the curve (`ahead`) |
| way/route_curves | a corner's G2 Euler-spiral clothoid (`clothoid`: spiral, circle, spiral, no curvature at either tangent, the curvature's rate the text's `dkappa-max`), the widest radius whose curve lies a cell clear in free cells (`widest`) and the legs' room with the brake before a stop (`room`); the walk's turn rate (TURN), braking (BRAKE) and corner speeds, all `route`'s |
| way/free_floor | the floor's clearance: each cell's m to the nearest blocked one (`clearance`), carried with the dock's funnel in `route.planned`'s corridor (`built`); whether a chord (`clear_line`) or the robot's own arc as the robot walks (`arc_clear`) stays clear of the robot's things |
| way/corridor | the corridor round the robot's way over that clearance: the receding-horizon racing sightline the errand walks inside the corridor (`ahead`, `step_walk`), its way's own nearer aim where a far one would have it stop and turn in place, the funnel onto the stage (`funnel_aim`), the floor trail the page draws (`trail`) |
| way/wayfinder | the kernel's wayfinder's gauge: the robot's trunk twisted through the gap the route meets 0.6 s on among what the high band meets (`gauged`); on an errand the shoulders sliced through, the head turned before the torso, a forearm readied at a door, the trunk banked into a curve (`poised`), a crouch under a low beam (`ducked`), the touches felt along the way kept 12 s (`crowded`) |
| way/steer | the errand's words to the robot: a word told once (`tell`); a turn in place toward the way while off the way, begun and ended by one measure and held till aligned (`turning`), then the racing line's arcs within the corridor's slack (`steer`); a curve bowed round the corners of other furniture ahead (`swirl`) |
| way/tour | the tour (STEPS): the robot's scenes one after another, each step a scene laid and a twist, a verb, a push or a look sent at the step's seconds, as an agent commands the robot; an operator's prompt compiled to the robot's commands (`compile_prompt`) |

## Suites

| Suite | Holds |
| --- | --- |
| `test_sight.py` | a look round, posed standing, into the robot's map: nine in ten occupied cells by the room's walls and things, a way to the chair clear, the page's picture of the robot's view; the classifier on the room's boxes moved, turned and sized, and on the map painted with the furniture: what each affords, the place, the turn and the hull; the way to the chair's and the bed's stages walked through the corners, planned within a look; the room's boxes into the registry's slots |
| `test_gaze.py` | the stereo's depth held to the renderer's own ahead and turned, the card's disparity against the CPU's; the squint told from the pictures look by look; the robot's eyes turned and placed as built and as the calibration told them; waking, each unseen sector looked at, then the gaze held; saccades and fixations as a person's; a way's places scanned in turn, a place fixed as the head moves; the walk to the dock led by the way; a walk without an errand followed on the ground ahead |
| `test_camera.py` | a look round on the robot's stereo frames, the furniture's places told, the camera apart telling what the map here does; what the robot's eyes take things for: the lodge as a house, a cabin from outside, the lodge from the deck; the robot's loop under SIGHT on the camera; the vision panel naming what the view holds; the page's pace, the things named in the worker; the registry's slots keeping each one's class; the robot's picture past the robot's map; a process apart (`aside.Aside`) killed and reaped past the close's wait, a send never read ended |
| `test_classes.py` | what the robot's eyes take a thing for in C (wbc_classes.c) beside the numpy twin: drawn looks over every path and the lodge's boxes, every name and whole bit for bit, the wholes and buildings too, a look's time; a house's things told each from the box |
| `test_registry.py` | the robot's map's look in C beside the numpy twin: a slot a thing, the loop where two meet one, a full registry's least salient taken and met as the new thing, things moving, unseen, pruned; the lodge's own looks walking out of the door, every slot's every field and class bit for bit, a look's time; a look's moved rows patched as laid whole; vision.c's warp, disparity and voxels and way.c's A* bit for bit with the twins; way.c's shaped costs bit for bit, a camber outweighing a grade, ditches blocking `route.costs` and `cocoon.blocked` |
| `test_wayfinder.py` | the wayfinder's gauge: the free width through a doorway, the trunk's twist through a gap; the registry kept from the looks - confirmed, a shoved chair moving in one slot, the unseen pruned, a lamp out of view kept 45 s and swollen, a 257th thing taking the least salient slot, the buses' boxes at 1.8; the wayfinder apart docking the lodge's chair; the gaps and the floor's distances as numpy's einsums give them; the planner's and the errand's rows not toggling |
| `test_afford.py` | what the robot's things afford, told anew in C (wbc_afford.c) as a look moves the things, beside numpy's twins: each row's nearness, each top's clear area, the lodge's own things, a look's time |
| `test_docks.py` | the robot's docks foreseen on the page (`machine.way.peek`): the lodge bed's long side and foot, on the world's boxes and on the robot's eyes, kept across slots renumbered; the floor mosaic's fix; the steer's spin hysteresis, a step-over's lift, a watch replanned on a skin's bump, the floor trail; a route straight on an open floor, one curve round the bed, a chair docked smoothly; clothoids, the chest-gap fallback, the turn cascade, the bank into a curve, cruise glances |
| `test_errands.py` | errands on the robot's loop: a stop settles, F heard, a new scene walked at once; a halting row waits for a swing only while the rhythm turns; a chair a hair off sat on and risen from; an arm yielding to the doorway's frame, the walk on; the chair and the bed sat, lain on and risen from; F's errands from the viewport to the chair, the bed and the door; the nearer of two chairs; the low chair docked as the chair faces, then round the bed to the door; the bed reached from any pose; W at any moment of a stop walking within 1 s |
