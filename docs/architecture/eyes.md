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
| eyes/sight_looks | the looks of the room's things for the robot's eyes, `sight`'s: each kind's colour and darker speckle (LOOKS, SPECKLE_M; glass seen through, ALPHA), each class's ink on the page (INK), the MJCF's speckled textures and materials (`assets`) and four ceiling lights (`lights`) |

## The way

| Module | Is |
| --- | --- |
| way/obstacles | each floor point's cost among the robot's things, whatever they are (smooth_interactive_wayfinder.lisp): blocked within a grown footprint, else 1 a metre and the text's layers (`costed`); shaped in C (way.c, `shaped`): ditches blocked, a passage's middle drawn, a mover's wake, a low step's roughness, a slope's grade, the touches felt (`wayfinder.crowded`) |
| way/route_curves | a corner's G2 Euler-spiral clothoid (`clothoid`: spiral, circle, spiral, no curvature at either tangent, the curvature's rate the text's `dkappa-max`), the widest radius whose curve lies a cell clear in free cells (`widest`) and the legs' room with the brake before a stop (`room`); the walk's turn rate (TURN), braking (BRAKE) and corner speeds, all `route`'s |

## Suites

| Suite | Holds |
| --- | --- |
| `test_docks.py` | the robot's docks foreseen on the page (`machine.way.peek`): the lodge bed's long side and foot, on the world's boxes and on the robot's eyes, kept across slots renumbered; the floor mosaic's fix; the steer's spin hysteresis, a step-over's lift, a watch replanned on a skin's bump, the floor trail; a route straight on an open floor, one curve round the bed, a chair docked smoothly; clothoids, the chest-gap fallback, the turn cascade, the bank into a curve, cruise glances |
| `test_errands.py` | errands on the robot's loop: a stop settles, F heard, a new scene walked at once; a halting row waits for a swing only while the rhythm turns; a chair a hair off sat on and risen from; an arm yielding to the doorway's frame, the walk on; the chair and the bed sat, lain on and risen from; F's errands from the viewport to the chair, the bed and the door; the nearer of two chairs; the low chair docked as the chair faces, then round the bed to the door; the bed reached from any pose; W at any moment of a stop walking within 1 s |
