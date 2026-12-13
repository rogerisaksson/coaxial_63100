# Architecture: Eyes and way

The robot's eyes, the map kept of the room and the way among the room's
things: what is seen, what each thing is taken for, where to go and how to
dock. The rest of the robot round the loop: [robotics](robotics.md).
Findings: [sight](../findings/sight.md), [errands](../findings/errands.md),
[spots](../findings/spots.md).

## The eyes

| Module | Is |
| --- | --- |
| eyes/sight | the robot's eyes: a stereo pair on the robot's head, the disparity by semi-global matching, the map the robot keeps, the map's things, the way round them |
| eyes/gimbal | the robot's eye gimbals as built and as calibration told them: each camera's turn and place; `gaze` the servos turning them, `squint` the right eye's turn told from the pictures |
| eyes/gaze | the robot's gaze: three servos turn the eyes by pushrods, across, down and against each other |
| eyes/squint | the turn of the robot's right eye past the calibration's model, told look by look from the pictures |
| eyes/epipolar | the pictures of the robot's eyes laid on the epipolar planes however the eyes turn: a row a plane through both |
| eyes/stereo | the stereo disparity by semi-global matching on the card (cupy) or the CPU, integers alike, over DISPARITIES |
| eyes/camera | the robot's fake camera: the eye's frames shot where the world runs, the renderer's parallax; the robot's map kept in a process apart, the map's things a look later |
| eyes/vision | the robot's looks beside the law: a look's registry pass on a process apart, joined before being read |
| eyes/instances | the objects in the robot's looks: a segmenter's masks on the card, each boxed from the stereo's points under the mask |
| eyes/classes | what the robot's eyes take a thing for, the text's semantic classifier: a look that alone tells the class - a door, a bed, a lamp, a switch -, a material's thing by the box against the robot's figure and the text's slabs and kernels - by the top a floor, a stair, a step, a platform, a sofa, a chair, a table, a bench, a stool, a cabinet, a shelf; by the faces a window and the framing posts, a railing, a ceiling, a wall, a post -, a chair's back, a leg or a face under a top the top's; a door's or a bed's look where the box bears the look out; a building a shell - walls, windows and doors joined or in one plane - with an opening, a cabin of one storey else a house, outside, a veranda or a terrace by the building and the ground; many to one, what is of one thing one - a window's panes and posts, a stair's treads, a wall either side of the openings -, two chairs side by side two; the registry's slots by the classifier, the robot's panel a thing once, and the robot's picture: the map's things, the floor and the ground under the robot and what lies past the map's reach lumped by look, each thing outlined once, a building seen from outside outlined |
| eyes/stacked | a look's things as arrays, restacked where changed; the classes kept while the values hold |
| eyes/registry | the robot's map of the room's things: the kernel's 256 slots filled by the robot's looks (the robot's eyes' or their stand-in), matched in the Wasserstein metric over a thing's own size, filtered in, weighed by the text's log-odds in and out of the robot's eyes' frustum, blind spots kept 45 s and swollen, movables diffused, a mover tracked at the velocity; the boxes on the robot's buses the slots at the buses' salience |
| eyes/voxels | the robot's map of the room in voxels: surfaces and structures told as boxes, each with a turn |
| eyes/ground | the floor laid by the robot's looks: a top-down mosaic of grey and height, each look laid onto the mosaic |
| eyes/grids | the robot's grid cells grown and joined, the points' hulls: of numpy alone, nothing of the robot's own read |

## The way

| Module | Is |
| --- | --- |
| way/affordance | what the room's things afford the robot (affordance_funnel_calculus.lisp): a seat, a bed, a chair's back |
| way/furniture | what the robot's eyes tell of a thing a verb goes to: the top, the near edge, the centre |
| way/obstacles | each floor point's cost among the robot's things, whatever they are (smooth_interactive_wayfinder.lisp) |
| way/route | the robot's way round the things to a dock: A* over the cells' costs (`obstacles`), corners on the widest arc the free cells and the legs give, walked at the robot's turn times the radius, braked into the arc; docks `dock`'s |
| way/wayfinder | the kernel's wayfinder's gauge: the robot's trunk twisted through the gap the route meets 0.6 s on among what the high band meets |
| way/dock | where the robot docks at a thing: the face, the place along the face, where the robot stands to turn onto the face |
| way/peek | the robot's docks foreseen: the faces the wayfinder reaches on each thing, before the robot is told to go |
| way/planner | the robot's wayfinder apart: the dock and the way planned in another process, as the camera's map is |
| way/errand | the robot's errands: told a verb, the robot walks to the verb's thing among the others, docks and plays the stunt |
| way/words | the errand's words: the thing the robot goes to, what the planner is asked, what each phase tells the robot |
| way/steer | the errand's words to the robot: a word told once, a turn in place toward the way while off the way |
| way/cocoon | the robot's braking cocoon on the keys: a stop short of a thing as a let-go key stops the robot |
| way/tour | the scenes one after another, commanded as an agent commands them |

## Suites

| Suite | Holds |
| --- | --- |
| `test_sight.py` | a look round, posed standing, into the robot's map, the map's occupied cells against the room's walls and things, the chair, the table and the bed told where they stand by what they afford the robot, the bed's turn too; a way to the chair planned clear; the page's picture of the robot's view; the way round the lodge's furniture walked through the corners |
| `test_gaze.py` | the robot's eyes turned and placed as built and as the calibration told them; the stereo's depth held to the renderer's own looking ahead and turned across and down; the squint told from the pictures look by look; a way's places scanned in turn, a place fixed wherever the robot stands; the walk to the dock led by the way |
| `test_camera.py` | a look round on the robot's fake camera's frames, the furniture's places told; the robot's map apart telling what the map here does; the robot's loop under SIGHT on the camera; what the robot's eyes take things for: a house's things by their boxes and what is of one thing, the lodge as a house, a cabin from outside, the lodge from the deck, each thing once, the robot's registry's slots keeping each one's class, the robot's picture past the robot's map |
| `test_registry.py` | the robot's map's look in C beside the numpy twin: a slot a thing, the loop where two meet one, a full registry's least salient taken, things moving, unseen, pruned; the lodge's own looks walking out of the door, every slot's every field and class bit for bit; a look's time |
| `test_wayfinder.py` | the robot's wayfinder and map: a gap's width across the way, what the looks told the map |
| `test_docks.py` | the robot's docks foreseen on the page (`machine.way.peek`): the lodge bed's long side and foot |
| `test_errands.py` | errands: a stop settles, F heard, a new scene walked |
