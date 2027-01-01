# Findings: the robot's eyes

A stereo pair on the robot's head (`machine/eyes/sight.py`,
`machine/eyes/stereo.py`, `physics.SIGHT`), rendered from the world by MuJoCo,
the disparity by semi-global matching on a CUDA card (CuPy) or the processor (C), the depth from the disparity, the points into a map the robot keeps of
the room (`machine/world/room.py`), the map's things told by shape and colour,
a way planned round them, and the page's picture of the robot's view
(`coaxial/graphics/inset.py`); test_sight.py holds the chain. Nothing of the
robot's own reads the world's geometry.

## The eyes

| | |
| --- | --- |
| cameras | two on the head, 0.064 m apart, 60 deg high, 640 x 480, looking 15 deg down |
| a look | 105 ms on a GTX 1080 Ti, 41 of it the match; 280 on eight of the processor's threads, 62 the match; the same bits (`card_look_kit`) |
| kept | 50 % of the pixels: textured (a window's spread over 1.5), unique (the next best 1.15 times the best, off the best's own neighbours) and picked back by the right eye within a pixel |
| depth | within 1.4 % of the renderer's at the median, 3.3 % at the ninth decile |

- A look is due every 0.5 s. On one thread with the robot's planners and its wear
  it took 0.6 to 1.6 s, and its loop stood and waited: x0.27 to x0.74 of real
  time, x0.57 through the door. Each helper has a core of its own now where the
  host has six left, a camera with no card a cache group (`aside`, `placed`):
  x1.7 standing with the card, x1.1 without.
- The planes' turning, a stack of arrays, went to the products' numpy twin: 29
  ms an eye, 1 as one long row in C. On the card it raised, for a card's array
  is none of numpy's: with a CuPy laid the robot's eyes did not open.
- CUDA 13 takes no card before Turing, CUDA 12 does: setup asks the card's driver
  and lays the CuPy it takes (`packages.CARDS`), none on a machine without one.
- A CuPy builds each kernel at its first call, 13 s of a first look. They are
  built with the robot's parts, before its entry on the front page is let go.
- A checker texture repeats: block matching matched a square to the next and
  the map filled with phantoms (1 747 cells); so did speckles laid 12 a
  face, 4.5 px apart at 3.4 m. A cube's speckles on one scale in space
  match once.
- The model's `statistic extent` was 10 km from the floor's parked patches:
  the cameras clip nearer than a hundredth of the extent and saw nothing;
  set to 8 m.
- The model has no light: four on the ceiling for the robot's eyes.
- Looking level, the view's lower edge 30 deg down, a table's top was out
  of view nearer than 1.4 m and a chair's seat nearer than 1.9.
- A table's top looked down on from 2 m spreads 2.2 grey levels a window:
  at a spread of 4.0 a quarter of the top was kept, at 1.5 0.70, 99 % of
  those within 1.5 px of the renderer's.

## The map

0.1 m cells; a cell is a thing from 2 looks with 3 points between 0.08 and
2.3 m high, 0.7 to 3.5 m from the eye, hit more often than seen through under
the cell's top. What the robot has not seen is open. After a look round
standing (25 looks):

| | |
| --- | --- |
| occupied cells | 725, 697 of them within 0.15 m of a wall or a thing |
| the chair | told where the chair stands, 0.6 m square, 1.02 m high |
| the table | told within 0.07 m, 1.3 x 0.7 m, 0.79 m high |
| the lamp | told where the lamp stands, 1.77 m high |
| the bed | told within 0.05 m (0.00 m moved to (-0.9, 1.2)), 1.0 x 2.1 m, 0.49 m high |
| the walls | four walls mapped out to 3.5 m |
| lumps | each box from the lump's cells alone, no kind a case |

- A ray freed every cell crossed: over the table to the wall behind, each
  freed the table's, and the table was never told (87 cells in all). A ray
  frees a cell only passing under what stood highest in the cell.
- A lump's kind is footprint and height first (a wall over 1.8 m, a lamp
  thin, a bed long and low, a table waist-high and over 0.65 m long, a chair
  short), colour where neither tells; the colour is the nearest kind's
  chromaticity, so the light does not matter. Lumps join within one look: a
  door's leaf is apart from the wall round the door.
- The robot's way: A* over the cells grown by the robot's 0.3 m radius,
  pruned to corners, through what the robot has not seen as through the open,
  laid again every 2 s where what was seen since bars the way. Held to
  known-free cells, a target unseen had no way and every first word began with
  a look round, 14 s on 23 steps.

## A look's place on the floor, told once

Each look's floor is fitted to the floor the robot has seen: a turn, a shift
along it and one up (`ground.Mosaic.fixed`). The fit along the floor is 1 to
2 cm off by itself, 5 cm at worst. The robot's estimate weighs it against how
far the robot may have gone since its floor last held it (`inekf.seen`); the
map took it whole. One place was kept two ways.

The gate's Mac told the loft stair 6 cm near for it, in every run. The robot
stood still 0.3 m before the first riser, its estimate within 0.1 mm of where
it stood, so the right shift was none. The third look's fit there:

| Machine | Turn, deg | Shift along the lane, cm | First riser told, cm (built 30) |
| --- | --- | --- | --- |
| the desk's card | 0.1 | 0.2 | 30 |
| Linux, x86-64 | -0.3 | 2.1 | 28 |
| Linux, arm64 | 0.0 | 0.3 | 30 |
| the Mac | -1.5 | 4.7 | 24 |

What the eyes' process is asked was recorded in the loop, each machine drew
its own pictures of it, and all four were run again on one machine. The asks
were the same to the bit, the pictures a grey level or two apart, and each
machine's pictures gave its own disparity bit for bit. The fit alone parted:
with its shift off, the Mac's five risers were told where they are built.

A look is now laid by the step the estimate takes for it (`inekf.weighed`,
`sight.Keep.took`): the turn and the shift along the floor weighed, none where
the gate refuses the look, the shift up its heights' own. How far the robot
may have gone is said with each look: 2.4 mm and 0.1 deg standing, 6 to 15 mm
walking, against the fit's 20 mm.

The shift had hidden a second fault by a few millimetres. The floor just
before a stair is read 22 to 28 mm high from over it. The lane's reader took a
bin within 20 mm for its level and a riser from 40 mm on; a run settled
between the two was no riser, yet its bins were counted as the next riser's
face, too many for one, and the whole flight was dropped as a slope. Such a
run is its level's now (`relief._walked`). Without this the desk would have
told no stair at all. With both, each machine's looks tell all five risers
where they are built.

## The picture on the page

In the instruments' frame (`coaxial.graphics.inset`: rounded, the title in
the top edge, what the robot has told in the bottom one), W takes the picture
away. A hull is ink along the edge and lightly over the inside: filled at 0.45
the wall's hull tinted the whole picture. A kind's label a plate at the hull's
top left, moved a row off another's: `thing` under `lamp` read `thlamp`. The
four rows of black over the walls are the room's: the room has no ceiling. In
a viewport 12 rows high the picture threw an IndexError once the robot had
looked: nothing is drawn that has no room.

What bears the robot is what the robot has identified: a scan dropped every
box within 0.05 m of the robot across, so the chair centred under the robot's
seat was out of sight and the rise could not stand on the chair. A thing with
a verb within 1.2 m is in the robot's sight whichever way the robot faces
(`scanner._in_cone`).

The robot's registry fed by the eyes (`sight_eyes.told`, `vision.LOOKS` under
`physics.SIGHT`): a look round posed standing, the 65 things the map told made
96 slots - the chair 13, the lamp 10, walls 41 - where the stand-in's boxes
made 33 of 53. The chair, table and bed are each told within 0.10, 0.05 and
0.05 m of where they stand; the chair's 13 slots lie 0.10-2.15 m from the
chair - the map's own 'chair' lumps by colour, not one chair told 13 times -
and the lamp's 9 to 5.4 m. The registry matched each axis over a thing's own
half size, a grown lump's centre shift half the growth: 85 slots, the chair's
13 still, and the bed's slot 0.38 m off where 0.05 (a growing lump filtered in
at the cell's precision averages partial centres) - undone. The slots are the
map's lumps as told (`classes.of`), not the gate: `Map.lumps` joins cells
four ways by colour alone, so the chair and the loft's stair side by side are
one 1.6 x 1.2 m lump told 'table' by the lump's 0.99 m, and a table leg's
single cell is a 'chair' by the cell's 0.76 (65 things of 53 props, 22 of them
'thing' cells 0.1-0.5 m high along the walls). Joined by height within a cell
too, the walls split into thin tall fragments told 'lamp': 137 things, 211
slots - a cell's highest point is no surface height for a standing thing. A
lump's kind is a table (`classes.TOPS`, `classes.FACES`).

## The robot's map in voxels

The robot's looks into voxels (`machine/eyes/voxels.py`, 0.1 m, the floor's 0.08
to 2.3 m) in the estimate's frame - the eyes' pose from the robot's head as the
invariant EKF places the head, not the renderer's -; a voxel a thing from 2
looks with 3 points, hit more often than seen through, the rays stopping at the
first voxel the robot holds occupied (grazing a wall already seen freed the
wall's voxels and the wall came in holes). A voxel's kind the palette colour
whose body colour the voxel's chromaticity lies nearest with the light's white
added (the dichromatic line to grey): a lit timber wall read stone or switch
otherwise, 99 structures where 37; walls whole at 0.001-0.020 off their colour.
A top is an occupied voxel seen through above with nothing in the layer above
round the voxel (a hole in a wall's face is none); a surface the 4-connected
tops of one level, a structure the 26-connected rest joined apart over and
under a surface within the surface's footprint (a back on the seat, the legs
under the seat: joined whole, all three were one 137-voxel thing with the
loft's edge), each given a kind by pooled colour, a part of another colour a
thing apart past the three-sigma test on the structure's pixels (the door in
the glass gable, a chair's back against a wall; a highlight none); a structure
resting on nothing - above the floor's layer under no surface - a stray. A
surface bridging two things is split round two free cells or more seen between
its parts, inside its convex hull: counted inside its rectangle, the free floor
at two opposite corners of the lodge's bed, (11, 26) and (23, 48) of its 261
cells, cut the bed across the middle at every look on x86 Linux, and neither
half offered a side to lie down from. A
thing's box: the footprint's principal axes the turn, the extents along the
axes a cell wide, the height the levels'; the id from the thing sharing most
voxels at the look before; whether the space over the box is seen clear
(`clear`: a seat or a bed is such a surface, a structure's top unknown). The
robot's registry (`machine.eyes.registry`) matches a look's thing by the id
before the Wasserstein gate and takes the look's box as is (a growing bed top
filtered in by halves had split into slots short of the robot's buses' 1.8);
the frustum test on a box's corners (the nearest point alone left a table
top's near edge under the robot's view and the table unseen); the boxes carry
slot and `clear`. What a thing affords the robot is the text's
(`machine/way/affordance.py`, `evaluate-situational-affordances`): a seat a
surface topping 0.28-0.92 m with 0.075 m^2 clear above in the pelvic and
thoracic slabs, a bed a surface under 0.75 m and 1.35 m long clear in the
thoracic slab, a chair a seat with a back - one of the seat's kind reaching the
robot's lumbar, 0.248 m over the seat (`figure`), the back's bottom no more
than a cell over the seat's top (held within a cell of the top, a chair painted
whole had none: back and rear legs one structure off the floor), no longer than
the seat's side a cell over; a wall behind a bench is longer. The robot's
things are the registry's boxes in both modes (`g['things']`: without SIGHT the
props, a look showing the whole room; with SIGHT what the robot's frustum has
shown), the route planned round the boxes (`route.blocked`, grown by the swell
of the blind spots) and the furniture a verb goes to found among the boxes by
what each affords (`furniture_boxes.GOES`), the errand's thing held by slot through
the stunt (`machine.way.errand`, `maneuver.said`), the stage laid anew where
blocked by what the robot has seen since (`words.cornered`), a look round
first where nothing of the kind is in sight (phase `look`).

Painted with MuJoCo's furniture (`World.props()`, each box's voxels filled
in the kind's colour, test_sight) the robot's map at 0.05 m tells the chairs,
the table and the bed 0.000-0.035 m off, their floor hulls within 0.050-0.071 m
(a voxel's diagonal 0.071), the bed moved 0.9 m and turned 0.5 rad as well; at
0.1 neither chair (a back 0.9 m wide on a 0.7 m seat, the low chair's none). The
robot's eyes fill none finer than 0.1: at 0.05 a look round told 553-791 things
to 85 (HITS 1-3; 490-559 at 640 x 480), the registry's 256 slots all live, the
bed off the buses. A map's cost, test_sight's looks (a voxel's kind over every
voxel, empty ones too, took 0.78 s of 1.30 at 0.05):

| Voxel | Memory | `add` | `things` | Things |
| --- | --- | --- | --- | --- |
| 0.1 m | 2.7 MB | 78 ms | 28 ms | 96 |
| 0.05 m | 21 MB | 86 ms | 174 ms | 553 |
| 0.025 m | 168 MB | 171 ms | 6.2 s | 5 507 |

The robot's fake camera (`machine.eyes.camera`): the left eye's colour and the
parallax from the renderer's depth, the map in a process apart, the things a
look later. A look round at 0.1 m: 64-67 ms a look to the stereo's 86-88, 43
things to 86, centres 0.06 m off the props at the median to 0.09, 25 of 29
props - the gable 3.41 m off lies at FAR_M, the stereo's depth error brought
the gable in -, the chair a seat with a back, the bed on the robot's buses, the
way to the chair clear. On the robot's loop 12.8 ms a look where the camera
runs: 1.09 x flat out with the camera, 1.08 without. The lodge's walls joined
at the corners were one structure, the structure's box 1.8-3.1 m off each wall:
a structure is told in pieces, halved across the long axis till no box claims
floor further than a voxel from the box's cells (blocked cells 2 892 -> 2 242,
the props' grown 2 371); a surface whole. The robot's camera runs as `python -m
machine.eyes.camera`: the page's worker is daemonic and multiprocessing gives a
daemonic process no children. On the robot's loop turning in place the head's
estimate (`inekf.head`) rose 5 mm/s - 0.058 m at 12 s, 0.153 at 38 - and the
map smeared: the chair told with no back, the bed in three; laid from the
world's head the map found both. The robot's page shows the eyes alone: the
panel the camera's picture (`physics.CAMERA`, the registry the stand-in's
still) and what the eyes' view holds (`VisionScanner.seen`, 37.6 deg either
side, FAR_M), F's offers what the page has shown - held to 75 deg and 1.2 m
wherever the offers named things no look had shown. The robot's worker names
the things (`sprung.named`): a scan 0.12 ms on 59 things, 12 ms named on the
page each frame. A bed is a thing of the bed kind the robot lies on: by lying
alone the deck, the terrace's steps and the bench were beds.

A look round posed standing (`tools/sim/eyes.py`, 25 looks, 70 ms each
here): every one of the 29 props the robot's eyes could take in told, centres
0.09 m off at the median, sizes 0.11, the lodge's axis-aligned turns 0 deg (the
bed moved and turned 0.5 rad told within 0.15 rad, test_sight); 87 things, 75
slots the robot's buses take - the chair's seat a seat with a back, the table a
seat, the bed a bed, the loft's edge a seat, the lamp a lamp, the door a
door -, 46 things no prop's (one-voxel pieces at the walls, 3 looks of 25 each).
Kinds right for every prop kind but the switch (white: no hue, the wall's). On
the robot's loop a turn in place (24 looks, 12 s): 185 things - the head's
estimate rises 8 mm/s (the law's) and 5 mm/s (the EKF's) stepping in place,
the map smearing a voxel in 12-20 s, surfaces doubled -; told to sit, the robot
finds the chair's seat (the nearest seat with a back) and walks toward the seat,
but the stage is never free: the chair's things grown 0.4 m meet the table's,
`route.staged` finds no free run along the dock's normal and returns the most,
inside the grown things, `cornered` lays the same, and the robot walks between
the nearest free corners 22 s (`stall_probe`). Told with nothing of the kind
among the things, the robot looks first (`sprung.looked`): without SIGHT the
stand-in sits as before.

When all 256 registry slots are live (`machine.eyes.registry`,
`wbc_registry.c`), evicting the least salient slot previously updated only the
centre and half sizes, leaving the displaced thing's `kind`, `ahead`, `cov`,
`turn`, `clear` and `ids` behind so later observations in the same look matched
the new thing as the evicted one. Resetting all slot attributes in
`evicted_update` keeps a newly claimed slot met as the new thing's kind and
geometry on a full map (`test_registry.py`, C and numpy bit-exact).

Undamped Gauss-Newton in `machine.eyes.ground.Mosaic.fixed` could step with a
negative photometric gain (inverted brightness) or leap off the mosaic edge,
dropping overlap and fit while stamping shifted voxels into `voxels.Map` and
poisoning the floor mosaic. Requiring positive photometric gain, half-overlap
preservation and monotone `fit` backtracking in `Mosaic.fixed` prevents those
divergent steps and holds the lodge bed's long-side dock within 0.044 m of the
true face (`test_docks.py`).
