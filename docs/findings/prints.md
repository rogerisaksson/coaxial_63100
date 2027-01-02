# Findings: prints

What the robot's printed parts bear, weigh and lack
(`tools/render/filled.py`, `worn_out.py`, `windows_found.py`, `windowed.py`,
`softened.py`, `chamfered.py`); tests/test_views_soft.py and
tests/test_views_worn.py hold the steps, tests/test_views_clamps.py the clamps,
tests/test_views_passed.py what passes them.

- Every print is one closed solid as the kernel tells it, or nothing is read.
  Help given the triangles - corners a hair apart welded, one of no width turned
  over, a needle folded at its foot - hid five faults of form among 85: a yoke
  flush with its arms, two sectors and a hub's round in one plane, a boss as
  wide as the arm it stands on, windows that grazed a cable's bore and an old
  edge. Put right there all 85 close with no help, each room counted by cells
  too. A round tangent to a plane that goes on past it is what makes such a
  face.
- The kernel's fuse widened the edges of what it was given, and what came next
  hung on that: the elbow's foot came out 53.6 cm3 one run and 28.2 the next,
  both called sound. Told to leave its parts as they are it gives the same each
  time, honeycombs of 1700 faces among them - laid beside the rest before, they
  weighed a guard a tenth too much. A fuse is held to every part it was given.
- A print's strength means nothing unless the drives sit clamped in it: the
  knee's multi-clamp read as an empty hole bore x0.68, x0.94 with the drive's
  ring in its bore. A margin of 1 is the print's 50 MPa under 1.5 times the
  worst load measured; the filament's bars part at 2.35 times that.
- A drive is held by friction alone, so its ring is read as it is screwed
  (`clamps.py`, `gripped.py`): the slit open, short M4 screws across ears
  outside the ring, the drive slippery in the bore, the torque rubbed in where
  the ring presses. Glued to its drive in the reading a ring took all of the
  torque at one edge, half of all it bore. Screws hid in a ring's own wall
  pressed 214 MPa under their heads on a print that bears 50.
- Where a clamp's ears stand counts for as much as how thick it is: the trunk's
  lever bore x1.32 with an ear that ran out where its arm rises over the ring,
  x2.02 with the slit 25 degrees further round. The wall across from the slit is
  what the screws bend most; a line of the nozzle more there took it from x0.97
  to x1.9.
- A margin was read off voxels that lay aslant to a hold, a millimetre from it,
  for the 3 mm were counted in steps along the grid: x0.75 for x1.32, on two
  voxels, gone on every finer grid. Told by how far off they are, whichever way.
- An outline drawn as one belt round rings, bosses and ears, true arcs and the
  lines that touch two (`belts.py`), leaves nothing to round after: laid onto a
  finished ring a block ended in corners of 70 degrees. Holes are cut last, or
  what is laid on after fills them.
- What a clamp turns on is bought (`materials.toml`: `plain`): a pin in the
  print pressed 62 MPa. An ankle's rod ends in a lined ball that tilts 31
  degrees between slim shoulders, where the foot's roll asks 17; a plain
  spherical bearing gives 15.
- Windows are worth their walls where little is borne and little bends: panes
  through the knee's two sockets, in to their tubes, took 26 g of 661 and 13 of
  246 with no margin lost. As a truss the web between the multi-clamp's two
  rings bore x0.59 and x0.91 for 47 and 25 g: the calf bends it across its own
  plane. The trunk's lever's arm, bent in its plane, bears x1.36 as one for
  x1.66, 120 g for 135, and gives a fifth more.
- The voxels never read too much. Against bars, shafts and cones whose stress is
  known, voxels of 2.4 mm read a bar 16 to 40 mm thick x0.83 to x0.97, a square
  bar turned 45 degrees x0.76, a shaft's fillet x0.68 to x0.80. Red specks on a
  cone were taken for the voxels' own stairs; they were none. A grid of 3.6 mm
  read the multi-clamp x0.94, one of 2.4 mm x0.69.
- Half of each big print bears under a fifth of what it may, and one sharp root
  sets its margin: the hip's block bore x1.16 at one spot and x1.63 at the next,
  the knee's stator clamp x0.88 and x1.66.
- Shaped for stiffness (`topo.optimise`, a share of 45 %) the thigh's arm went
  from 480 g to 311 and from x1.34 to x0.46: the stiffest shape knows of no
  peak. Worn down by its own stress a round at a time (`worn_out`), what goes
  taken back where a spot bears too much, the block lost 50 g of 493 at x1.17,
  the arm 41 of 475, the yoke 22 of 325; the hip bends its prints by 265 and
  270 N m at once, and what is left works.
- Tried and left: pockets from the top of the bed down to a floor took the block
  to 442 g where windows through it took it to 441; solid only where it bears
  and walls elsewhere held the yoke x0.98 at 270 g where twelve lines all round
  hold it x1.02 at 244; a round root in the trunk's yoke's notch, x0.67 for
  x0.70 - what is under the notch is too little, not its point.
- Read solid, 72 of 85 prints have a margin; the weakest that bear are the
  trunk's yoke x0.68, the hip's x0.82, the multi-clamp x0.94, the thigh's arm
  x1.00 at 426 g; the block bears x1.28 at 454 g, the knee's stator clamp x1.10
  at 257, the thigh's knuckle x1.26 at 242. The levers and the pectoral crank,
  x0.03 to x0.15, are read on a drive's peak, no design load.
- Filled as their loads ask, up to 17 lines of 0.6 mm, the prints weigh 8.15 kg
  for 4.2 at three lines, and the robot 35.7 kg: more than its ankles hold up at
  their stiffness (34.5 by proportion). The rows are not laid till the weight is
  brought down. The model errs both ways: its guards' 32 struts are solid steel,
  0.56 kg for 0.05 as stock 8 mm carbon tubes, its feet carry a laminate box,
  0.27 kg a side, that no foot has; the hip's pinion, its sector and its
  kingpin, 0.9 kg a leg as drawn, solid, are counted as 0.2.
- What was worn is read again as it is drawn (`windows_found.drawn_back`): a
  smooth curve takes a little more here than the voxels' stairs, and the block
  whose voxels bore x1.25 bore x0.86 once drawn.
- The elements' steps went a voxel at a time: the multi-clamp had no answer in
  8000. A piece parted in some 220 lumps, their moves solved outright
  (`topo_coarse`), takes 200 steps for all its loads at once, the arm's 7 in
  2.2 s for 20.6. Half as long numbers on the card took five times as many
  steps: the large moves drown in their noise.
- Five prints were refused as held by nothing that are well held: a lump that is
  a row of corners turns about itself met by nothing, its middle's sixteenth
  digit made that 1e-27 for the others' 1e5, and the inverse 5e38 the wrong way.
  Left out they take 60 to 110 steps. No answer given was wrong, for each is
  held against the stiffness itself; only refusals were.
- A side drawn in ten slices where it turns at two is ten twisted strips,
  needles 0.0004 mm high to the kernel: the saddle of the hip's block through
  its four outlines is the same solid within 0.0001 mm3, and closes.
- The kernel's own chamfer took one print of six, and that by half. A wedge cut
  along each edge (`chamfered`), turned about its axis where the edge is a
  circle's, left 41 mm of the arm's 1446 mm of sharp edge and 63 of the yoke's
  970. Curves told as splines made that cut minutes long; as true arcs that go
  on into each other a dozen wedges take 2 s. The kernel told the room inside
  one long spline a third too large.
- How near the points of two faces come tells nothing of parts that stand in
  each other: an ankle's lever stood a cubic centimetre in its rod's head with
  the toes down and was told as 0.2 mm off it, and a bought bushing's flange
  half a millimetre in the fork's cheek. Two solids cut with each other at every
  angle tell it (`test_views_clamps.py`). What sweeps past has a millimetre of
  air.
- The head (`necked.py`) is pulled by 2.6 kN that its neck goes 40 mm round. An
  X through its side, hollowed out to an I, or shaped by its load alone, it
  weighed 47 to 62 g and bore x0.26 to x0.6: the load bends it both ways. Whole
  it is 106 g and bears x1.29; ten lines round a core of 15 % are 82 g and bear
  x1.10. The core saves the filament there, not holes.
- The ankle's fork (`ankle_forked.py`) is pushed up its layers, 12 mm behind its
  tube: a cross of ribs in each arm bore x0.71 and one window x0.78. Whole and
  slim, 190 g for 278, x1.04.
- The kernel takes an edge off while little else ends on it. Each cut's own
  edges off before the next, and what runs round an axis drawn square to that,
  left 33 mm sharp of a head where all at the end left 550.
- A shelf that ends in the air is not bridged, however short
  (`solids.unbridged`): asked how far it was to what bears it, 5 mm of one went
  by.
- A clamp's margin went with where its grid stood, the stator's x0.52 to x1.25,
  and no finer grid settled one. What a screw and a drive lay on a print is told
  by where they are. Grown a voxel, as what is told by the print's room must be,
  part of each went over the 2.5 mm slit: 640 N of 1 080 on the wrong ear, and
  the ring's free end 7 mm inside the drive it holds. Laid where they are, the
  ring lies on its drive (`test_views_clamps.py`).
- What is bonded in a print - a lever's pin and sheet, a rod head's steel pins -
  was there where a voxel's middle was, and at a bore's mouth half a voxel of
  print bore for a pin that was not: the trunk's lever x0.37 to x1.22 over the
  eight places. Each voxel holds its own share of it now: x1.30 to x1.41.
- The hip's loads lay on the thigh's knuckle's bonded faces, most of them the
  long spigot's, a tenth as stiff as the tube round it: x0.77. With the tube in
  the case, pushed where it comes out, x1.25 to x1.48, collar and spigot read as
  well.
- The thigh's knuckle stood 110 mm high on a bed 15 mm broad and had no hole for
  a screw or a cable; two of its screws' sleeves stood in each other. On its
  socket's mouth its foot is 57 mm. The sleeve alone bore x0.49: glued outside
  only, a tube is pressed oval where the sleeve ends. With a spigot in the tube
  as well, a cross in that, the glue has both its faces, 91 cm2 for 48.
- Three holes in a row across the slope, two screws' and the cable's, bore
  x0.63. The cable goes out level under that row now, where it bears little.
- The knuckle's core is no saving: three lines round one bear x0.2, seventeen
  all it does. What weighs is its outline.
- A clamp's screws 3.5 mm nearer its ring take 12 g off the multi-clamp and bend
  an ear a tenth less, but their recess eats the ear's root: the stator's clamp
  bore x1.00 for x1.09. They stay where they were.
- A size set in a running module is not in a kept solid's key: a trial so drawn
  read the old form with its screws moved, x1.50 where the form itself bears
  x1.18. Trials are drawn from a copy whose text has the size.
- The knee's hose lay through the roll drive's lever's ring, thicker than the
  band it was, and its pipes in it. The fitting on the calf stands 71 mm off
  that drive now, a swan's neck out. At 66 of the 81 places tried there it hung
  in two ways, 4 to 39 mm apart, and snapped from one to the other: with the
  still fitting 10 degrees round from across the axis, and both arms leant off
  it, it has one.
- The pitch's cover had one of its three screws in the multi-clamp's slit, no
  print round its insert, and stood 0.3 mm off its own lever: nothing asked
  either. The columns stand in whole print on both sides of the slit now, and
  both are asked.
- A cover was a flat plate on posts: its edge free, it bent. The side is turned
  in toward the leg, a flange 3.4 mm thick, 9.4 mm deep where the lever's ears
  leave 10.5, and 4.9 over the rod, whose head sweeps the whole rear 6.0 mm
  down.
- The knee folded to 155 degrees, the calf's roll rod comes 26.6 mm from the
  thigh's tube's axis, from 2 mm under that one's end on down: the knuckle's
  socket has a flat there and is whole above it. Cut on up past the cable's way
  it bore x0.80.
- At that way out, where the bent thigh pulls most, a round hole bore x1.00 and
  4.5 mm more print round it as much. Oval, 4 mm higher than broad, it bears
  x1.18.
- A socket's mouth bears next to nothing: 3 mm slimmer there and 2 thicker at
  the tube's end, the knuckle bears x1.07 on voxels of 2 mm for x0.90, 20 g
  more.
- A drum and a block on it as broad as it is touch along a line, and the kernel
  laid triangles twice: the block is 0.8 mm narrower either side.
- The multi-clamp's band met its cage's floor in a square inner corner that bore
  x0.99: a wedge 2.7 mm broad and 9 high there, x1.26. The rib between its two
  screws' recesses bore x0.90 at one place of eight; 0.9 mm thicker, x1.29.
- A head on a flat seat in a hole that stands up leaves a ledge printed on air.
  On a seat of 45 degrees a countersunk one (ISO 14581) leaves none.
- Two chamfers of 1.5 mm on a wall of 3 meet in a knife's edge. The slit through
  the trunk's clamp's cone had four faces of no area so, and each chamfer tried
  after it was refused: 764 s, for 25 with chamfers of 1.0.
- An ear that ends 1.5 mm over a cone leaves a groove beside it. Drawn on into
  the cone and solid from the ring out to it, the trunk's clamp bears x2.5 to
  x3.5 for x2.2 to x2.6 and weighs 98 g for 115.
- With its ring thinner that clamp's head's recess came out in the hollow under
  the cone: a twenty-fifth of its washer stood on air, and no mesh is broken by
  that. Every clamp's screws are asked for whole print under them now.
- A ring 5 mm thick with 1.5 off its edges stands on 2 mm of it on the bed. One
  of 6 with 0.8 off all four stands on 4.4: no foot, and a section alike both
  ways.
- The pelvis's yoke's soft slopes ahead stood 0.04 mm from the chest's front
  yoke with the trunk bowed 85 degrees and leant 35. Their inner edge stands 8
  mm in now: 1.3 mm of air, and the yoke bears x1.16 for x1.36.
- A build laid on another took that one's mirrored rod for its own: its pitch's
  rod moved, its roll's did not, and a turn of the roll turned one crank 0.70 as
  far and the other 0.47. What moves one rod of a pair states the other away.
- The foot's metal weighed more than its print: a cross of solid steel 152 g,
  and a steel plate behind the ankle with a turned shaft 129. The plate was
  sheet, which no part of this robot is to be, and bore x0.94. The foot's two
  halves reach back to the calf's rods themselves now, 24 mm thick for 8, x1.35
  on 20 g; the cross is a printed hub of 16 g round carbon rods, x3.5; of steel
  one round pin is left. Plate, soles and metal weigh 224 g for 451.
- The trunk's cross had a steel cube of 34 mm in its middle, 300 g. The same
  hub, 17 g, bears x3.4.
- Where a leg's weight is, is worth more than how much. With the calf's prints
  738 g a leg for 472 the slip was met at 7 of 13 starts a wobble apart; with
  its big clamp 76 g lighter at 13; with that heavy and the foot 140 g lighter
  at 12.
- A rod's head 105 g heavy bore x1.40. Crossed windows through its neck took it
  to x0.86: it is a hook, and its inner side bears most. Pockets from its bed
  that leave 7 mm of that side whole: x1.22 at 86 g.
- A spring's spine bears its push by two rails; the ribs between them make it
  16 g for 23. The outermost leaves' roots were rounded out of their blocks and
  stood 3 mm beside them as barbs.
- The springs give 1.4 mm pulled and 3.7 pushed, the foot 1.5 and 3.8 degrees,
  and stand on their stops from 560 and 440 N a rod, a fifth of the most one is
  asked: they take the edge off a blow, and store nothing to speak of.
- Read with walls and its core counted as nothing, the calf's big clamp bears
  x0.34 to x0.37 whether its walls are 3 lines or 8: a thin skin under a drive's
  push bends over what is not there. All solid it bears x1.15 and weighs 620 g,
  where the build's table has 260. The heavy prints weigh more in truth than
  the robot is told.
