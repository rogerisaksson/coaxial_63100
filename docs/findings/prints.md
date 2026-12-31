# Findings: prints

What the robot's printed parts bear, weigh and lack
(`tools/render/filled.py`, `worn_out.py`, `windows_found.py`, `windowed.py`,
`softened.py`, `chamfered.py`); tests/test_views_soft.py and
tests/test_views_worn.py hold the steps.

- Every print is one closed solid as the kernel tells it, or nothing is read.
  Help given the triangles - corners a hair apart welded, one of no width turned
  over, a needle folded at its foot - hid five faults of form among 85: a yoke
  flush with its arms, two sectors and a hub's round in one plane, a boss as wide
  as the arm it stands on, windows that grazed a cable's bore and an old edge.
  Put right there all 85 close with no help, each room counted by cells too. A
  round tangent to a plane that goes on past it is what makes such a face.
- The kernel's fuse widened the edges of what it was given, and what came next
  hung on that: the elbow's foot came out 53.6 cm3 one run and 28.2 the next,
  both called sound. Told to leave its parts as they are it gives the same each
  time, honeycombs of 1700 faces among them - laid beside the rest before, they
  weighed a guard a tenth too much. A fuse is held to every part it was given.
- A print's strength means nothing unless the drives sit clamped in it: the
  knee's multi-clamp read as an empty hole bore x0.68, x0.94 with the drive's
  ring in its bore. A margin of 1 is the print's 50 MPa under 1.5 times the
  worst load measured; the filament's bars part at 2.35 times that.
- The voxels never read too much. Against bars, shafts and cones whose stress is
  known, voxels of 2.4 mm read a bar 16 to 40 mm thick x0.83 to x0.97, a
  square bar turned 45 degrees x0.76, a shaft's fillet x0.68 to x0.80. Red specks
  on a cone were taken for the voxels' own stairs; they were none. A grid of
  3.6 mm read the multi-clamp x0.94, one of 2.4 mm x0.69.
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
- A side drawn in ten slices where it turns at two is ten twisted strips, needles
  0.0004 mm high to the kernel: the saddle of the hip's block through its four
  outlines is the same solid within 0.0001 mm3, and closes.
- The kernel's own chamfer took one print of six, and that by half. A wedge cut
  along each edge (`chamfered`), turned about its axis where the edge is a
  circle's, left 41 mm of the arm's 1446 mm of sharp edge and 63 of the yoke's
  970. Curves told as splines made that cut minutes long; as true arcs that go
  on into each other a dozen wedges take 2 s. The kernel told the room inside
  one long spline a third too large.
