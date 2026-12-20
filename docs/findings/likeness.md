# Findings: likeness

The robot as drawn on the page: bare of clothes, the mechanism in a livery,
a rider's guards on the mechanism and a figure's head; dressed, the figure's
clothes over mechanism and guards (`coaxial.graphics.plated`, `guards`,
`livery`, `form`, `likeness`, `garment`, `fall`, `lettering`, `marks`,
`lit`). What stood through the robot as built and the cover's rules:
[body](body.md). The board's findings: [FINDINGS](../FINDINGS.md).

## The figure

- A T-posed figure is read from an OBJ beside the tree (COAXIAL_LIKENESS,
  else the first T-posed one under stunts/3d_models, the folders in number
  order; never the tree's own), the joints found on the figure, the arms
  hung, the trunk and limbs fitted joint to joint to the robot's - a
  shoulder's joint a sleeve's radius past the armpit, the neck on the
  head's axis. A posed figure there is a reference, none to wear: seven
  laid beside the first, 'female_10' read before 'female_1' and the page
  fell on a figure with no arms out to find.
- The robot wears the figure's head, the face in the figure's own skin, the
  hair and the hands, these in a tube's carbon; of the rest of the figure
  the clothes' cloth alone. A face's map's tints are worn 0.72 of themselves
  (`likeness.TONE`): the light raises a lit paint 1.3 fold and the fold to
  cells 1.2 more, and a face in the map's own tints was white where lit, the
  eyes and lips lost.
- The figure's hips and legs are no wider than the robot's own: a thigh's
  reach aside of the hip's joint is the robot's body's
  (`machine.body.figure.BODY`, 84 mm). Fitted by the trunk's scale the
  jeans stood 217 mm aside at the hips where the robot is 179, the tee's
  hem over the jeans 231, and the hem stood into the forearms hanging there.

## Clothes

- Garments a cloth simulator sewed, thinned beside the figure
  (`tools/sim/sewn.py`: 687 990 triangles to 18 190), else a tee lofted
  (`garment`, `fall`). The tee's trunk takes the reach cloth hangs at on
  the figure - over the bust, 0.85 of that reach, never under: fitted row by
  row the tee's own bust hung 80 mm low - and keeps the folds; over the
  armpits the tee lies along each spoke's line up the shoulder to a rim 35 mm
  off the neck: fitted by rows the tee stood a plate at the collar's height.
  Cloth is matt (`lit.WOVEN`), bent at the joints as the figure's is
  (`plated.BLENDS`).
- A straight cut's seam is a line from the hem to the armpit (`fall.SEAM`):
  half taut down a hollow, as on the tee's own figure, the tee stood a tunic
  on the robot - 132 mm aside at the chest, 231 at the hem, the way between
  bent out - and a bustle over the seat behind. Taut, and over the robot's own
  hips, the tee is 127 mm at the chest and 191 at the hem, the back a line.

## Guards

- Bare of clothes (U) the robot is mechanism and guards
  (`plated`, `guards`). Inside each limb is a carbon tube a bone's girth
  (the skeleton's runs: 40 mm across in a thigh, 25 in an upper arm);
  outside the tube, where a rider wears protectors, a slab of honeycomb foam in
  a rim: a shoulder's cap and a guard down an upper arm, one on a forearm,
  one on a thigh's outside, a cup over a knee and a guard down a shin, a
  slat or two under each; on the trunk a cup a side, a sternum's, two
  slats down the belly, a back's over the shoulder blades and a slat
  under that. No shell closes the robot: the tubes, the drives and the
  air between them are what is seen.
- No guard closes a limb: of 24 ways round one, 11 to 13 are bare; a leg's
  inside and back wear none, and the robot's hips, seat and the small of the
  back wear none - open all the way. On the trunk's back no guard stands
  under 0.155 m up.
- A guard is laid on the limb's surface - a body's beside the figure
  (`form`), else the robot's own shell's -, 12 mm of foam under a face
  2 mm over that surface, a rim 12 mm wide round the face, 30 at the head of
  one that bears a name, a rivet in each corner, two struts to the
  nearest tube. Air stands between a guard and the tubes: 4 to 17 mm.
- The surface is the body's, raised where the mechanism stands close - a
  drum, a tube - to 6 mm of air and the foam past that. Told of the
  body's corners and the mechanism's as one, a place the body had no
  corner in was a tube's: a guard sank to within 0 to 11 mm of the limb's
  axis there, through the tubes, and the backing cut through the cells. A
  knee's cup stands 26 mm ahead of the knee's drum.
- A pad is a honeycomb fitted to the rim's window - whole cells across and
  down, a cell's flats the column's sides, 26 mm from middle to middle, a
  groove 5 mm -: 43 cells on a thigh, 38 on a shank and knee, 26 on an upper
  arm, 51 on the trunk. On a lattice of a pitch apart, the cells a twelfth
  of a turn off the window, a thigh's pad kept 13 of the window's cells and
  wore a black margin.
- Under a pad's cells lies a backing no dot of which is drawn
  (`livery.VOID`): seen through the grooves to the tube behind, a pad's
  dots were all lit and the pad a grey slab. What fills a guard is laid in
  rings on the surface: a fan from the middle cut over a thigh's hollows
  and hid the cells. Under the slab the foam is honeycomb too, grey: a
  leg seen from behind shows the guards' insides past the tube.
- Slots through a pad took the cells: of a thigh's a handful were left,
  two dark eyes in the pad.
- Tried on the page before the guards and thrown out: a shell whole, cut
  into a suit's panels (a body in white plastic, a skirt of plastic over
  the seat); few plates in gunmetal carbon, a limb's whole length each;
  guards a third this size (a stick figure: the palette 0.27 to 0.33 from
  the nearest picture's); a carbon shell round a small pad (dark on dark).

## Livery

- Light guards on a dark frame (`livery`), as the pictured robots' plates
  on struts: a tube black carbon under a clear coat, a hard shell's
  (`lit.TWILL` with `lit.HARD`), steel dark, a rim gunmetal, a pad's foam
  near white on the face and grey under, a rivet's and a bolt's head
  bright. In a mid grey the frame and the guards' shaded sides were one
  mass, and with steel left near white a third of the robot was light.
- A drive's motor can and board are anodised magenta, the gearbox a darker
  one (`livery.SERVO`, `GEAR`), as a robot of struts' actuators are: 21
  drives, each bolted (`plated._bolts`) - six heads on either face of the
  can, on a circle 0.72 of the can's radius, 4 mm proud. In the frames'
  blues the drives were grey among grey.
- A hard shell's rim light is 0.3 of a paint's (`lit.HARD_RIM`, a card's
  shader the same): under the whole rim a dark frame's edges were blue, 8
  to 9 of a hundred of the robot's dots in a hue no pictured robot wears;
  1 now.
- A cell's ink is the mean of the dots the cell may draw (`lit.braille`): black
  paint's, never drawn, are no part of the mean - a pad's cells over the black
  backing were half as bright as the foam.
- The carbon's weave is told a cell a thread (`lit_cells._towed`), the coat's
  glint 160 sharp over a sheen (`lit.GLINT`, `SHEEN`).
- 108 835 triangles bare with the figure's head, 309 parts and 285 drawn,
  53 689 dressed. A frame of 110 x 36 cells on the card, 28 of the
  machine's 32 cores at other work: 22.5 ms bare and 17.6 dressed, 18.9
  and 11.9 on the robot's own shell's surfaces. Without a card a bare
  frame is 280 ms and a dressed one 66: of the bare frame's 1.41 million dots
  0.83 are the cranks' and the rods', long thin triangles each sampled by the
  longest edge, as the mechanism's layer was before the guards (1.12
  million); the guards are 0.19.

## Form

- A mannequin's body beside the figure is the surface the robot's guards
  lie on (`form`): a whole body stood arms down, 139 584 triangles, stood
  upright and thinned to 20 561 at 12 mm (`tools/sim/sewn.py --body`: the
  longest side up, the feet - two, apart - down, the toes ahead; a file's
  unit is the maker's, 0.019 the height). The figure has no skin between
  0.93 and 1.31 m - the shirt's and the jeans' -: no body to wear.
- The body's joints are found without the arms out: the mesh taken from the
  floor up, a triangle at the highest corner's height, the legs come to be
  one piece at the crotch (0.918 m of 1.75) and an arm and the trunk at an
  armpit (1.316), 61 ms. A gap across a slab tells an arm from the trunk
  less surely: 56 mm under the armpit an arm stands 19 mm off the trunk, and
  thinned the corners stand 12 mm apart.
- A shoulder's joint is up the upper arm's own line from the armpit, a
  radius under the shoulder's top. Up the whole arm's line - the line
  leans with the forearm - the joint stood 44 mm further back, and the
  trunk's front, laid by the shoulders, 216 mm ahead of the axis.
- The body's heights go joint to joint on the robot's - ankle, knee, hip,
  bust, shoulder, neck, jaw -, the trunk as wide as the robot's hips and
  shoulders stand apart (1.11 and 1.18 of the body's own), the depth and the
  limbs' girth the body's own: at 1.75 m the body has the robot's girths.
  The bust is 0.85 of the body's own, as the figure's.
- Of the body the hands alone are drawn, carbon, in the place of the
  mechanism's own; the rest of the body is the surface a guard is laid on.
  Drawn whole in a livery's panels: a body in a suit, far from tubes with
  protectors on them.

## Lettering

- Every limb's guard is lettered small across the header, and a plate on
  the back under the hair (`lettering`): the type of the joint's drive -
  'MN6007' on an arm, 'U8' on a leg and the spine - and the joint in
  katakana where the header holds both, in a Eurostile and a face that
  holds katakana where the host keeps them (the faces are never the
  tree's; Pillow's own, and no katakana, where the host keeps none). A cap
  is 16 mm; where a header holds not the type at that, the katakana gives
  way first and the type alone is drawn smaller - an upper arm's, 12 mm.
  Lettered down the thighs alone, the label faced away from the page's
  own view, from behind; a header on the back's guard lay under the hair.
- A label is read only where the joint's drive spans the view's shorter
  side - the drive's can fills the view (`marks.read`): on the page at a
  zoom of 21 to 23, a cap 30 to 65 dots high, the glyphs a raster of 64 rows
  a cap to stand solid; at 12 rows, a row 2 to 5 dots apart, a glyph stood
  in stripes. Short of that the label's box is filtered to the box's tone, as
  a texture's coarse level is (`lit.TINT`): the cells under the box drawn
  toward the ink by the share of the box the ink covers, 0.28 to 0.48 - a
  lighter smudge on the header, no glyph. Drawn from 7 dots a cap, braille
  text at medium sizes was clutter over the guards; three sparse lines in a
  lighter ink over the box were lost on the rim. The page zooms to 35.5,
  two of a key's steps past where the smallest drive fills the view
  (`viewpoint.ZOOM`): at the old top of 8 a knee's linkage filled the view
  and no label could be read.
  Lettered across every limb in caps a limb wide the robot's name was
  smeared over each; a word laid sideways down a limb, a cap 8 dots
  high, read as a box.
- A run of a glyph's ink is told by a triangle of the header's rim - along
  the two edges and off the face - and carried by the triangle as the limb is
  posed. Of the triangles near the header's middle the anchor is the one
  furthest out: a guard's rim lies on and under the guard's face, and told
  among all a trunk's cup beat the back's own rim.

## Dressed

- Dressed, the robot wears the figure's tee and jeans over the mechanism
  and the guards (`clothed.dressed`). At rest a corner is under the clothes
  where cloth girds the segment's bone there: within 250 mm of the bone -
  a limb's from the joint to the next's, the trunk's the upright - in 6
  of 8 ways round, told in slabs 20 mm along the bone. What a garment girds
  is not drawn: a triangle all in the garment, and one across the garment's
  end with a corner outside the cloth; what is left across a garment's end
  is a garment's layer, 30 mm, further from the eye (`lit.UNDER`; a card's
  shader and the dots alike). The arms past the sleeves' cuffs, the elbows'
  drives, a forearm's guard, the hands and the neck over the collar are
  what the clothes leave to see.
- Drawn a layer further 40 mm within a garment's end, a guard stood
  through the sleeve at a shoulder and the neck's drum through the
  collar: no layer holds what stands 30 mm past the cloth. Told from a
  side - a part's dots with cloth close behind them - the clothes were
  stood through in 1 433 dots in 42 poses from 8 sides, 1 011 with what
  stands outside the cloth by a garment's end not drawn, and of the last
  the eye found none: an arm hung beside the trunk was counted for the
  trunk's tee behind the arm.
- What stands out of the clothes is told from no side
  (`tools/sim/shown.py --out`, `stood_out`): about a segment's bone as
  posed, cloth girds a slab 20 mm thick where the cloth stands in 18 of 24
  ways round, and a point a slab and more within a garment's end stands
  out where the point reaches 6 mm past the furthest cloth that way. Held
  to the test are a part's points that a garment girds as the robot stands,
  what stands by a garment's opening - the last girt slab or the one past -
  and a garment's under another: 1 521 points, none of them out in 42
  poses.
- Cloth bends at the joints spanned (`drape`): a garment on one side
  bends whole; one across both sides - a seat between two hips - takes
  each thigh's bend by how near the hip a corner stands, half of each on
  the middle, the reach kept from the hips' places so weighted. Masked by
  side, a shin's cloth bent the outer half alone and tore 86 mm at a
  knee bent 90 deg, 120 at 150 deg; the seat's corners on the middle
  followed neither leg and tore 171 mm in a squat, 58 in a stride - the
  robot as built too, 75 and 92 mm. Now a knee bent 90 deg stretches the
  cloth 26 mm at the most, a stride the seat 23. Averaged, a corner
  between two turns sank to the chord: the reach from the weighted
  joints is kept to 1e-16 m.
- The jeans' hem lies at the ankle (0.381 m down the shank, the ankle
  0.38) and bends with the foot over the last 60 mm, wholly at the joint
  (`plated.BLENDS`): the hem stays in place on the shoe. Rigid on the
  shin, a shin leant over the foot and the shoe's instep stood out of the
  jeans' front - 745 points up to 110 mm out in a squat, 1 698 kneeling,
  319 at an ankle bent 50 deg; none now. The toes down, none either way.
- Cloth tears where an edge grows past 6 times the edge's own length
  (`shown.torn`): the standing length times how folded the corners lie
  there - where the figure's arms were hung the armpit lies folded, a
  likeness's uv tells how much (`likeness.worn`) -, a dot's at the least.
  In the 42 poses a bend stretched an edge 4.4 times at the most (a knee at
  150 deg; a trunk bowed 85 deg 4.3), a corner the neighbours left behind
  7.6 to 15 times. Told by the standing length alone, a folded armpit
  opening as the arm rose read as torn, 7.6 to 10.9 times.
- Of jeans under a tee what the tee covers is left out, and what is left
  under the hem is tucked 12 mm toward the bone (`clothed.TUCK_M`): whole
  under the tee the jeans stood out of the tee in 238 points at a hip bent,
  110 with what the tee covers left out. The last 95 were the count's own: a
  way round the bone with no cloth was told as cloth passed.
- Not held: a point no garment girds standing nor stands by an opening.
  An arm bent into a hip at a spine rolled 35 deg is the pose's, and a
  shoe's toes stand before the shin, past the hem, where the toes rise.
- Told by the cloth before a corner - from 6 of 8 ways round the upright,
  15 mm of grace - a shin's plate stood white through the jeans: the sewn
  leg lies 30 mm behind the straight shank. How far out a corner stands is
  nothing to whether the limb is in a garment.

## Held to the pictures

- The robot bare of clothes is held to the pictures of robots beside
  the tree by image analysis (`tools/sim/alike.py`, `--png` the two laid
  side by side). A picture on a white ground is cut out of the ground; the
  robot is drawn T-posed from the front, dots on black, an unlit dot black
  as the ground - the robot's darkest. Both are measured alike: the
  shares of what is seen that are dark, grey, light and of each hue, the
  picture's own white the brightest; how much of the outline is air; how
  much of the image is edge; how thick the parts are. The robot's head is a
  figure's likeness and no part of what is held.
- The pictures: white plates on a black frame - dark 0.43, grey 0.32,
  light 0.24, air 0.093, edge 0.285, girth 0.109 - and gunmetal plates,
  magenta actuators - dark 0.48, grey 0.20, light 0.16, magenta 0.13, air
  0.059, edge 0.184, girth 0.154; their palettes 0.21 apart. The robot:
  dark 0.30, grey 0.36, light 0.22, magenta 0.12, blue 0.01, air 0.063,
  edge 0.322, girth 0.073 - alike: the robot's palette no further from a
  picture's than the pictures lie apart, no hue no picture has, the
  pictures' least air, edge and girth by half at the least.
- Wrong colours and wrong styling fail: the mechanism in the frames' own
  paints lies 0.24 from the nearest picture, 0.23 of the mechanism in hues no
  picture has; the robot's drives in another hue, 0.15 of the robot; a body
  with no air, 0.000 of 0.059. A hue is a picture's from a twentieth of the
  picture: at a fiftieth a highlight's blue was a hue and drives in cyan
  passed.
- The pictures are never the tree's: where none lie beside the tree the
  robot is held to what the pictures measured (`alike.PICTURED`), and a host
  that keeps the pictures holds those numbers to them (test_views_bared).
- Counted of the lit dots alone the robot was a tenth dark - on black the
  dark is what is not drawn - and with the guards a third this size the
  girth was 0.060, a frame of sticks.
- Arms out (`arms_out`), what hangs on an upper arm - the tubes, the
  guards - was turned twice: one arm's stood up beside the head, the
  other's hung down. The turn is the segment's alone.

## Screens and marks

- The closed shell under clothes, drawn where no figure is found, is
  carbon fibre under a clear coat (`lit.TWILL`, `panels.SHELL`): a dot of
  the shell held to a twill's screen in place of the blue noise, two of four
  dots along a row lit and a dot aside a row down, the rib rising to the
  right where the surface faces right and to the left where left. The
  screen rides the colour's fourth byte, a card's alpha and
  `lit.light`'s alike - a hard shell's twill a quarter over the hand -;
  the twills are kept whole a raster's size and copied in where due,
  0.44 ms at 150 x 75 cells where told a dot at a time took 2.8.
- A mark is a row of segments told by corners of the guard, drawn a dot
  wide where the guard's surface faces the eye by 0.25 and no more than 15 mm
  of the frame's own depth stands before the mark (`marks.layers`): in the
  mark's ink alone in the cells (`lit.ALONE`), the guard's dots there not
  lit - else the cell's one ink made a stripe a band. Sifted by scale and
  facing before being drawn.
