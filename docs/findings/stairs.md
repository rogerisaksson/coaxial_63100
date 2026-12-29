# Findings: stairs

A flight told the robot (`worker.told_floor`, `modal.MAP_*`): each swing onto a
tread (`treads.footholds`, `landings.on_floor`), the robot's height over the
incline, the scene `stairs` (0.15 x 0.30 m treads); the bench and the blind
scenes: [scenarios](scenarios.md).

## Up the stairs told

- Told the flight (not kept): each landing onto the nearest tread held from
  lift-off and cleared over the highest floor between - the first sole on the
  first tread at 2.66 s, the second swing 0.54 m to the second as the robot's
  centre of mass ran to 0.94 m/s and lifted the standing sole, down at 3.23 s;
  chosen nearest the robot's capture point each pass, the landing flipped
  between treads a pass before touchdown and the toes met the next riser.
- Kept, measured on the stairs scene, the robot's walk unmoved (0.70 m/s, 409
  J/m, 2.56 off): the flight told at 0 s where the robot starts (told at 0.5 s
  from the robot's place, the first riser stood 2.4 cm nearer than told); the
  robot's height over the floor's integral mean a stride behind the robot's
  centre (`treads.floor_mean`: two heights' mean stepped 7.5 cm a nosing; the
  mean ahead and behind read the legs 7.5 cm short at the telling, 45 and 23 N
  on the soles at 0.75 s, 0.5 m off the stairs' side); a foothold the band's
  point nearest the natural landing (the band's middle pulled a swing bound 4 mm
  past the flat's end 21 cm back behind the swing's own sole); the foothold's
  tread by where the sole will touch down, the natural landing carried the
  robot's cruise over the swing's time left (`meets` sits at the stance sole at
  lift-off: held from there the right stepped 3 cm beside the left at the
  stairs' foot; e^(omega t) from the robot's ZMP foresaw 0.44-0.75 m and lunged
  onto the tread 4 cm past the capture point); a swing on only as the sole's
  lowest point clears the highest floor between the sole and the landing (0.57 m
  on and 0.3 m up in one 0.43 s swing ran the knee to 18.9 rad/s, past the
  drive's 16.8, and came down 20 cm short with the toes on the nosing).
- Not kept: the robot's height by the legs' loads (the chairs fell 3 of 3 laid,
  snow 2, the run leap lost the flight phase, the viewport's errands fell); the
  trailing sole let go only with the robot's capture point in the landed one
  (0.64 m/s, 450 J/m); a swing's own lowest point held clear (491 J/m, the
  robot's pelvis rolling 4.3 deg).
- Kept afterwards: a landing drawn to the tread's end by how near the end lies
  within a step (by the natural landing alone a sole came down 6-9 cm ahead of
  the robot's centre where the takes' feet land 14-25, and the pull-up pushed
  the robot past the stance toe at 1.0 m/s: three treads, down on the fourth);
  the told map's last cell open past the map's end (at the top landing's told
  end the landing was drawn 37 cm back to the last band and the robot stumbled
  at 8.5 s); the told floor read over the floor felt under the robot's standing
  soles each pass (anchored at the telling, the observer's height drifted 1.2
  cm/s on the landing - dead reckoning, by design -, the told treads sank under
  the felt floor with the drift, each swing was driven under the floor, 549 N at
  a landing, and the robot stepped off the landing's side at 14.4 s).
- Stands: the flight of five, 0.747 m, walked on to 5.2 m and stopped on the
  landing, rolled 0.3 deg, laid 0.2 mrad either way the same (3 of 3; the scene
  is the bench's, not test_scenarios'); the robot's walk unmoved. The takes at
  the robot's size (Ascending Stairs, Walking Up The Stairs): a run a step at
  0.57-0.70 s, the hips 0.30-0.36 m/s and 0.6-0.7 m/s up at most, the foot up
  first then on, 5-9 cm over the tread, the knee 75-90 deg at landing and 7-11
  rad/s at most, the hips 0.1-0.14 m behind the stance foot at toe-off,
  0.14-0.25 behind the landing one; the robot's own climb at the walk's 0.54 s
  step.
- `stairs_walk` said over the flight instead of the walk's twist (the say path
  unchanged): the committed text falls at the third tread (3.56 s, the sole
  landing 0.30 m behind the robot's centre); with the takes' numbers (0.77 Hz,
  drive 0.53, lift 2.5, the axial spring 1200/380) at the second (2.77 s), the
  beat still the walk's 0.55 s: a text's frequency does not reach the robot's
  loop by `say`. The climb's cadence, lift and pull-up belong to the steering
  table's rise axis (se2, in rebuild), a tread a beat.
- The stairs takes judged on their own flight at the robot's size
  (`floor.TAKE_RISE_M` 0.21, `TAKE_RUN_M` 0.225, the window from the robot's
  first tread, `staged.STAIRS_TAKE_S`): the robot climbs the five treads
  0.25-0.3 m low (the legs read 1.4-2.2 units short the whole way, knees 85-135
  deg where the takes' land at 75-90), both knees at 168 of 171 N m and 20-23
  rad/s past the drive's 16.8 unloaded, the shoulders at their 51 N m 3-6 % of
  the climb; on the fifth tread the spring discharges, a hop at 1.57 m/s up,
  down at 5.2 s. Within the takes' widths meanwhile: ended 0.46-0.50 legs of
  0.55-0.56, travel 0.42-0.49 of 0.57-0.58; the head not. On the bench 3.0 and
  2.5 widths off (2.0 and 1.5 on the 0.15 x 0.30 flight with the window on the
  landing). The steep flight wants the takes' tempo and lean a beat: the
  sequencer's.
- The takes' flight climbed by the walk with modifiers (`gait.modified`,
  scratchpad stairs_mod.py): the plain walk falls on the fifth tread at 5.2 s,
  the robot's knees at 168 of 171 N m and 21-23 rad/s (the no-load 16.8) over
  the climb, the step shrunk 222 passes; the pace alone (0.86 Hz) falls at 5.0
  s, the stride alone (0.38, a tread a step) at 4.5 s with both soles on the
  third tread, the lean alone (7 deg) at 3.8 s with the robot's centre ahead of
  the landing sole, all three at 3.8 s. On the performance build (the U12 knees,
  250 N m) the robot stumbles on the third tread at 4.2 s: the swing rises 0.18
  m in place against the riser and lands where the sole left. The robot's centre
  lands 0.09-0.24 m behind each landing sole, the takes' 0.14-0.25.

## What felled the climb since

The scene `stairs` is held by no test. Three wobbles a commit
(`tools/sim/scenarios.py --one stairs`), searched over the 2454 commits from
631ac4772, where the flight stood 3 of 3, to 995c1aa2, where the robot falls 0
of 3 at 3.3 to 3.5 s, its pace risen from 0.55 to 1.8 m/s over two treads.

- The first break is 74a69f6ff, the master bus (917b3f744 and the eight
  commits before stand 3 of 3). Of that commit's changes one alone fells the
  climb: with the tank's detector never tripped the flight stands 3 of 3; the
  slew and the jerk unclipped, the buffers taken out, the heel's cap back at
  0.6 rad, each alone, 0 of 3. The detector takes a climb's work for a limit
  cycle.
- With the tank off the next break is 4fb5594e8, the step's torques within the
  drives' back-EMF bounds (5e9aaf31f stands 3 of 3, the tank off). Both off,
  3 of 3 there. The climb that stood asked the knees 18.9 to 23 rad/s where the
  drive runs 16.8 unloaded: it stood on torque no drive has at that speed.
- On 995c1aa2 the tank off alone changes the run and not its end: 0 of 3, down
  at 3.2 s; the slew and the jerk unclipped, the same run to the digit. Breaks
  after 4fb5594e8 were not sought: a climb the drives can give comes first.

## The flight as the eyes tell it

The scene `stairs` tells the robot its flight (`worker.told_floor`); the
climb is to be judged from what the camera sees. Measured at the lodge's loft
stair, five treads 0.15 m by 0.30 m, the robot posed 0.6 m and 0.3 m before
the first riser, four looks level and four by the gaze's lower row:

- The map's things (`voxels`, 0.10 m) do not carry a climb: no first or second
  tread among them in the lane, the others' edges up to 0.1 m off, their
  classes changing between `stairs`, `stool` and `table` as the robot nears.
- The looks' own points do: in 2 cm bins along the way, the height 80 % of a
  bin's points lie under tells all five risers within one bin and the tops
  within 6 mm.
- `machine.eyes.relief` keeps them: each 2 cm cell of the floor its last
  eight heights, a lane's bins their share. Kept as its highest alone, a cell
  before a riser took the nosing's smear for its top and the upper risers
  were told 2 to 4 cm near. From 0.6 m: risers at 0.60, 0.90, 1.20, 1.50,
  1.82 m (built 0.60 to 1.80), rises 0.148 to 0.155.
- A map kept over an approach holds a tread's level to 1 to 2 cm, not to
  one: two stands' looks are laid about 1 cm apart in height and were 2 cm
  along (the mosaic's own scatter, weighed since: sight.md), and the share of
  the mix lies over either.
- Posed 0.3 m before the first riser, the gaze's rows as they are (level and
  30 degrees down of the eyes' rest) show the lane from 0.53 m on; the gimbal
  at its end, 35 degrees, from 0.39 m: the riser's foot stays hidden. The
  neck bowed 10 degrees shows the lane from 0.17 m on and the first riser at
  0.28 m (built 0.30); 20 degrees from 0.03 m. The gaze turns the eyes alone:
  a stair's foot that near is seen only as the head bows.
- So the head bows (`machine.eyes.foot`): the gaze looks at the foot of what
  rises nearest ahead on the lane - a riser of the floor the eyes laid, or
  what stands there with its foot unseen - and what lies under the eyes'
  reach the neck takes, 20 degrees at most (`motion.control` adds the bow to
  the neck's posture). In the loop, set down 0.27 m before the first riser:
  nothing laid in 6 s before; with the bow the neck at 19 to 20 degrees and
  all five risers in the map by 3 s, within 3 cm of where they are built,
  rises 0.144 to 0.155. Bowed, each riser is told 1 to 3 cm far.
- The lodge's floor gives the stereo next to no points (4 of a lane's 80
  under 5 cm): a foot stays unseen however long it is looked at. A veiled
  foot is therefore looked at once it has had its looks; toward the stool the
  head bows once and is up again within 2 s, on the open floor never.
- The lane's level is the lower sole's in the things' frame: the law's own
  floor (`modal.FLOOR`) drifted 5 cm as the robot trod in place.
- The floor the eyes lay reaches the footholds (`modal.MAP_*`) where no scene
  told one. Not yet a climb: the cocoon holds the robot short of every thing
  over its ankle, a tread too, and the told flight itself falls (above).

## What the climb waits on

With the eyes on the robot now comes to the loft stair, sees it, steps onto
its first tread and falls 2.8 s after it was asked ahead; the told flight
falls alike. Measured on the told flight, the law as it stands:

- No pace climbs: 0.15, 0.25 and 0.35 m/s asked, 0 of 3 each (0.50, 0.69 and
  0.90 before). Asked 0.15 m/s the robot went 1.0 m in the 3.8 s it walked,
  0.57 m by its asking: its pace runs from it on the flight.
- The rhythm's rate follows neither the asking nor the flight: 6.03 rad/s as
  the walk begins (a step 0.52 s), 7.2 from 3 s on (0.43 s), the same to the
  digit at 0.25 and at 1.17 m/s.
- At 0.25 m/s a swing on the floor is 0.38 to 0.46 s in the air and lifts the
  foot 4 cm. The first swing onto a tread is 0.73 s in the air, 0.145 m up at
  its most of the 0.19 asked, and lands 0.10 m up; in that second the body
  goes 0.39 m, asked 0.25.

That read the wait for the lift. The law replayed in Python beside its compiled
self, one swing a probe:

- The lift is neither slow nor bound. The foot is 0.145 m up 0.17 s after it
  leaves, no joint of the leg at a torque bound in any pass, the bus's slew
  and jerk let off the same run to the digit.
- The ask is not low: 0.19 to 0.20 m over the law's floor in the first fifth
  of the swing, the landing a rise over the standing sole.
- The sole stalls at the ankle's stop. A swing not yet clear of the tread was
  held where it was (`landings.guarded`), behind the hips; lifted there the
  knee folds back, and a level sole then takes the ankle to its -50 degrees
  with the sole 0.117 m up (0.5 m/s) to 0.170 (0.25 m/s) - under the tread's
  clearance, so the swing was never let go and came down on the nosing.
- Held instead with its toes a margin short of the first riser up on its way
  (`treads.brinks`), the same swing at 0.25 m/s clears: the hip flexes to 45
  degrees, the ankle stays 3 inside its range, the sole is 0.193 m up and let
  go at 0.61 of its clock. At 0.5 m/s the hips are past the held sole 0.2 s
  later and the ankle stands at its stop again (0.147 m).
- That swing lands where the law aims it: its middle a margin (1.8 cm) past
  the riser, its heel off the tread (`treads._pick`). At 0.25 m/s both soles
  come onto the first tread so (the sole at the tread's height, 310 to 330 N
  on it), and the second riser fells the climb: a swing 0.22 s in the air
  gets to the second tread's height, not over it, and comes down at its
  brink.
- With the rhythm lowered by a probe's hand to 0.85 or 0.7 of its rate the
  second swing goes for the second tread at once, rises to within a
  centimetre of its release, and comes down with its toes on that tread's
  nosing and its middle over the first; the pace then runs from the robot
  (1.3 to 1.7 m/s) and it falls. Lower still (0.45 to 0.6 at 0.30 m/s) falls
  alike; the walk on the floor lives at 0.5 to 0.8 of its rate.
- The lift is slow against its clock. The height is asked whole in the first
  fifth of the swing, 0.08 s; the sole follows on the swing's own spring,
  some 10 rad/s by the accelerations asked of it: 0.3 s and more for the
  0.3 m from the floor to the second tread.
- The same stall met the swing at the second riser with its sole under the
  hips: 0.148 m up, the knee at 84 to 87 degrees, the ankle at its stop. A
  level sole a rise up under the hips wants the knee near 87 degrees and,
  the ankle 0.13 m behind the hip joint, more than 50 at the ankle. As the
  swing leaves its sole is pitched 31 degrees heel-up with the ankle at 7;
  the law levelled it over the first fifth of its clock (`stride.rising`),
  and the ankle ran to its stop as it did.
- So a swing held for a riser is asked the heel-up pitch a sole leaves the
  floor with till it is clear, then the rock's own (`rocking.held`). Let
  off its pitch whole it hung 39 to 69 degrees heel-up, reached the second
  and third tread for the first time and landed on its toes. Asked the
  heel-up pitch the ankle stays inside its range, the sole is 0.24 m up and
  let go at 0.71 of its clock, and levels as it goes on.

With the two - the hold short of the riser and the heel-up pitch till clear -
the told flight is climbed within the drives' bounds: the scene `stairs` at
its own pace 3 of 3, 0.746 m up of the flight's 0.75. The sill, the rug, the
hole and a slope up and down stand 3 of 3 as before; the flight down, the
lodge's stair and a slope across fall as before.

Not the cause, each tried and put back: the swing's time (the rhythm lowered
by a probe's hand, alone or with the pace tied to it, falls alike; the walk
on the floor lives at 0.5 to 0.8 of its rate); a clock that waits for the
sole (it stops the body, and the swinging leg is then stretched to the floor
by something that is not the sole's own ask - not found); the drives, the
bus's slew and jerk. The swing's own spring up is 20 rad/s, critically
damped: clear of a first riser 0.19 s after it leaves, as measured.

## The loft stair by sight

Nothing told: the robot set down 0.3 m before the lodge's loft stair, its
eyes on. The robot bows its head to the stair's foot, lays the flight from
what it sees, and asked ahead climbs it: the pelvis 0.70 m up 5.2 s after the
asking, on the loft at 0.75 m after 6.7 s. Three things stood between the told climb
and this one, each read off the loop:

- The cocoon barred the first tread. Pieces of the tread's own top, 5 to 10
  cm across and 0.1 to 0.35 m beside the lane, were no floor's own by "the
  lane crosses it"; a tread runs across the robot's whole width
  (`relief.trodden`: within its radius of the lane).
- The lane was laid anew once the robot stood 0.1 m beside it, 0.13 m left
  of the stair's middle on the fourth tread, and the new lane told nothing:
  its start level was the sole's, set a metre back where the relief holds
  the treads climbed, three rises lower. A lane the robot has drifted beside
  is now moved aside under it, its start along it and its level kept, and a
  level run seen where a lane begins takes the place of the level given.
- Bowed, each riser is told 1 to 3 cm far of where it is built; the climb
  stood that.

From six starts at 0.5 m/s and one at 0.8 the climb by sight stands 3 of 6:
0.30 m before the riser at the stair's middle, 0.05 m left of it, 0.25 m
before it. The climb fails 0.05 m right of the middle (three treads up, then back
before the riser, the map lost on the flight), 0.35 m before the riser (down
on the floor before the stair) and at 0.8 m/s (down on the loft). None of
the three is traced yet; the told flight stands 3 of 3.

From 35 starts, 0.22 to 0.34 m before the riser and up to 0.10 m either side
of the middle, at 0.5 m/s: 15 stand. With each look laid by the estimate's
step (sight.md) the risers are told 0.24 cm off in the mean and 2.1 at worst,
where they were 0.70 and 4.0 - and 15 of the same 35 stand as before. What
fails the climb is the stride, not what the eyes tell: by [steps
placed](step_up.md) 26 of the 35 stand.

## The pace on a flight, and a stop on it

A stop asked on the told flight fell 0 of 3; only one asked at the top stood.
The brake is not what fails. To the top the climb stopped at 2.4 s goes as
the one walked whole, step for step, and both run: 0.51 m/s at the first
riser, 0.86 to 0.94 by the fourth tread, a last swing of 1.1 m onto the
landing - there the walk lands at 0.79 m/s and stands, the brake at 1.38 and
falls.

- The soles are laid a tread a step by a cruise held to 0.52 to 0.65 m/s, and
  each swing keeps the tread it left for; the body was driven at what was
  asked, 1.17 m/s. Against the law's own capture point the landings fall 0.06,
  0.16 and 0.25 m short, the fourth under the centre itself, and the body is
  faster each step.
- The pace has to fit the treads. Asked 0.6 m/s the climb is even and stands
  3 of 3, and stopped on the flight 7 of 9 stand (0.78 against 0, 2.4 spreads);
  0.5 m/s falls, 0.7 stands 1 stop of 3. The rhythm follows neither, so the
  window is narrow: a run a step is 0.57 m/s as the walk begins and 0.69 once
  its rate has risen.
- So the pace is held where it is governed (`way.flight`, beside the cocoon's
  cap): from 0.6 m before a flight's first riser to 0.3 m past its last, no
  faster than a run a step at two steps a second. The scene stands 3 of 3,
  stops on the flight 7 of 9; by sight a climb asked 0.8 m/s, that fell on
  the loft, stands on it.
- A pace asked under the flight's is left as asked. Raised to the flight's in
  the governor the asking was let go on its way and the robot stood where it
  was; the climb asked under 0.55 m/s still falls.

The two stops of nine that fall stand 3 to 4 s first. The robot comes to
`stand` with a sole on each of two treads, both whole on them. The stand lays
the lower sole's landing beside the upper, a riser up, and does not take that
step (no need of one: its capture point lies between its soles); the lower
sole, bearing 0 to 26 N with the body over the upper, is drawn back along its
own tread instead - 0.75, 0.66, 0.60, 0.54 m - and off its rear edge. A
closing step on a flight is not built.

A need of a step laid on such a stand (the rhythm still, both soles standing,
the floor told under them not one level) was tried and put back: where the
beat reads it the stand steps on, and a step up a riser from rest fails as
often as the stand it replaces (6 of 9 stand for 7). Stopped on the flight and
asked on again 3 s later, 3 of 9 reach the top and stand - of the seven that
stood, three. From a stand on the second and third tread the lower sole goes
two treads up and the body is at 1.0 m/s with its pelvis 0.2 m under its
soles' treads, then 2.1 m/s, the governed pace 0.60 throughout: the cap holds
and the start from rest on the treads throws the body forward all the same.
A climb asked slow with its rhythm lowered to keep a run a step (0.30 to 0.50
m/s at 0.5 to 0.85 of the rate) falls four of four. What is left of the
flight - a stand that lasts, a start from it, a slow climb - is one thing:
a single step up a riser from rest.

## The climb's margin

- Walked through, the told flight stood 9 of 13 wobbles, -6e-4 to 6e-4 rad,
  a stop on the flight 9 of 12, by sight 6 of 6; with the told floor laid from
  the ankles 13, 8 and 3. What follows was read on the first; what was tried
  since is [the stride's states](stride_states.md) and [a step
  placed](step_up.md).
- Seven runs read take their soles in one order to the same treads through
  the sixth landing. Three falls part at the seventh: the left sole comes down
  on the fourth tread beside the right (1.31 m) where the climb lands it on
  the top (1.51 m). The fourth fall is no climb's: on the landing the path
  bears left 0.1 m a step from 7 s and leaves its side, 0.5 m off.
- The toes scrape up a riser's face in a run that stands and in one that
  falls. A sole lands with its toes at the riser or a centimetre short of it:
  the band keeps 1.8 cm, the law's aim lies 0.3 to 2.2 cm past the band's end
  as the world measures it, and the toes go 1.3 cm on as the foot lifts. The
  tip slides up the face pushed back 20 to 140 N and held down 15 to 90 N by
  its friction. Clear 0.08 s later, the swing is 7 cm under the top when its
  lift turns down; held at the last riser, the sole comes down there, on the
  fourth tread; from two soles on one tread the next step catches that riser,
  its push on the face taken for a landing.
- Five changes tried, each over the 13 wobbles told, 12 stops on the flight and
  6 starts by sight (main's 9, 9 and 6). The band 3 to 5 cm shorter before a
  riser: 0 told. The hold 3 to 5 cm further back, or in place: 11 to 13 told,
  5 to 8 stops, 2 to 4 by sight. The hold drawing a sole back to its line: 11,
  4, 4. A held sole damped against the floor in place of the robot's speed: 0
  told - without that push, by `stride.goes`' own count an aim 0.10 m ahead
  at 0.5 m/s with 0.3 s left, the climb falls at every wobble. A sole's load
  counted as the floor's push up, where it sums its contacts' normal forces
  whatever way they point and a riser's push on the toes' tip is load: 8, 1,
  5. Each trades the told flight for the stops and the sight, or breaks the
  climb: it is held by how its faults fit each other.

- What the riser's push does, read with and without it. The lift is its ask's
  either way: a swing from two soles on one tread rises 0.143 m in 0.24 s,
  heel-up 33 to 35 deg, the two within 5 mm. The way on over a nosing begins
  with no clearance, and a toe that bears on the nosing's edge is taken for a
  landing. The push is the climb's brake as well as its guide: without it
  the pelvis goes 0.22 -> 0.77 m/s while a swing waits 1 to 7 cm up, where
  main marks a step in place at 0.08 to 0.23 m/s.
- A swing let on a riser at a time, a held sole damped against the floor, and
  no landing by a touch while a held sole is over its own tread: 13 told, 8
  stops, 3 by sight - the told flight whole, the sum main's. A brake of the
  cruise while a swing waits, none or what the standing sole holds: 13 told,
  0 to 7 stops, 1 by sight. What is left is the pace of a step up from two
  soles on one tread.

## The flight down

How a human goes down, what felled the robot's descent, the three lines built
on it and what the descent waits on: [the flight down](stairs_down.md).
