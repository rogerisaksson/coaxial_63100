# Findings: the flight down

A flight told the robot, going down (`landings.on_floor`, `treads._pick`,
`impedance.ask`): held against how a human goes down stairs. The climb and
the flight's map: [stairs](stairs.md).

## How a human goes down

What the literature of stair gait tells, each line beside the robot's own
number (the sources end the page):

- A stride - two treads - lasts 1.19 to 1.22 s down and 1.40 to 1.47 s up on
  flights of 24 to 42 degrees: 0.60 s a tread down, 0.70 to 0.73 s up, and on
  a run of 0.30 m 0.5 m/s down. A count in a stairwell gives 0.47 s a tread
  down and 0.51 s up. The robot's step lasts 0.43 to 0.52 s whatever the
  floor: a tread a step is 0.6 to 0.7 m/s.
- Down, a leg's stance is weight acceptance, forward continuance and
  controlled lowering, and its swing leg pull-through and foot placement. Up:
  weight acceptance (0 to 14 % of the stride), pull-up (14 to 32 %), forward
  continuance (32 to 64 %), then the swing - foot clearance, foot placement.
- The body comes down on the leg that stands above. That leg's knee folds
  under load through the other's swing and its extensors take the energy up:
  the controlled lowering. Knee flexion peaks near 90 degrees (91 on steps
  of 0.18 by 0.285 m), in the swing that follows.
- The foot that leads touches forefoot first, its ankle plantarflexed. The
  ankle's plantarflexors take the landing, then the knee's extensors.
- A foot clears a step's edge by 1.7 to 3.6 cm. Down, the heel is brought
  clear past the nosing; the toes may overhang the tread's far edge.

## What felled the descent

The scene `stairs_down` tells the robot nothing and its eyes are off: it
walks blind over five drops of 0.15 m and falls 0 of 3. Told the flight (the
same profile, falling) it fell 0 of 3 as well, at 1.17 m/s asked and at 0.4
and 0.6. The scene starts 0.3 m before the first drop, a walk's own start; the
readings below are on a run-up of 1.5 m, where the walk is steady by the
edge - a tread a step, 0.28 m in 0.43 s, 0.64 to 0.68 m/s for 0.6 asked.

- The reach bound first. Through the swing over the edge the standing knee
  stayed at 7 to 11 degrees and the hips 0.83 to 0.85 m over the top floor.
  The swinging knee went straight (46 to 2 degrees) with its sole 0.01 m
  under the top floor, and as it reached down the straight leg swung back
  under its hip: laid 0.13 m past the edge, the sole came to rest 0.07 past,
  its heel on the upper tread's nosing. Past the swing's clock the body fell
  0.11 m onto it: 0.95 m/s down, 1214 N, 3.7 of the robot's weight.
- No controlled lowering was asked. A leg's length was counted from the
  floor's mean a stride behind the robot's centre. That mean climbs a tread
  as the centre crosses it; mirrored, it comes down a tread late.
- Counted from the floor ahead the hips began down and stopped 5 cm lower:
  as the standing sole's heel came up, the level walk's vault took the hip
  whole and asked it up 10.3 m/s^2, back to 0.83 m. That hold keeps a
  trailing knee from folding before a landing. On a flight down the fold is
  the gait.

## What is built

Seven lines, each a human's habit, none of them moving a floor that never
falls (the same bits there; the climb to the digit):

- `landings.on_floor` counts a leg's length from the lower of the floor's
  means a stride behind and a stride ahead of the robot's centre: down a
  flight the one ahead, so the standing leg folds as the other swings over
  the edge.
- `impedance.ask` takes that lowering off the leg's length the standing
  sole's heel rises for (`rocking.rocked`): the vault holds the hip where the
  flight has it.
- The lowering's rate is told beside its place, and the leg's rate and the
  hold's counted from it: the height's spring (7.4 rad/s, critically damped)
  followed the ramp 0.27 s, 9 cm, behind.
- `treads._pick` lays a sole that comes down past a riser down half a sole
  and a margin past its edge, its heel clear of the nosing;
- and a sole before a riser down with its ball a margin short of that edge,
  its toes over it: the band 9 cm long for 3, the brink's sole 6 cm nearer.
- A swing down is over its landing 0.55 through its swing and comes down to
  it over its last 0.45 (`stride.goes`, `stride.clears`): leg pull-through,
  then foot placement. The sole takes load 0.06 to 0.07 s sooner.
- A swing that only goes down goes on at once (`landings.on_floor`). Held
  till it cleared the tread it stood on - as a swing is before a riser up -
  a trailing sole stood 4 cm over its tread through its whole swing, its
  ankle at its stop, while the body went 0.4 m on.

Each of the first three was said before its run and held (the hip asked up
no more than 3 m/s^2 through the heel's rise; the hip 0.683 m as the swing
ends, said 0.725 or lower; the first sole's load at 4.94 s, said by 4.95).
The last three were found by a search over the habits as knobs, 90 runs,
and then said and held in the tree: at 0.6 m/s the first three soles past
the edge rest flat on the first, second and third tread, the centre 0.09 to
0.18 m behind each, where one sole did before.

## How far it stands

Told the flight and asked 0.6 m/s, a run a step. The scenes stood whole -
stopped, standing, 0.75 m down - of three wobbles, by how far before the
first drop the walk begins:

| run-up, m | 0.3 | 1.0 | 1.25 | 1.5 | 1.75 | 2.0 | 2.5 | 3.0 | of 24 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| the walk limping, as it was | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 1 |
| wide and held on it (below) | 0 | 0 | 0 | 3 | 0 | 1 | 0 | 0 | 4 |
| as built, the walk even | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

From 0.3 m, the scene's own lay, the robot falls at 3.3 to 3.7 s: the
lowering begins with the walk's first steps. Asked 0.35 m/s on the 1.5 m
run-up it goes down the whole flight in two of three wobbles and stands the
scene in one; 0.33 leaves the first sole short of its band, 0.37 has the
body over it at 0.79 m/s. Nothing told, 0 of 3 on the 1.5 m run-up too: a
scenario's robot walks blind, its eyes off. With its eyes on, on the same
scene, they lay no floor from 1.5 m before the first drop to the brink,
and the robot walks off the edge.

## What fells it

Aside first. Through the stance that lowers the body the whole-body step
plans its press at the standing sole's inner heel corner (0.042 m inside,
0.083 behind) while the law's ZMP lies at the toes and the outer edge: a
swing 0.5 m on and 0.15 to 0.30 m down in 0.3 s asks more moment than a
sole's corners give (the lower leg's fall alone, 23 m/s^2 on 4 kg, is 9 N m
of roll and 28 of pitch), and the step's rows weigh the centre 1000, a
swing 30, the momentum 0.3. On the level the floor pushes the standing foot
10 to 21 N inward and the sway turns in mid-stance; here 0 N, the centre
goes on aside at 0.07 to 0.11 m/s and the first sole down stands 0.09 m
from it. Every fall at 0.6 m/s on the 1.5 m run-up was this.

- Laid wider where the floor falls ahead - the soles' width times one and
  the floor's fall over the stride ahead, whole from half a riser - the
  sole's inner edge lies where the level walk's press lay: every wobble
  takes the first three treads alike and 3 of 7 stand. Wider by 0.3, 0.6,
  0.8 and 1.2: fell.
- Then the pace creeps, 0.66 to 1.2 m/s over four treads. The hips' line
  down begun ahead of the centre by what the robot goes faster than a tread
  a step, over a step's time (0.35 of a stride at most): 0.66, 0.77, 0.67,
  0.62, and 5 of 7 stand. A gain of 0.7 stands 3 of 4, 1.4 and 2 stand 1.

Over approaches those 5 of 7 are 4 of 24 against 1 as built: 1.4 sigma,
none. The two lines are a tuning to one approach and are not laid. What the
approach changes, each read with one knob:

- A told level floor made the walk limp. `treads.footholds` drew a
  landing toward its band's end within a step of it; on a long tread that
  end is the reach's, 0.35 m ahead of the centre, within a step of every
  landing over 0.10 m ahead. The long step was drawn 3 to 5 cm on, the
  short one not: from the fourth step one sole landed 0.32 to 0.39 m ahead
  of the other and that one 0.14 to 0.25 ahead in turn, and the walk was
  braked - 0.83 m/s at 1.17 asked where the untold walk goes 1.2. The brink
  was met in whatever phase the run-up gave: the last sole 0.04 to 0.19 m
  before the edge, the centre at 0.53 to 0.81 m/s. Laid: a landing is
  drawn only toward a tread's own end, and the told walk is the untold
  one, 0.30 to 0.34 m a step. The climb takes its flight as before - 9 of
  9 walked 6 to 8 s, a stop on the flight 9 of 12 with the same runs
  falling, by sight 6 of 6 - and walked 10 s it ran 9.5 m, off the end of
  its 6 m landing: its scene walks 8 s. The descent stands 0 of 24 on the
  even walk, its centre at the brink at 0.70 to 0.75 m/s.
- A swinging sole is dragged past a landing pinned to a tread's end.
  `stride.goes` damps the sole to the body's speed: right for a landing
  that goes with the capture point, and at one that stands still the spring
  rests kd v / kp past it, 0.065 m at 0.65 m/s. The brink's sole lands
  0.04 m past its band, and the estimate lies 0.01 to 0.03 m behind the
  world by the way walked: the ball 0.056 m over the edge. Damped to the
  floor's speed where a tread's own end holds the landing, the soles land
  within 0.014 m of where they are laid; the climb falls at 3.9 s and the
  descent stands 0 of 24, the centre overtaking soles that land no further
  on than their bands.
- On treads a step's place is the tread's and its time the clock's. The
  linear pendulum with both fixed grows a fault e^(omega T) = 4.4 times a
  step; on the level the landing follows the capture point, on a tread the
  band is 0.09 m long. A swing onto a held landing hurried to land as the
  capture point comes to the step's own offset past it: the first step down
  lands at 0.73 m/s where 1.07, no run, and the robot then stalls on a
  tread and falls back (1 of 24). Slow, the clock still lays the sole 0.22
  to 0.25 m ahead of a centre that needs omega times that, 0.78 m/s, to
  come over it. A step's time has the say over the pace on treads; hurried
  alone it trades the run for the stall.

The climb's scene and the descent's one standing approach both stood on
the pull and the drag. The pull is put right, the climb's scene laid for
it; the drag put right alone fells the climb: met on its aim, the first
sole stands 0.07 m shorter on its tread (the aim is 0.55 of the way to
the band's end; dragged, the toes stood at the next riser) and the pace
runs 0.58, 1.06, 1.43 m/s.

## The first step down, measured

The world's own numbers, run-up 1.5 m, asked 0.6 m/s:

- A fall by the clock. A level landing: the sole 0.4 to 0.7 m/s down as it
  bears, 310 to 590 N, the centre 0.02 to 0.09 m/s down. The first step
  down: the sole 1.3 m/s down, 1815 N (5.5 of the weight), the centre
  0.71 m/s down before it. The hips come down as their line asks, 0.4 to
  0.5 m/s, but through the single stance alone - 0.28 s; level through the
  0.12 s both soles stand -: 0.10 m of the 0.15. The swing hovers over the
  top floor till its hip has passed it, then `stride.clears` lays it down
  over the swing's last 0.45: 0.20 m in 0.16 s, the ask's own rate 2 m/s.
  The leg is at its length 0.03 to 0.06 m short of the tread: the swinging
  knee goes 31 to 2 degrees at 14.8 rad/s, the step's rows burst, the
  standing sole bears 45 N and the body drops the rest.
- Hung from its hip, the sole lands as a level one. Asked no lower than its
  leg reaches from its hip with the knee folded some 30 degrees - the ask's
  rate there the centre's - and its way down begun as it is over its
  landing: 0.22 m/s down, 246 N, the centre 0.36 m/s down through the
  landing; with the hips' line begun 0.10 m ahead, three landings in a row
  at 0.3 to 0.5 m/s and 320 to 360 N. That is the controlled lowering and
  the foot placement. The sole then bears late, the centre 0.05 to 0.10 m
  past the edge, and the pendulum gains v^2 = omega^2 d^2 for every d its
  centre is past the last place the press can stand: the pace grows 0.1 to
  0.3 m/s a step, 0 of 24.
- The press is latched at the heel. As the other leg swings out, the
  floor's press on the standing sole goes from the ball to the heel in
  60 ms, the law's ZMP 0.07 m ahead of the middle the while: a leg of some
  7 kg thrown 0.5 m on in 0.2 s turns the body 40 N m, 0.14 m of press on
  300 N. The soft sole tilts 0.015 rad, `rocker.heels` counts it half on
  its heel, the law's box is its heel half, and the law itself asks the
  pace up 0.8 to 2 m/s^2 through the stance. The box kept whole there, the
  pace comes down a tread at a time - 0.79, 0.80, 0.61, 0.22 m/s - to a
  stall on the fourth tread; with the hung sole it runs again. 0 of 24
  either way.
- A human's cadence alone runs faster. The gym's `stairs_down`, 0.58 s a
  step, lands gently and goes 0.69 to 1.27 m/s over one step: a longer
  stance on a press at the heel. The hips' line led 0.15 to 0.25 m is fast
  at the brink already, 0.8 to 1.0 m/s.
- The heel's rise holds the pace. After a landing the sole stands on its
  ball, a brake; late in the stance the press lies at its heel, a push:
  the press goes back through a stance where a human's goes on. A
  standing sole's heel asked up 0.10 rad by its lowering (`rocker.heels`)
  makes the law's box the ball's line and the foot's contact its
  forefoot through the stance that lowers the body. Begun 0.05 m before
  the hip comes to the ball the pace grows (0.79, 1.02, 1.49 m/s), 0.10 m
  before it dies (0.69, 0.57, 0.46): a brake whose strength is when it
  begins. Begun 0.07 m before and 0.5 m sooner for every m/s over 0.70,
  three and four treads at 0.65 to 0.81 m/s, the first landings 0.2 to
  1.0 m/s down. With the soles laid wider by the floor's fall ahead the
  robot goes down the whole flight from the 1.5 m run-up, 3 of 3, the
  centre 0.14 m behind each new sole; over eight run-ups 3 of 24. From
  most approaches the brink's sole is pinned and dragged 0.075 m past its
  band, its ball over the edge; met there, or the swing hurried, fewer
  stand. And where the flight is taken the robot goes 0.30 m aside over
  it at up to 0.4 m/s, one sole laid 0.20 m out: a sway, not a gait.

Read and not laid (the lines: `.cache/sole_yaw/`, not in the tree): the
toes-down pitch, held through the swing or through foot placement only (the
ankle's 45 degrees of plantarflexion are not enough on a leg reaching
forward); the ZMP steered to the landing (the step has it at the sole's
front already); the hips' window centred, shorter, or a step long; the
lowering only as the other sole swings down (too abrupt for the height's
spring), or no less than the other swing's drop by its share (all 7 wobbles
past the flight's stalls at 0.35 m/s, 1 scene stood); the momentum weighed
3 in the step (half the fault aside gone, the pace runs a tread sooner);
the soles let nearer each other aside (the step's own guard holds a swing a
clearance aside of the standing sole, `postures.poses`); a tread at a time
from a stand, `place` said and a point to rest over told (stalls or runs,
the wide stance no help: 0 of 6); the rhythm's rate following the centre's
speed (a tread a step at any pace, and the pace creeps 0.1 to 0.2 m/s a
tread); a flight's pace down in `way.flight`, a run a step from 2 m before
the first drop (written; the table's second row is read under it, its first
asked 0.6 m/s by hand).

## Left

No knob's work - eleven were read alone and together, none better than
another over approaches - and the climb is rebuilt with it:

- The landings met - the swing damped to its landing's own speed - with
  the climb's aims laid first where its soles stand today, as far up a
  tread as the riser lets them.
- The swing down hung from its hip, as measured, and bearing as the centre
  comes to the edge: the hips down in time, through the stance both soles
  stand in too.
- The heel's rise through the stance that lowers the body, its onset by
  the pace, as read - and the body held aside in that stance, where
  today a wider landing catches a centre gone 0.4 m/s aside.
- On treads a step's time that follows the body both ways: the rhythm's
  own, drive and sway together. A stride turned to a landing alone left its
  sway (`stride.split`).
- The last steps before a brink laid to it over two or three, as a human's
  are, where the last alone is cut 0.10 m today.
- The step down from rest: the centre over the standing sole's toes, the
  body lowered, the sole set down, the weight shifted, the other closed. A
  stand on a flight and a start from it wait on the same step (stairs.md).
- By sight: the eyes lay nothing of a flight down on the plain scene. Why
  is read first - the gaze, the classes, the relief -, the lodge's stair
  apart.

Then the flight's pace down, the scene told its flight and held.

Sources: Journal of Biomechanics 21 (9), 733-744 (the phases, the joints'
moments and powers); Gait & Posture 15 (1), 32-44, doi
10.1016/S0966-6362(01)00162-X (the stride's time, the stance's share, the
inclinations); PMC4667789 (the five phases down); PMC7435172 (the forefoot's
landing and the knee's load); PMC3747961 (the clearance of a step's edge);
PMC7160724, table 7 (the knee's angles).
