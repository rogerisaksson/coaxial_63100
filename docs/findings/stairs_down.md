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

Told the flight, on a run-up of 1.5 m:

- Asked 0.35 m/s the robot goes down the whole flight in two of three
  wobbles - a tread a step, both soles closing on the second tread, 0.41 to
  0.63 m/s - and walks 1.2 m on over the floor below. One of the three stands
  the scene whole (stopped, standing, 0.75 m down). One falls after its stop,
  backing 0.7 m into the last riser; one closes on the second tread at
  0.19 m/s, creeps, and runs from it two treads at once.
- The pace is narrow: 0.33 leaves the first sole short of its band, 0.37
  has the body over its first sole at 0.79 m/s. Asked 0.6 it goes four
  treads and falls on the fifth step.
- From rest 0.3 m before the first drop, the scene's own lay, it falls at
  3.5 to 3.7 s: the lowering begins with the walk's first steps.

## What the descent waits on

The whole-body step, not the pendulum. Through the stance that lowers the
body the step plans its press at the sole's inner heel corner (0.042 m
inside, 0.083 behind) while the law's ZMP lies at the toes and the outer
edge. The step's residuals there: the centre's acceleration none - met, as on the
level -, the height's 343 to 462 (1 to 15 on the level), the angular
momentum's 950 to 5420 (80 to 340). A swing 0.5 to 0.6 m on and 0.15 to 0.30
down in 0.3 s, and the fold, ask more moment than a sole's corners give; the
body turns for the rest.

- Aside: on the level the floor pushes the standing foot 10 to 21 N inward
  at the sole's outer part and the centre's sway turns in mid-stance. In the
  lowering stance the push is 0 to 14 N the wrong way, the foot rolls 1.5
  degrees onto its inner edge, and the centre goes on aside at 0.07 to
  0.11 m/s; the first sole down stands 0.09 m from it, and by the fifth step
  the body goes 0.9 m/s aside. Every fall on the flight at 0.6 m/s is this.
  The push comes back as the lowering comes later (the window centred:
  12 to 25 N), and with it the sole comes down short: reach against sway.
- Along: the body gains 0.2 m/s through each edge step whatever is asked;
  the capture point grows six times in a step where a level pendulum's
  grows 4.5.
- The landing aside does not make up for it. Let 0.03 m near the other
  sole (0.10 as built) the law lays the first sole down under the capture
  point, 7 cm in from where it stood, and asks it there at 12 to 28 m/s^2
  across; the sole lands 1.4 cm in. The step's own guard holds it: a
  swing's place is sprung a clearance aside of the standing sole
  (`postures.poses`, the calf's width). Built so, no fault.
- The moment is the swinging leg's own. A swing down falls 0.15 to 0.30 m
  in some 0.16 s: 23 m/s^2 on a lower leg of some 4 kg, 0.1 m aside of the
  centre and 0.3 m ahead of it - 9 N m of roll, 28 of pitch, 4 and 11 cm of
  press on 250 N. The step's rows weigh the centre 1000, the turns and a
  swing 30, the momentum 0.3: the trunk is held and the sole's press takes
  the turning. The momentum weighed 3: the press comes back to the sole's
  middle aside and the floor pushes 8 to 20 N inward, half the fault gone,
  and the swing's and the knees' rows fall a hundredfold short; the pace
  runs away a tread sooner.
- At 0.35 m/s the pace dies instead: every landing a tread on brakes more
  than a walk whose cruise is 0.33 m/s has - 0.62, 0.44, 0.47, 0.45, 0.35 -
  and on the fourth tread the body rests 0.10 m behind its standing sole and
  falls back. The lowering made no less than the other swing's drop by its
  share brings all 7 wobbles past the flight's stalls (5 before) and stands
  1 scene (2 before): kept as a patch, not laid.

Read and not laid (the lines: `.cache/sole_yaw/`, not in the tree): the
toes-down pitch, held through the swing or through foot placement only (the
ankle's 45 degrees of plantarflexion are not enough on a leg reaching
forward); a landing damped still on its tread (it lands 4 to 8 cm short);
the swing's clock hurried; the ZMP steered to the landing (the step has it
at the sole's front already); a human's cadence; the hips' window centred,
shorter, or steered by the pace; the lowering only as the other sole swings
down (too abrupt for the height's spring); the soles let nearer each other
aside (the swing does not get there).

Left. Two gaits could carry the flight, and neither is a knob's work:

- The robot's own rhythm's, a tread a step at 0.6 to 0.7 m/s, whose pace
  along holds four treads: the swinging leg's moment taken by the arms and
  the trunk, as a human's, in the step's rows and the law's turns together.
- A tread at a time from a stand - the step down from rest: the centre
  brought over the standing sole's toes, the body lowered, the sole set
  down, the weight shifted, the other sole closed. From rest 0.3 m before
  the edge, the scene's own lay, the walk's second step is drawn 0.20 m to
  the brink into a lowering stance and the body tips through it, 0.14 to
  0.63 m/s; the same step is what a stand on a flight and a start from it
  wait on (stairs.md).

Then a flight's pace down in `way.flight`, the scene told its flight and
held.

Sources: Journal of Biomechanics 21 (9), 733-744 (the phases, the joints'
moments and powers); Gait & Posture 15 (1), 32-44, doi
10.1016/S0966-6362(01)00162-X (the stride's time, the stance's share, the
inclinations); PMC4667789 (the five phases down); PMC7435172 (the forefoot's
landing and the knee's load); PMC3747961 (the clearance of a step's edge);
PMC7160724, table 7 (the knee's angles).
