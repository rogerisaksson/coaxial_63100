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

Four lines, each a human's habit, none of them moving a floor that never
falls (the same bits there):

- `landings.on_floor` counts a leg's length from the lower of the floor's
  means a stride behind and a stride ahead of the robot's centre: up a flight
  the one behind, as before; down a flight the one ahead, so the standing leg
  folds as the other swings over the edge.
- `impedance.ask` takes that lowering off the leg's length the standing
  sole's heel rises for (`rocking.rocked`), so the vault holds the hip where
  the flight has it.
- `treads._pick` lays a sole that comes down past a riser down half a sole
  and a margin past its edge: the heel clear of the nosing.
- The lowering's rate is told beside its place - the centre's speed along the
  way times the floor's fall over the stride ahead - and the leg's rate and
  the hold's are counted from it.

Said before each run, and held. The hold: the hip asked up no more than
3 m/s^2 from the heel's rise to the swing's end (-0.2, -2.7, -2.8, 0.0), the
standing hip 0.785 m or lower there (0.762). The rate: the height's spring
is 7.4 rad/s, critically damped, and follows a ramp 0.27 s behind - at the
flight's 0.34 m/s, 9 cm, the lag seen; told the rate, the hip is 0.683 m as
the swing ends (said 0.725 or lower), where the lowering asks it, and the
first sole over the edge takes load at 4.94 s (said by 4.95; 4.98 to 5.00).

Read, three wobbles alike: the first sole over the edge comes down flat on
its tread taking 340 to 510 N (1.0 to 1.5 of the weight) with the body going
down 0.2 to 0.4 m/s. The trailing knee folds to 70 degrees in its stance and
90 in its swing. The next soles land on the second and third tread.

Laid alone, each of the first three showed nothing: the lowering without the
hold stopped at 5 cm; the heel-clear landing without the lowering was out of
reach. Laid in the scene's start the lowering sped the walk (0.70 m/s at the
lift where 0.29); on the run-up it does not (0.65 to 0.69 against 0.64 to 0.68).

## What the descent waits on

The flight down still falls, 0 of 3, by the fourth tread: the step's time.

- A linear pendulum 0.75 m high that steps a run of 0.30 m every T s has one
  steady gait: over the standing sole it goes omega (L/2) / sinh(omega T/2),
  at the touch cosh of the same times that, its centre half a run behind the
  sole that lands. At the robot's 0.43 s a step: 0.63 and 0.83 m/s, 0.7 in the
  mean. At a human's 0.60 s: 0.42 and 0.68, 0.5 in the mean - the literature's
  pace. A tread a step at the robot's cadence is 0.7 m/s whatever is asked.
- On that orbit the capture point is 0.18 m ahead of the standing sole at
  the lift - where the robot's is - and the touch is due 0.20 s later, as it
  passes the next sole's ball. The level walk's swing takes 0.29 s and lands
  on the capture point wherever that is. The swing over an edge takes 0.33 s
  onto a tread that stands where it stands: the capture point is 0.37 m past
  the edge at the touch, past the sole's toes and the tread's end, and the
  body goes 0.9, 1.3 and 1.9 m/s at the three landings.
- A striding sole's speed is damped to the robot's own (`stride.goes`): on a
  tread it leads its landing 3 cm as it arrives and 7 as it touches.

Readings, no line kept (the lines: `.cache/sole_yaw/`, not in the tree):

- The heel-up pitch held to the landing: the toes drag at the lift (0.09 s
  later) and are no lower than the flat sole as the swing ends - the sole
  waited on the hips, not on its pitch.
- A human's cadence (0.72 of the rhythm): the swing lasts 0.46 s and the
  centre is 0.21 m ahead of the sole at the touch; asked 0.5 m/s both soles
  close at the brink and the next goes two treads down. Asked 0.4 or 0.5 at
  the robot's own cadence: the centre 0.40 m ahead, 1.2 to 1.3 m/s.
- The toes let over a tread's far edge, as a human's (the band 9.2 cm for
  2.7, the brink's sole 6 cm further on): the first step is the orbit's - the
  centre 0.11 to 0.13 m behind its sole at 0.78 to 0.84 m/s - but the sole,
  led 5.5 cm past its band, has its ball over the edge and turns off the
  nosing. With the landing damped still where a tread's own end holds it the
  soles land where laid, 4 to 8 cm further back, and the orbit is lost again.
- The swing's clock hurried to land before the capture point passes the
  landing's ball: the clock ends with the sole aloft and the swing lasts
  0.50 s. The clock is not the swing.
- A human's swing phases with the overhang and the still landing - leg
  pull-through, then foot placement: over its landing 0.55 through the swing
  (0.9 on the level), down to it over the last 0.45 (0.25). The first sole
  takes load 0.06 to 0.07 s sooner, flat, inside its band, the centre 0.06
  to 0.09 m behind it, in all three wobbles. The second step fails: the
  trailing sole, left on the tread above with the hips 0.17 to 0.3 m down,
  drags at its lift (knee 90 degrees, ankle at its stop) or takes 0.41 s.

- Traced past that touch: for 0.12 s both soles stand and bear 100 to 190 N
  of the weight's 330 between them (the leading sole 337 N as it lands, then
  165, 43, 27). The body is let fall, 0.04 to 0.53 m/s down, and gains
  0.12 m/s along; the hips sink 0.12 m in the trailing sole's first 0.17 s
  aloft and that sole sinks with them onto the nosing. The lowering is asked
  as the flight's slope times the body's own speed: the faster the body, the
  faster it is let down. A human's leading leg takes more than the weight
  there - weight acceptance. The trailing sole's drag is the fall's.

Left, in this order, each to be read against its own saying:

- Weight acceptance. The hips are lowered on a line that passes a tread's
  level as the centre is over its near edge; a sole that lands with the
  centre 0.09 to 0.12 m past it is asked 4.5 to 6 cm of fold at once. Counted
  from half a stride behind the centre to half ahead, the hips are 0.075 m
  higher at the edge - what the forefoot reaches, toes down 36 degrees
  (0.089 m) - and the heel comes down under load as the centre goes over the
  sole: the ankle takes the landing, the knee the lowering after it.
- The toes-down pitch through foot placement only, with the swing's phases,
  the toes' overhang and the still landing.
- A flight's pace down.

Sources: Journal of Biomechanics 21 (9), 733-744 (the phases, the joints'
moments and powers); Gait & Posture 15 (1), 32-44, doi
10.1016/S0966-6362(01)00162-X (the stride's time, the stance's share, the
inclinations); PMC4667789 (the five phases down); PMC7435172 (the forefoot's
landing and the knee's load); PMC3747961 (the clearance of a step's edge);
PMC7160724, table 7 (the knee's angles).
