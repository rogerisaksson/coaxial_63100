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

Three lines, each a human's habit, none of them moving a floor that never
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

Said before the run, and held: the hip asked up no more than 3 m/s^2 from
the heel's rise to the clock's end (-0.2, -2.7, -2.8, 0.0), the standing hip
0.785 m or lower there and going down (0.762 m, 0.3 m/s). Read, three wobbles
alike: the first sole over the edge comes down flat on its tread, 0.12 m
past the edge, taking 507 N (1.5 of the weight) with the body going down 0.33
to 0.42 m/s. The trailing knee folds 20 to 65 degrees in its stance and 77
to 86 in its swing. The next two soles land on the second and third tread,
each on its own.

Laid alone, each line showed nothing: the lowering without the hold stopped
at 5 cm; the heel-clear landing without the lowering was out of reach. Laid
in the scene's start the lowering sped the walk (0.70 m/s at the lift where
0.29); on the run-up it does not (0.65 to 0.69 against 0.64 to 0.68).

## What the descent waits on

The flight down still falls, 0 of 3, by the fourth tread: the pace.

- The first landing comes 0.08 s past its clock, and by then the centre is
  0.15 m past the edge where the sole is 0.12: the sole lands under the
  centre, 0.29 m short of the capture point, and no landing brakes. The body
  goes 0.93, 1.3 and 1.5 to 1.9 m/s along at the three landings.
- The step over the edge adds that speed whatever is asked: asked 0.4, 0.5
  and 0.6 m/s the body is at 0.85 to 0.99 m/s as the first sole takes load.
- A human's answer is the forefoot: toes down, the leading foot reaches
  9 cm further (the sole's fore part at the stride's own heel-up pitch) and
  touches that much sooner, ahead of the centre, and its ankle gives under
  the load. The robot's swing comes down level, in its clock's last quarter.
- A human's flight goes 0.5 m/s at 0.6 s a tread. No cap holds the robot's
  pace on a flight down (`flight.laid` takes risers up alone).
- Two readings, no line kept. The heel-up pitch held to the landing with the
  way down eased over the swing's last half: the swing lifts 0.09 s later,
  lands 0.22 m past the edge and the robot falls sooner (5.9 s for 6.1) -
  as laid, not the forefoot landing. A human's cadence, the rhythm at 0.72
  of its own and 0.5 m/s asked: both soles come to rest at the brink, the
  centre creeps over the edge and the next swing goes two treads down at
  1.3 to 1.4 m/s. Neither alone is the pace.

Sources: Journal of Biomechanics 21 (9), 733-744 (the phases, the joints'
moments and powers); Gait & Posture 15 (1), 32-44, doi
10.1016/S0966-6362(01)00162-X (the stride's time, the stance's share, the
inclinations); PMC4667789 (the five phases down); PMC7435172 (the forefoot's
landing and the knee's load); PMC3747961 (the clearance of a step's edge);
PMC7160724, table 7 (the knee's angles).
