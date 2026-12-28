# Findings: grip

The friction the robot's soles feel on the floor (`machine/senses/grip.py`),
told or estimated, and the law bounded by the friction; tests/test_floor.py
holds the grip, `ice_told` and the patches in [scenarios](scenarios.md) walk the
grip.

- The ice, the slick patch and the snow were boxes 1, 1 and 4 mm over the
  floor's slab; a loaded sole sinks 1 to 3 mm (1.0 mm standing) and stood
  through the boxes on the slab's friction, 1.0: on the ice the robot's sliding
  soles used 0.07 to 0.22 where the ice's is 0.02. Raised 5, 5 and 40 mm the ice
  fell at 3.0-3.8 s and the slick patch (0.06) at 2.8-3.9; snow (0.35) and
  asphalt held. Ice is now a rubber sole's, 0.1; 0.02 is a skate blade's.
- A bearing sole that slides uses the floor's friction, the push's share across
  the robot's IMU's up (`machine.senses.grip`). A sole's slide is what the draw
  of the robot's IMU-carried speed to the bearing soles has added up to while
  they bore (`estimate`'s slip): walking a level floor 0.071 m/s at most,
  turning 0.127, on ice 1.36 at the 90th percentile; a sole slides past 0.15.
  Read across a sole's own up, one pitched 0.2 rad at the heel's strike read the
  push 0.2 across; read as what the robot's step asked against what a sole used,
  the drives' lag at a walk's start read 0.05 on a floor of 1.0; read as the
  robot's soles' speed apart in double support, rolling soles read 0.05 m/s and
  more in 94 of 216 passes.
- Read in two passes a slide's share took the slick patch to 13 of 13 wobbles,
  but past 0.15 m/s the robot's estimator reads a turnabout's pivot, a shove's
  skid, a weave's and a trip over the sill as slides, and the bench lost the
  turnabout, the sill and 5 walking shoves. A slide counts with the floor's
  friction against the slide (45 deg) and the share held within 5 % over 4
  passes: on the ice 0.099-0.101 while the sole's load fell 348 -> 194 N, read 9
  ms after the slide set out; the shove's skid read 0.174 -> 0.137, the sill's
  edge 0.122 -> 0.096.
- On the grip: the robot's centre of mass asked along the floor no harder than
  the robot's standing soles' grip times g, going no faster than sqrt(2 STRIDE_M
  grip g), 0.77 m/s on ice; a sole landing no further from the robot than grip
  times the robot's height, 0.09 m on ice; each sole's shear bounded along each
  way across the floor by the felt grip's inscribed square (`grip.sloped`,
  `wrench`, `wbc_cone.c`): bounded by the full grip a way, the robot planned
  past the ice's round friction at the corners in 76 % of the standing passes
  and the soles slid apart to a 0.45 m track; a surface's text capping the
  robot's rhythm and flooring the crouch and track. The robot's law takes the
  grip only outside the envelope - under the highest surface's grip, 0.25 -; a
  sole landing starts from what the robot knows of the floor: kept from the
  slick patch, the reach was 5 cm on a floor of 1.0 for a second and the robot
  fell there.
- A slippery floor is a situation of the robot's text
  (`lisp/humanoid/situations.lisp`, `(defsituation slippery (grip below 0.25)
  ..)`, [situation](situation.md)): under the situation's grip the rhythm's
  amplitudes no more than the situation's, whatever the robot does, blended in
  over the fifth under 0.25, `ice_walk`'s shape; and the robot 5 cm lower, the
  track 15 % wider, under whatever row the robot walks, brakes or stands by,
  eased in over the situation's 500 ms blend. Told so by a one-off row the robot
  walked the ice 6 of 6 and fell after the stop, as the brake's and stand's rows
  set the robot upright and narrow again. Unaware ice now holds at 13 of 13 laid
  wobbles (-6e-4 to 6e-4 rad; 6 of 13 with the floors alone, the soles sliding
  apart), no stumble and no spasm at the test's 3; told ice 13 of 13 still, but
  2.84-2.94 m on where 3.22 before - the floors 0.2 m, the inscribed square the
  rest: a round cone, the grip's full friction along any one way, is what is
  left; jogged onto the ice untold the robot still falls 0.8 s in (`ice_jog`,
  docs/todo/scenarios.md item 3). What the robot is told of the floor - by a
  player or the robot's eyes, the `grip` command - is the grip's prior.
- The robot's level walk the same to the digit; the bench 60 of 90 scenes, 80 N
  standing 32 and walking 29 as before the grip. Told the ice's 0.1 the robot
  crosses standing at 13 of 13 wobbles (`ice_told`); unaware ice 1 of 13, down
  at 5.5-6.7 s; the slick patch 6 of 13: after the first slide, not before, is
  what the robot does not yet meet.
- Unaware, the robot's grip reads the ice 0.104 three passes after a sole meets
  the ice, then relaxes toward the robot's prior and each landing restarts at
  the prior: every step slides anew, and the robot's speed climbs 0.4 -> 1.0
  m/s. A landing sole started from the other's grip, the robot knows the ice
  throughout and still falls - ice 0 of 13, the slick patch 5: met at 0.69 m/s,
  the robot's bounds on ice give landings of 9 cm and 0.98 m/s^2 along, too
  little to slow in a step or two; told, the robot meets the ice slow. Not kept.
- Snow holds 11 of 13 wobbles - 13 before the snow's patch was made real, 12
  after. At 3e-4 rad the load on the robot's standing sole fell 379 -> 40 N and
  the pelvis went 0.23 -> 2.78 m/s ahead in 0.1 s, the grip read 0.6 throughout.
  At +2e-4 (red on main) the red is the stop on the snow after the walk, not the
  far lip: braking from 7.3 s the robot's pelvis sinks at 0.6-1.8 m/s, both
  soles come off twice (7.52 s; 7.96-8.02 s, a hop to 0.88 m), the standing sole
  strikes at 380-536 N, the other lifts 0.2 m and the robot is down at 8.6 s;
  the robot's soles' lowest points and the floor felt agree within 2 cm
  throughout. The robot's grip reads the snow, 0.32-0.34 from 6.5 s, and the
  step asks 0.6 to the end: `outside` takes a felt grip only under a situation's
  bound, and the snow unaware is none (nothing told, the envelope's top 0,
  nothing outside). Unsaid, the envelope's top the law's own MU (a worktree)
  hands the step the 0.34: the robot walks 3.9 m on the snow where 0.8 and falls
  at 6.36 s, in the walk; scenarios 66/1 and errands 18/1 unchanged. Not kept:
  the snow is an item apart (TODO scenarios 14).
- Unaware ice, traced: the robot's left sole read 0.103 one pass after meeting
  the ice (2.31 s) and the slick patch 0.065 (0.06); the grip relaxed to the
  robot's prior over 3 s and was back inside the envelope (0.25) within a
  second, each landing sole started at the prior, the robot drove on to 1.06
  m/s, slid 0.3-0.4 m/s, flew at 5.9 s and fell at 6.6-6.7 s. Relaxed over 30 s
  and a landing sole starting from the floor the other stands on: 0.6 -> 0.2 m/s
  by 4 s, slips under 0.04, across the ice standing; ice, the slick patch and
  snow 9 of 9 wobbles, the turns, the turnabout, the weave, the spin, the sill,
  the rug and the hole as before; the robot's flat walk 51 s, 0.70 m/s, 408 J/m,
  2.55 off the band. Ice and the slick patch join `test_scenarios`.
- A sliding sole's share is the most the floor holds, a holding sole's the
  least: what is not friction - the patch's 5 mm edge pushing a toe, the sole's
  own inertia - only adds to a push across. On the slick patch (0.06) the far
  edge read 0.104-0.113 and the robot's grip rose to 0.074; the robot split, the
  sole standing on the patch sliding back as the centre of mass passed the sole
  19 cm in 0.54 s, at 0 and 2e-4 rad. A slide now only lowers the robot's grip,
  and a slide read over the plateau is taken whole, untimed (`SLIDE_S` 0.006 s
  gone; 0.004 stood the patch too): the patch 3 of 3, ice, ice told, snow,
  asphalt and the kept replays at every wobble, the robot's walk to the digit.

## A reach that holds the pace

- The slick patch stood while the walk went 0.69 m/s and fell from the commit
  that made the walk 1.16 (fb3fc31da): 0 of 13 wobbles on main. Ten scenes left
  `test_scenarios` two days on. The sill, the rug, asphalt, the chair and the
  player's starts, turns, sprint and stutter stand again at 13 of 13 wobbles
  each and are held again.
- Traced a pass at a time: the standing sole's push-off slides back at 2.09 s,
  its forefoot on the patch, and the grip reads 0.04. From that pass
  `landings.meets` clips each landing within grip x height, 0.045 m, of the
  centre, the capture point 0.14 to 0.28 m ahead. The soles land under the
  robot: its pace goes 0.42 -> 0.62 -> 0.96 -> 1.35 m/s, its trunk 16 then 40
  deg forward, and the robot is down at 4.1 s, 1.4 m past the patch, on a floor
  of 1.0 still read 0.08 to 0.14.
- A sole pressed at its front holds the pendulum's pace from tanh(omega T / 2)
  of the capture point's lead, less the sole's half length inside its margin.
  The reach is the cone's and no shorter than that (`impedance._gripped`); at
  the law's own grip the stride's, as before.

| met | main | the whole lead | half the lead | the pace held |
| --- | --- | --- | --- | --- |
| the patch, of 13 wobbles | 0 | 0 of 3 | 13 | 13 |
| ice, of 13 | 13 | 2 of 3 | 13 | 13 |
| ice told, of 13 | 13 | 3 of 3 | 13 | 13 |
| the patch begun at 7 places, of 21 | 2 | - | 12 | 11 |
| ice begun at 7 places, of 21 | 5 | - | 7 | 12 |

- The places: 0 to 0.6 m further on, three wobbles each. The patch begun 0.3,
  0.5 and 0.6 m on and the ice 0.2, 0.5 and 0.6 m fell the robot at every
  wobble under every reach tried: met at the walk's pace. Snow and a jog onto
  ice are as they were (1 and 0 of 3).
- Ruled out. The capture point's whole lead: the landing sole slides out
  forward on the patch, 0.2 to 0.7 m/s, and the robot is down backward at 3.0 s.
  A reach that brakes besides - half the sole's press kept, or as hard a brake
  as the grip lets: nothing won on the ice (7 and 5 of 21). A holding sole's
  share taken in 0.03 s and a cone asked half over the belief: the proof comes
  0.24 s after a sole lands on the floor that holds, and a sole half on the
  patch reads 0.41, opens the cone and slides back 1.2 m/s.
- On the ice a holding sole never uses over 0.12 of its load across; past the
  patch a holding sole uses 0.03 to 0.09 early in a stance - the step asks no
  more than the cone the law believes - and 0.26 to 0.47 only as the robot
  falls: the belief bounds the ask and the ask bounds the proof.
- While a standing sole slides the law's speed reads the world's and the
  slide's together, 0.80 m/s where the centre goes 0.44, and its centre runs
  0.05 m ahead of the world's: the estimate holds its speed against a sole
  taken for still. The reach is counted on that reading.
