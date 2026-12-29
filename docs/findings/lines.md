# Findings: the quad's flights as one line

Both the quad's flights - 21 figures before the spectator, two laps of the
course - are a line each from the floor to a stand over it, solved for the least
time the rotors fly it in, kept (`aircraft/line_rows.py`) and flown by the
line's own clock (`aircraft/planned.py`, `raced.py`). `tools/sim/quad_lines.py`
lays them, holds them to their bounds and flies them. Before: a figure at a time
from a hover over the pad, each caught there and held; a lap along a curve
through the gates, each bend braked for.

## What was won

Ideal rotors, the quad's instruments, the last build's flights beside:

| | Before | Now |
| --- | --- | --- |
| the figures, pad to pad, s | 53.6 | 29.5 |
| their thrust, g: median, 99 in 100 | 1.0, 6.8 | 4.9, 9.1 |
| their top, m; fastest, m/s | 20.6; 22.9 | 20.3; 24.7 |
| the course, pad to pad, s | 34.9 | 23.7 |
| its laps, s | 12.8, 12.9 | 9.0, 9.5 |
| waited at the stand, s | 5-8 | 0.02-0.5 |

- The figures in 37 airs of every kind: all whole, 0.13 m rms off their line and
  1.05 m at the most (still air 0.13 and 0.58). The course in 99, eighty of them
  gusty or turbulent: all whole, 0.41 m off at the most, a propeller's tip 0.27
  m clear of a gate's frame at the least.
- One thing the last build did and the line does not: on a third of its pull the
  quad flew its figures, lower. Now it leaves them for its pad: see "Less pull
  than the line was laid for".

## What the rotors have

A line is the least time inside bounds, so each thing a bound leaves out the
solver finds and uses. Four were left out, one after the other, and each was
found by a flight that ended badly:

| Left out | What the flight did | The bound |
| --- | --- | --- |
| the pull and the axis's turn share four rotors | came to its stand at 1.7 m/s and 0.45 m past it, one side of the rotors at their idle | the pull less and more 0.106 m of the turn's change, inside the idle and the top: at a stand 49 rad/s^2 are left, not 145 |
| an even turn takes no torque | lines slower than need be | the turn's change across the axis's way alone |
| the air through the discs, against the axis | turned the axis over at 1.1 g and 18 m/s: every rotor at its idle, no torque, the frame 78 degrees behind; into gate 14 in 6 rough flights of 80 | the idle's thrust and its root times that speed: 4.6 m/s^2 of a side standing, 14.3 at 18 m/s |
| the pad's own gate | came onto the stand in it from above, 0.17 m under its upper bar | that gate's opening crossed a metre before the stand |

- A flip on 2.25 g was one the rotors do not have: a turn in 0.42 s takes 21.8
  m/s^2 of one side, which left it 0.3 where the idle gives 1.6. On 2.8 g the
  worst of 37 flights came 1.05 m off its line where 3.4.
- Between nodes 45 ms apart the line turned four times as sharply as at them.
  The course is closed to 22 ms. The figures are not: closed in twelve ways
  they came out longer and were flown further off.

## The shortest line is not the one flown best

- Of nine finales the shortest put the quad in the floor once in thirty airs; of
  eight ways out of the lap the shortest came to the stand 0.8 m/s off it and
  rocked there 0.6 s. So the ways are flown in twenty airs each and the one the
  quad is soonest down off, never struck, is kept (`quad_lines._soonest`).
- A stretch of four figures laid by itself, on from the kept line's own nodes,
  is solved in 20 s where the whole takes 90 and leaves the rest alone. Laid with
  the whole, a climb to 20 m was drawn on 3 g and put the split-S 1.5 m off.
- The first full tilt of the line was none: 2.9 g, 12 m up. At 20 m the climb
  costs 0.1 s more.

## Sent back in the middle of a turn

One line, still air, two flights begun 2 cm apart: 0.44 m off it at the most, and
0.83. After eighteen figures they were alike to 1 mm and 0.03 m/s; the double
flip parted them by 0.74 m and 2.4 m/s.

- The law asks the axis no further on than a sixth of a turn, and chose the way
  round by where the axis would stop, braked from its spin (`aerokin._nearer`).
  A turn told by a line is not to stop there: at 28 rad/s the stop is past the
  way asked, 45 to 60 degrees on, so "back" was the shorter. The core was sent
  52 to 77 degrees back in the middle of the flip, 0.08 s in the one flight and
  0.22 s in the other; so in the flip, the roll and the cube.
- Now the stop is reckoned on the spin past the line's own turn:

| | By all of the spin | By what is past the line's |
| --- | --- | --- |
| off at the double flip's end, still air: two starts, ten ways of the nose, m | 0.48-0.81 | 0.41-0.47 |
| sent back in those flights, passes of 20 ms | 124 | 0 |
| sixty rough airs: off at the most; past 1.3 m; the middle one | 3.30 m; 3; 0.66 m | 1.30 m; 0; 0.66 m |
| sixty more | - | 3.62 m; 1; 0.63 m |
| the course, eighteen airs: s, a tip's nearest to a frame | 18.53, 0.336 m | 18.51, 0.334 m |

- The same function took the spin to the world by the turn's transpose. Mended
  alone the turn was still sent back, in 186 passes; mended with the other the
  flights are as they were without it, 1 past 1.3 m of 120 either way.
- What a rough air put the double flip off by was something else: below.
- Taken for its cause before: the start's phase against the law's passes, the
  pull its end is laid on, the way the frame's nose points. Each fitted a few
  flights and none of the next sixty.

## Told past the pass it is for

The quad came out of the double flip 0.41 to 0.47 m off its line in still air,
its axis ahead of the line's; the middle one of sixty rough flights was 0.65 m
off at the most. The instruments alone gave what still air gave, the air alone
all the rest.

- The core comes to a row's values over the pass the row is for. The line was read
  for it 30 ms and half a pass ahead, so 20 ms past the end of a 20 ms pass: at 28
  rad/s the axis was sent 32 degrees on before its time, every pass.
- Now each value is read where it is due: the pull at the pass's end, the axis's
  turn half way, that turn's change what it changes by from the pass's end over
  the rotors' lag, 30 ms.
- At first the change was read at one instant, 15 ms past the pass's end. At the
  flick's end the line's turn wavers, its change +-600 rad/s^2 from one hundredth
  of a second to the next: a pass of 10 ms met the spike and went 0.48 m off,
  where one of 11 went 0.26. The suite's own pass is 10 ms; flown on 20 alone the
  fault was not seen.

| | 30 ms and half a pass | The change at an instant | Over the rotors' lag |
| --- | --- | --- | --- |
| still air, m rms on passes of 10, 20, 30 ms | 0.101, 0.092, 0.100 | 0.081, 0.063, 0.088 | 0.053, 0.054, 0.071 |
| still air, the most off on eight passes of 8 to 30 ms, m | - | 0.18-0.48 | 0.13-0.19 |
| sixty rough airs, off at the most, m: the middle one, nine in ten, the worst | 0.65, 0.95, 3.62 | 0.35, 0.59, 1.20 | 0.26, 0.44, 0.73 |
| the course, eighteen airs: s, a tip's nearest to a frame, m | 18.51, 0.334 | 18.36, 0.325 | 18.35, 0.319 |

- Taken for its cause before, each measured and none: the rotors short of torque in
  the flip, the pull's size read further on than its way, the air on the frame
  told in the turn (worse in every air), the turn's rate read a whole pass on
  (into the floor).

## Straight off the pad

The pad lies beside the runway, 5 m from where the figures' line began, so the
quad hopped there and back: a line from the pad itself was flown worse on the old
reading, and is not on the new one.

- Only the line's two ends are laid anew: its punch, and its climb and burn after
  the double flip (`quad_lines.homed`). Laid whole from the table's guess it came
  out 1.9 s longer.
- The end is laid on 5.25 g of the 6.5 the rest has, which leaves the rotors
  something to put a miss right on:

| The end's pull | The line, s | Struck, rough flights |
| --- | --- | --- |
| all of it, 6.5 g | 23.18 | 3 of 120 |
| 5.25 g, the one kept | 22.98 | 0 of 120 |
| 5.0 g, the shortest of 12 shakes of its beginning; of 32 | 23.02; 22.96 | 0 of 120; 1 of 120 |
| 4.5, 5.0, 5.5 g, another beginning | 23.06, 23.00, 22.94 | 0 of 60 each |

- The table is of flights with the turn's change read at an instant. Read over
  the rotors' lag, the kept line in 120 airs it was not chosen in: 0.25 m off at
  the most in the middle one, 0.41 in nine of ten, 0.79 in the worst, none struck.

## Read wrong

| What | Was | Told by |
| --- | --- | --- |
| the line's last instant, between the table's last two rows | 0.1 m/s down where the line stands: the quad stood 3.5 cm high for 8 s and was never `held` | a line whose seconds were no whole count of the table's |
| the pull, read 40 ms ahead whatever the pass | 0.88 m off on passes of 10 ms where 0.37 on 20 | half the pass and the rotors' 30 ms: 0.36, 0.37, 0.39 at 10, 20 and 30 ms |
| a gate's clearance, a pass after its plane | 0.05 m where 0.44 | read in the gate's plane |
| a hold, by a step's time and overshoot | at 2.3 times the stiffness no overshoot, and 8 swings of the lean for 2 after a push ([routines](routines.md)) | the lean's swings counted |

## Less pull than the line was laid for

- On a share of the pull the line is flown at a pace P of its own time, the same
  way through the same places: the pull asked is P^2 of the line's own and
  gravity's.
- Where the line's pull is down, that sum comes to nothing at some pace and the
  axis has no way to go. The course's is never near none: whole on a quarter of
  the pull, 22.8 s a lap. The figures' is, at a flip's top: at 0.72 of the pace
  they are whole, at 0.67 they ended in the floor. The line says so itself: the
  pace under which its axis is asked a faster turn than at its own
  (`quad_lines.slowest`).
- Under that pace the quad leaves the figures for its way down, home over the
  pad 0.5 m up at up to 64 degrees: 184 flights of 184 landed on it, weakened to
  0.30-0.45 of the pull at every half second.
