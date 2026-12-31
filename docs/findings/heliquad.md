# Findings: heliquad

The quad of variable pitch, 9.0 kg (`machine.aircraft.heliquad`): four coaxial
boards and their motors in one hull, a belt out through an arm to each rotor,
its solids in `tools/render/heliquad_*.py`. The quad of fixed propellers stands
beside it: [quad](quad.md). The helicopter's findings: [aircraft](aircraft.md).

## Rotor and drive

- Two bought blades of 385 mm, 43 mm of chord, on a 4035 outrunner of 250 rpm a
  volt through a belt two to one: at 14 deg of pitch and 150 m/s of tip a rotor
  pulls 131 N on its board's whole 90 A, 5.7 g for the four. Climbing at 15 m/s
  a drive holds 0.78 of that pitch: a line laid on the thrust alone asked twice
  what the drives had, and the motors sank to 78 rad/s of 703.
- A gear of two to one under two blades: one turn of a motor is one blade's
  place on to the next, so the board's angle sensor, absolute within a turn,
  knows where the blades stand from the first moment.
- The belt, a GT3 of 254 teeth 9 mm wide, a length that is sold, bears 208 N at
  the most, 1.9 times what its maker rates it for by the hour, as a helicopter's
  belts are run; it hovers on a tenth.
- Each arm lies in line with its own motor's pulley, 7 mm off its pair's middle:
  laid on that middle its belt went aslant and rubbed the tube. The craft is the
  same half a turn on, and a roll pitches it by 1.3 %.
- Two blades pass a disc's gyro moment on by their roots from none to twice its
  mean, twice a turn: 102 N m at 25 rad/s. The shaft is 12 mm and the grip's
  fork as long as the blade's root lets it for that alone, and no figure turns
  the craft faster.
- The two discs of a side lean 18 deg from one another and cross along one line.
  In step their blades are never nearer than 129 mm there; slipped by 60 deg 52
  mm, by 75 deg 16; they meet from 80. A tooth of the belt is 10 deg.

## Frame

- All of it is printed but the tubes: the arms are four half metres of 40 (37)
  mm as they are sold, uncut but for one saw's cut in the inner end, the skids
  two of 12 (10). The hub stands where that arm and that belt have it.
- Two barrels closed all round bear the drives, a hatch closes the pack's bay: a
  whole turn's moment twists them 1.7 deg from arm to arm, 12.4 with the hatch
  off. An open box, reckoned by hand at 1.6 to 1.9 deg, gave 40.7 by its
  elements: its warping is not held.
- The hatch and the four plates are shaped by what they bear and pocketed for
  the rest: the hatch weighs 62 g, bears 8 times its load and is as stiff as 2.2
  mm of bars at 45 deg. A pocket in a plate takes of the twist too: it held its
  1.7 deg once the turn's shear was a load of its own.
- The worst corner of any print stands under 17 MPa of the 27 that four walls
  and a gyroid's fifth bear across their layers, with a room's water in them.
- The arms give in flight as the board's heat does in its observer, by a few of
  the elements' own swings: 24 at the four hubs, 18.7 Hz the slowest, 18 of them
  stepped each pass and the rest there at once, 17 us a pass. A roll at 25 rad/s
  leans every disc 7 deg by its own spin, each against the one beside it, and no
  moment of that is left for the craft. What a hub gives comes back to its rotor:
  the thrust goes along with a shaft that leans, the disc meets the air it is
  moved into. The show and two laps are flown within 11 mm and 4 deg of a stiff
  frame's in still air, and in no air is anything struck.
- What its swings sound of themselves, its barrels' skins and its arms, is 29 dB(A)
  a metre off at the most, a whisper beside four rotors: not played.
- Leant so, a blade's tip passes the other rotor's housing by 39 mm, 63 as built.
  A side's blades pass 129 mm apart as built, in step; a roll takes that to 84 on
  the one side and 168 on the other. Slipped by the 15 deg the rotors part at the
  most it is 76, and they meet from 80, leant or not.
- A tenth of a gram between two blades shakes a hub 0.08 mm at their 56 turns a
  second, 0.11 with the frame a tenth softer or stiffer, 0.27 as they run up past
  its 37 Hz: no arm needs a damper hung on it.
- What a printer bridges is a window's breadth, not its wall's: judged by how
  broad a hanging face is, thirty straight heads went by, a wall 2 mm thick over
  40 mm of nothing. A round chamfer's facets lean a hair past its 45 deg.

## Eyes

- A stereo board as bought, 85 mm wide, on two micro servos; their axes cross in
  the middle of a dome camera's spare dome, 100.6 mm. Nothing that turns comes
  farther than 47 mm from there, and the glass lies alike before the lenses
  wherever they look.
- Behind flat panes in the hull's own facets the two lenses looked through
  different ones, each shifting the picture its own way: no depth to be had.
- The two lenses are 60 mm apart, their pictures 66 px of what is a metre off and
  less by its distance, matched to 0.08: a gate is told to 0.12 m at 10 m, to half
  a metre at 20, to a tenth of the way at 83. The camera's picture says so, and
  of the ground amid its sight where there is no gate. Outside either eye's 73 by
  50 deg nothing is told.
- A servo turns 667 deg/s and the craft up to 1 400: in a flip the frame carries
  the sight along. No motor rolls it, the picture is turned as it is read.
- A flat ring made the nose a plate with a ball on it. A bezel holds the dome: a
  facet from each of the hull's up on the glass, 3 mm ahead of its middle beside
  it, 8 over and 14 under. Level and up to 40 deg aside both eyes keep their whole
  picture, and wherever they look one of them does.

## Law

- A turn is made by the shafts' lean and by the rotors' drag. The two add only
  where a rotor turns against its shaft's side (`heliquad_form.way`): drawn the
  other way round, the machine as built had taken the one from the other.
- A pitch's moment pushes the frame ahead by 0.14 m/s^2 a N m, its shafts leant.
  Upright that helps the lean; on its head the craft goes the wrong way first, a
  zero at 12 rad/s inside the place loop's 6 to 11, and it swung 19 deg either
  way at 1.7 Hz for good. Held is the point 7 cm from the middle that is not
  pushed (`airframe.PUSHED_M`), no gain changed: a push dies out in 0.8 s either
  way up, and the show stands 0.07 m off its line where it stood 0.13.
- A stiffer attitude loop asks more of the pitch than the drives follow: a whole
  tilt at 9.3, 12 and 16 deg of miss parted a side's rotors by 77, 56 and 42 deg
  at the most in seven airs; held at the point that is not pushed, by 15.
- One electronic shaft a side: a roll loads the whole of one side, and on one
  shaft for all four it parted the pairs by 77 deg. The shaft waits for its
  slower rotor and trims each by 120 rad/s a rad: on 45 a shuttle's stop parted
  them 72 deg, on 120 by 20.

## Blades on the pad

- The simulator's contact held back what else the craft did: with a tip in the
  floor it stood on that as on a foot. A turning blade gives: 14 N a rotor 26 mm
  deep, by what it is flung out with, damped by a sixteenth of its Lock number
  (`heliquad_blocks.grazed`).
- With a tip on the floor the law's counter moment pushes the frame aside, and
  the place loop leant it further into the floor, twice as far every 25 ms. On
  its head a line's lean is held to what the tips have left to the floor over
  their reach: 0 strikes in 17 airs where 17, the tips on the pad for 1.6 s.
- The floor bears weight, and the push observer took that for wind: the thrust
  was given up for it. The estimates stand still while the tips are within 3 cm.

## Show

- One line of 48 figures, 51 s, solved whole for what the drives hold
  (`tools/sim/heliquad_lines.py`): two accelerations a figure, their six numbers
  found by Broyden's steps on the line's own equations. In seven airs nothing
  struck, 0.29 m off at the most. A figure that misses its place is refused: a
  funnel that never closed was kept 0.7 m off and flown so.
- A tic-toc begins at the end of a swing: begun at its middle its thrust threw
  it aside from the first beat, 5 m in 2.2 s. The swing's middle leans as far
  over as takes back what is left.
- A funnel of 3.8 g took all the drives had, and nothing was left to come back
  to the circle by: 2.9 g, 8.8 m/s round 2.9 m.
- Flips whose axis the nose goes round (chaos) take pitch for the turning: at
  two rounds in 2.2 s 0.83 of it, and the craft fell 6 m; at one in 2.6 s it
  stays within 4 m.

## Course

- Two laps of the sixteen gates in 21.5 s from the pad to the stand, 9.9 s a
  lap, 21 m/s and 4.9 g at the most: the quad's least-time lines told this
  craft's limits and its reach (`tools/sim/heliquad_lap.py`). A gate leaves 0.11
  m or more beside its discs.
- Let turn its axis by 8 rad/s and 60 rad/s^2 the craft took 23.9 s, its boards
  on 76 of their 90 A for all but a twentieth of the way: what a turn takes of
  the blades is reckoned with the pull, so a bound of its own beside that only
  kept it back. On 12 and 150 they are on 87, the drives at 659 rad/s of 703 at
  the least, and a 700 class helicopter takes 22.6 s.
- Told only where its middle goes through a gate, the line of a craft 6 cm wider
  took one at 65 deg and struck it in 41 airs of 41. What goes through aslant
  sweeps its reach over the cosine: told 0.16 m and 0.08 beside two frames, 0.18
  and 0.08 by its rims.
- The kept course mended on its own nodes holds in a minute; laid anew from the
  quad's it took a quarter of an hour and came out 2 s a lap longer. A way that
  meets the lap with a metre's jump turns its pull over at a node, and no more
  seconds mend that: it is bent in over its whole length.
- Flown as the helicopter's laps are, by rows of place and speed, it struck the
  first gate in rough air on 3.2 g. Told its line whole - place, frame, turning
  and thrust - it is 0.08 m off it, 0.26 at the most, and struck nothing in 40
  rough airs.
- A miss is steered back by the pull there is: over the crests on 0.5 g it was
  0.26 m off in still air and struck in one air of 16. The line keeps 0.9 g
  there.
- A lap's nodes are closed in three steps, 58 ms to 24, and no rotor is held to
  a least pull, its blades pulling either way: closed at once and held as the
  quad's are, it came out at 15 s.
- The nose looks along the way by the least turning, found whole for the flight:
  a third of what the rotors give for it. Followed knot by knot it took all.
- A line of the least time leaves its pad on all it has at once: its clock comes
  to its pace over 0.36 s, and the thrust and the frame come up with it.

## Held still

- `tools/dev/crafts_held.py` tries the solids at a commit that changes them: 280
  pieces, none in another at rest or at the ends of their ways, no print that
  hangs or is left with a sharp corner, no bare pole within 1 mm of another's.
- A figure's worth of memory: the kernel's work is shared out to processes held
  to 3 GB each; a broken solid or a mesh out of all proportion is refused before
  the elements or the flow ask for any (`cad.sound`).
