# Findings: the crafts' shows

The helicopter's, the ornithopter's and the aerobat's figures before the
spectator, flown without the rocking and the running past their place, and near
enough to be seen. The quad's, one line: [lines](lines.md). A figure by itself,
as the craft is told it: [told](told.md). The crafts themselves:
[aircraft](aircraft.md), [aerobat](aerobat.md).

Told by the same flights at the last build and now - still air, gusts of three
seeds, a constant and a changing wind, on the crafts' instruments:

| | Helicopter | Ornithopter | Aerobat (still air) |
| --- | --- | --- | --- |
| the show, s | 69.0 -> 62.9 | 52.9 -> 50.1 | 156 -> 143 |
| caught and held, s of it | 25.5 -> 20.0 | 18.8 -> 15.7 | 26 -> 21 |
| past its place on the way home, m | 0.85 -> 0.32 | 1.29 -> 0.41 | - |
| the lean's swings past 3 degrees in its holds | 32 -> 30 | 16 -> 19 | 29 -> 23 |
| whole, of 14 airs, 8 of them turbulent | 14 | 14 | 6 of 6 |

## Past its place

- Every metre the two ran past their place was one row's: the way home out of
  their circles, at 9 m/s with 5 m to go. To stop there takes 9 m/s^2; the row
  leant 8 at the most and a catch's 3.6 once it was all in. On 14 (`home`), 1.5 m
  up, where the disc's rim lets the helicopter lean so far, it is home in 1.8 s
  for 3.3.
- Full tilt of 0.5 s for 1.4: what goes up is waited for on its way down.

## Rocking

- A hold rocks by its speed's gain against the tilt's loop, and is home by its
  slowest pole. The last build's, 4.6 1/s and 4.3 1/s^2, rocked twice after a
  push and crept home at 1.3 rad/s: from 1 m off more than 3 s to 2 cm. With its
  speed weighed half as much the two poles are together at 2.4 rad/s on the gain
  it had, 4.8: 2.1 s, and it rocks twice (`design.HORIZ_LQR`).
- Made 2.3 times as firm instead it passed every step without overshoot, 1.1 s
  for 1.4, and rocked: a push swung the lean 8 times for 2, a helicopter's
  holds had 43 swings for 25, an ornithopter's 22 for 9. A slewed step does not
  excite what a catch does: count the lean's swings after a push.
- The aerobat on its prop keeps the last build's hold: its nose turns slower,
  and 1.3 times as firm it turned back 7 times for 5 in the same catch.

## Near the spectator

The aerobat's figures lay where the figure before left it: its tumbles 91 m
down the runway, its rifle roll 66 m off. The card is laid anew: a pass takes
the whole runway, a figure on a spot is flown abreast of the spectator.

- Down the runway: on its side 58 m of it in the knife pass, 74 m back in the
  rolling harrier, 51 m in the torque-roll; the dash and the inverted harrier.
- Abreast, m off in the middle of each: the rifle roll 12 (66), lomcevak, hang
  and pop-up 11 (91), pop-top and top 13 (92). Past 40 m 16 s of its figures
  (36), past 60 m 5 (22).
- A figure begun as the last ends takes its heading with it: the dash bent 16 m
  across till a box turn put the nose on the runway first.

## From one pad

The quad, the helicopter and the ornithopter go off one pad and come down on it:
5 m aside of the runway's line, before the spectator (`runway.PAD`).

| | Quad | Helicopter | Ornithopter |
| --- | --- | --- | --- |
| the show, s | 29.5 -> 29.8 | 62 -> 77-81 | 50-56 |
| of a pack, on stand-in boards | 0.31 | 0.25 -> 0.29 | 0.53 -> 0.55 |
| whole, of the airs flown | 120 | 15 | 15 |
| off the pad's middle at the most, m | 0.03 | 0.07 | - |

- The quad goes straight into its line off the pad and burns its last fall over
  it: how that line is laid and flown, [lines](lines.md). First it hopped onto the
  runway, where its line began, and back after it, 5.6 s of hops.
- A row was `held` once the frame stood on the spot its law had moved, not on the
  row's own: a stand asked 5 m off was held after a pass, and the landing begun
  there leant 47 degrees. Asked at the row's own place as far as it goes home, in
  all four crafts' laws: the helicopter had held a stand 4.99 m off, the
  ornithopter 5.00; each is within 0.09 m of it now, 2.2 s on.

## Scraped down the runway

What scrapes does so on purpose, with sparks where it touches
(`coaxial/graphics/sparks.py`). A blade's tip gives 3.8 cm, 3.5 degrees of its
flap, before it is a strike (`contacts.blade_sag`).

| | Into the runway, at the most | Flown |
| --- | --- | --- |
| helicopter: tic-toc side on down the runway, 5.6-7.2 s | 2.4 cm | 25 airs of 25 whole |
| helicopter: thrown 76-81 degrees to each side, 1 to 5 tips down | 2.0 cm | 25 of 25 |
| aerobat: rolling harrier, 0.44 m at 6.3 m/s, its tail down three times a turn | 0.5 cm | still air, winds of 4 m/s, gusts |

- How far a disc leans is by its rim, not by its hub's height as if it stood
  upright: by the hub the throw struck. Eased into and climbed out of, 25 of 25;
  begun and ended at full lean 14 of 24 struck with the fin.
- The tail rotor stood at its stop for 21 % of the piro-flips and 14 % of the
  scoops on 16 degrees of pitch; on 22 for 0.8 and 1.1 %, the helicopter turned
  twice as hard, 311 rad/s^2 for 153, for 3 W more of the hover's 105.
- The harrier's tail touched 0.3 % of the pass at 0.515 m and 7.6 m/s, and never
  in a gust. The roll rocks the nose 5.2 to 5.7 degrees a turn at 0.44 m and 6.3
  m/s; at 0.42 m 6.0 to 6.3. The climb to the prop-hang's height, begun 4 m before
  its flare, put half a degree on that: 6.4.

## Into the floor

- The ornithopter's wing-rock in turbulent air: rocked to 80 degrees at 0.75 m
  the craft falls 0.6 m in half a second. Three airs of three ended there, at
  the last build too. At 1.3 m eight of eight are whole.
- The aerobat's box turn 2 cm over the floor, its nose still coming up: flown
  0.4 m higher.
