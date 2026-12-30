# Findings: the crafts told what to fly

On a craft's page `/` opens a prompt, as on the robot's. The local model picks
one of that craft's own figures, its show or its course. The craft flies the
figure from over its pad and back there, the next word's figure after it, and
with nothing more said it lands, waits and goes back to its program: the show
and the course by turns. The aerobat waits on its wing, in rounds of its runway.
The shows themselves: [routines](routines.md); the quad's lines:
[lines](lines.md).

What can be told is read off the card the page flies, and what is told stands in
front of that card (`machine.aircraft.repertoire`). The way back to the program
is therefore the card itself, and no state says where it was left.

## Before

One figure at a time off each craft's card, cut at its upright stands, on ideal
rotors and the crafts' instruments:

| | Whole, still air | Whole, gusts |
| --- | --- | --- |
| 700 class helicopter | 13 of 13 | 10 of 10 |
| ornithopter | 8 of 8 | 6 of 6 |
| aerobat | 11 of 11 | - |
| quad, on rows of its own | 6 of 6, and no flip flown | - |

- The quad's rows that flip or roll turned its frame by 0 degrees: its law reads
  no `flip` of a row since its show is one solved line. The quad hovered, was held
  and landed, and only the tilt told. The suite reads the tilt.
- The same reading found the quad's `loop` no loop: the show's of that name turns
  back over the runway's end, 110 degrees. Told, the quad flies a whole one.
- The aerobat's inverted harrier was over as it began: its run ends 7 m short of
  home, and told by itself the aerobat stood 43 m past that.

## Expected, written before the runs

| | Expected | Measured |
| --- | --- | --- |
| told flights whole: three airs, every craft | all | aerobat 42 of 42, ornithopter 24 of 24, quad 42 of 42, helicopter 26 of 26 in two |
| the quad's lines solved, of its show's 14 figures | 12 or more, 30 s each | 14, 2-25 s |
| the quad off such a line at the most | 0.3 m | 0.16 m, of three lines |
| from told to the figure begun, s: quad, ornithopter, helicopter, aerobat | 6, 6, 12, 20 | 8, 5, 17, 25 |
| the model right on prompts not tried before | 9 of 10 | 20 of 22 |

- The helicopter's 17 s is its long tic-toc's, begun 44 m out; its others begin
  at 9-13 s, 8 of them its rotor's start.
- The aerobat's 25 s is the torque-roll's, 60 m back from where its take-off
  leaves it, and any figure's in gusts, where a stand is waited for longer.

## Words at any moment

Each craft told every word it has three times, in as many orders: five words a
flight at random moments up to 45 s apart - amid a figure, over the pad, landing,
down, waiting -, in still air, gusts and turbulence by turns. What a word does is
told by the craft's place, one table (`repertoire.JUMPS`):

| | Words told | Flights whole |
| --- | --- | --- |
| quad | 42 | 9 of 9 |
| 700 class helicopter | 39 | 9 of 9 |
| ornithopter | 24 | 6 of 6 |
| aerobat | 42 | 9 of 9 |

Told a second word at each of 14 moments from over the pad to the wait's end, in
gusts, every craft flew that too: 56 of 56.

What they found first, each by its own trace:

| Craft | What it did | Why | Now |
| --- | --- | --- | --- |
| aerobat | struck with its rolling harrier, 3 flights of 6 where its show struck none | its law lifts a stand for gusts: begun on 4.0 m for 2.5, it dived for its line | the stand it begins on is flown as low as asked (`skim`): 23 of 23 |
| aerobat | 17 m off its rounds in gusts, past the spectator | 8 m round at 16 m/s: too slow for its wing to pull 3.3 g with the wind behind it | as fast as its lap, 13 m round: 3.2 m off at the most |
| aerobat | struck with a wing's tip in its rolling harrier, one flight of 9 | words are told for minutes, and the satellites' signal goes for 8 to 15 s about every 90: told its height 2 cm wrong the tail was held back in the runway | held nowhere without the signal, so no figure is begun and no landing; the harrier flown as much higher as its height may be off |
| helicopter | struck as it landed with the signal lost, 2 flights of 26 | the same | the same: 0 of the same 26, the aerobat 0 of 28 |
| aerobat | flew into the hangar out of its landing circuit | told there, it turned straight for the next figure | the circuit is flown out, then off the runway again |
| aerobat | flew into the hangar out of its rounds | sent to a stand at 22 m/s on the far side: a stand does not brake a wing, and it flew on for 10 s | the rounds are left over the runway alone, on the show's own dead stop |
| helicopter | flew 44 m out and back between two figures | the figure ended where its show goes on to the next | a figure ends at home |
| quad | struck the floor in the first line of a figure, told as the quad touched its pad | held still by its landing's row, the quad counted as held over the pad at once: that stand has no seconds of its own | called back, no craft is held yet: 14 of 14 moments of its landing, 11 before |

- With no signal a height is told 1 cm wrong after 2 s, 4 after 4, 13 after 8 and
  30 after 15, rms of 24 instruments; the filter's own spread says a fifth of it.
- Rounds flown slower were flown worse: 9 m round at 13 m/s 13.7 m off, 11 m at
  14 m/s 10.1, 11 m at 22 m/s 5.2.
- The harrier's first divergence from the show's was in its first line: 3.99 m
  up where 2.44. Moved along the runway instead, by guess, it struck in 4 and 5
  flights of 6.

## On stand-in boards

The page's flight in its own process, its pack and its boards' heat with it. The
quad on its course told a flip, then a roll as it came home from that, then full
tilt as it landed: the scene cut once, the roll begun from over the pad, the
landing given up; its program 8 s after it stood. The ornithopter told a spiral
amid its show, a pirouette as it spiralled and full tilt as its pack was changed:
the scene cut once, the pirouette begun with no landing between, full tilt off
the pad again, its show 8 s after its landing. A figure takes 1 to 4 % of a pack.

## The local model

gemma4:e4b, each craft's own words and what they are, Swedish and English:

| | Right |
| --- | --- |
| words with a few of their own | 14 of 15 |
| 29 prompts, each craft's words | 26 |
| the same, put into English by the model first | 26 |
| 22 prompts not tried before, so | 20 |
| 69, 18 of them new, with a few Swedish words of flying given it (`pilot.SWEDISH`) | 68 |

- An ask takes 0.3-0.6 s; the first, with the model's load, 12-16 s.
- "Tva volter", two somersaults, was heard as two laps while the course was told
  as two laps.
- `help`, or a question about what it can do, puts the craft's words on the help
  page: a helicopter's funnel, an aerobat's knife pass, the robot's errands.
