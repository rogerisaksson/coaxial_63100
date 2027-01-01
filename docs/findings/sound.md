# Findings: sound

What is heard of the crafts and of the robot (`coaxial.audio`, the engine
`tools.cores.sound`), held to what was measured on benches. The scenes run
anywhere, no sound card asked for: `python -X utf8 host/tools/sim/soundbench.py`;
to listen to, `soundstand.py --flac FOLDER`. Held by `test_sound.py`. What the
air, the ground and each craft's own ways add: [the crafts out of doors](sound_crafts.md).

## How a craft is heard

- A blade is four strips, each a point force and a volume on the strip's own
  path (Farassat's formulation 1): the doppler, the blade tone and the
  thickness come of the path, none is added. A steady strip's tones are
  Gutin's within 0.02 dB; twice as far is 6.02 dB less; a tone coming, going
  and met by an ear on its way is the doppler's own to a part in a million.
- The floor is a second way, from the craft's image: heard from 15 m the first
  dip stands at 164 Hz, the ways' difference says 162.
- The air takes what ISO 9613-1 says, a table's worst 1.3 % off at 8 kHz; the
  ear hears it as one pole that slides with the way.
- An ear weighs by the A curve and lets go what is under 60 Hz. Unweighed, the
  ornithopter's beat, 75 dB at 17 and 34 Hz, set how loud all the rest was put
  out.
- A blade hisses from where it is. From its hub, over hard ground, it did through
  one comb that crept as the craft sank: 4.0 dB of ripple, 0.3 now. As it comes
  the hiss swells by the doppler's square.

## The inverter and the motor on a silent brake

- The switching is never heard: 49.8 kHz, 43.8 at the least a flight asks for.
- The inverter's dead time (0.199 V under the board's own law) leaves 0.05 to
  0.24 % of the current at six times the electrical frequency: under the
  motor's own cogging there, so no tone of the inverter's is told apart.
- An outrunner of 12 slots and 14 poles is loudest at twice its electrical
  frequency, 14 a turn: 38.8, 47.1, 53.2 and 56.6 dB at 2 m at 100, 250, 467
  and 650 rad/s, and at a crawl by its cogging, 84 a turn, 49 dB of the 50 at 100 rad/s; at 467, 52.2 dB with no load and 63.0 at 3.4 N m. The law is
  laid on one measured motor of that kind (NTRS 20160009054, figure 7b); the
  growth with the load is that motor's 10 dB under a propeller.

## The noise's colour

No noise of a craft's is white. Each lane is white noise through a pole over its
hump, one under it and a resonance about it, laid on its source's third octaves:

| by times the hump | 1/8 | 1/4 | 1/2 | 1 | 2 | 4 | 8 | the worst off |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| a rotor (NASA TM-80200, figure 9), dB | -12 | -8 | -4 | 0 | -4 | -5 | -9 | 1.1 |
| a wing's edge (NTRS 19770011166), dB | -19 | -9 | -2 | 0 | -2 | -6 | -11 | 0.9 |
| a strut, a rod here, dB | -18 | -10 | -3 | 0 | -3 | -10 | -18 | 0.9 |

- One pole a side, as it was, stood 2.5, 7 and 14 dB over them at eight times the
  hump, and 6 dB under a rotor's an eighth of it: a hiss, heard as white.
- A propeller alone in an anechoic room is near white, 40 to 45 dB from 1 to
  16 kHz (NTRS 20160009054, figure 10). On its craft it is not: between its
  tones a measured quadcopter (zenodo.org/records/17457069) has its hump at
  6.3 kHz at 68 m/s, 15 dB down at 1 kHz and 4 at 13. By the one alone the
  hump was laid at 15 kHz there; the quad's own fell from 9.9 to 4.1.

## Gears

- A gear is as loud as what it carries: 77.1 dB(A) of power at a kilowatt and
  12.3 for ten times that (the 80 % line of VDI 2159). A share of the tooth's
  load that shakes the wheel, 2 % assumed, had 47 dB at 1 m for 58 at 140 W, and
  the same 69 at 1.8 kW.
- What it carries is what its motor gives, not what the air takes of the blades: a
  700's head takes 900 W at 1 120 rad/s on its way up and the air 31 of them, so its
  gears stood 18 dB too low until it flew.
- A start of bare tones is heard as a game's sound chip. What a drive has besides is
  laid round its turns till all of it comes round (`trains.py`, `sound_worn.c`), nine
  of a 700's head: each tooth unlike the next, its planets and pinions either side of
  the teeth's lines, the tail's belt over its rollers, balls in their races.
- Most of a drive is no line: it rushes. A 700 filmed as it starts (youtu.be/EwNmlqAcezw,
  2 to 15 s, 20 to 277 turns a second of its motor) has that one's ten a turn 9 to 16 dB
  over the rush beside it, in 9 Hz, and its cogs' sixty 13 at 37 turns a second; half a per
  cent of all its orders under 90 stands 10 dB out. Laid after motors on benches ours had 6
  to 11 per cent there, thirty and thirty six a turn 15 to 36 dB out: their bridges step,
  ours makes sines.
- What rushes keeps its colour whatever turns. Laid round the turns it rose in pitch with
  them, and that was the chip. The film's is even to 6 dB from 0.6 to 4 kHz at every speed,
  comes up by 10 dB an octave of speed, its treble last, and at a crawl is a fifth louder
  once a turn of the head, ours an eighth: seen as stripes, a fifth was taken for a
  filter's or a bridge's. The wind had a third and more of it under 2 kHz at 3 s, under a
  tenth from 6 s on, and is taken off. Ours is white noise through two corners and the
  frame's eight beats: on the pad no third octave from 630 Hz to 10 kHz lies 2 dB off.
- Told by its steady speed, 16 to 30 s, to a four thousandth of a motor's turn: that
  one's 281.8 a second, its head's 41.15, its tail's 4.75 times that, a shaft between
  motor and head 2.08 times. That head's tones at 2, 4, 6 and 8 a turn lie as our blades'
  are reckoned at flat pitch, each within 1.5 dB of the same difference.
- Let go at 145 s, its head at the turns it had as it was driven up, the noise is 3 to 7
  dB less: two thirds of it are the motor's and its first wheels' at work, a third the
  head's, the tail's and the air's. So much of ours is left when a motor lets go.
- As its blades take their load the octave about 1 kHz comes up by 4 to 8 dB and those
  about 4 and 8 go down by 2 and 3; ours by 5, 2 and 1. No camera's colour is in that.
- Each of its motor's lines swells by 3 kHz, twenty, thirty and forty a turn at 174, 116
  and 87 turns a second: a thing that rings, two to one wide, and no beat of a bridge
  against the turns. No path off a carrier stands more than 5 dB out, the motor's own 7
  to 13. At 50 kHz ours has none under 20 kHz before its fifteenth electrical turn. The
  ring is laid as the bell's, and the cogs ping as they come by it, past the speed the
  drive locks at.
- Our board's own law (`drive/`) run on the 700's motor at 50 kHz, its dead time and the
  0.38 A of noise measured of its currents in it, has 39 to 50 dB less torque at thirty a
  turn than it gives on the whole, from 14 to 150 turns a second; a bridge that steps has
  25. All else of it is 2 mN m rms up to 15 kHz. What is heard of the motor is its
  magnets, and next to nothing its board's.
- Told apart by least squares, what stands still and what goes with the motor, the film's
  rush has 8 and 4 dB more about ten and twenty a turn: no thin lines but bands 40 Hz to
  either side, for no drive turns evenly. Ours strays by 5 degrees of its motor's turn at
  40 Hz, and its lines are as wide.
- The rush is laid 3 to 6 dB under the film's, that has a camera's in it. The motor's band
  stands 1 to 6 dB over the roar as the 700 flies; while its bell rang over 400 Hz instead
  of 1200 it was put out at 4 kHz, a second before the head had its speed.
- Going to and fro between belly and pad a sound put out 1, 2.9, 4.9 and 6.8 kHz by 3 to
  7 dB, bands the film has not. A belly is round: a quarter of it comes back at 9 cm, where
  three quarters did.
- One model has every drive (`trains.Drive`, `trains.of`): its magnets and slots, its
  motor's turns a turn, its wheels' teeth, its balls, what it gives at the most, what it
  shakes and what holds it. No craft has lines of its own there, nor has the robot: 23
  joints are three kinds of drive, four on the bought modules, GIM8115-36, GIM8108-36
  and GIM4310-40, two stages of planets each, whose motors had had no sound at all. A
  frame rings by the cube root of its weight: 1.5, 1.5, 0.9, 1.5 and 1.5 of a 700's for
  the 1.6, 1.25, 0.85, 1.5 and 1.3 laid by ear. Printed composite is shaken as plates of
  carbon are and rings half as long; a closed unit clamped in pockets of it gives 14 dB
  less, two fifths as high; both assumed.
- How loud a drive runs goes by its motor's torque and the square of how fast that goes. A
  700's 71 dB at 1.42 N m and 25 400 rpm gives 52 at 1 N m and 3 510, where the maker of a
  joint's motor with planets has 55 dB at 65 cm of one, 51 at a metre, and at the most 60
  of the next, 56 (CubeMars, AK80-9). By its watts alone that motor had 61.
- What a pulse's width is rounded by is not heard: the board counts a duty in 65 536ths of
  a tick and carries the rest into the next period (`board_pwm.c`).
- Something on a frame always buzzes a little: covers, gimbals, leads. Where one of the
  frame's eight beats swings further than what lies there is held, that strikes on and
  off, and how well it is held strays by itself, each beat's by its own dice. None of it
  is heard at a crawl, 9 to 25 dB under the rest at work, and no two flights' are alike.
- What whines on a filmed 3D helicopter is the tail. Followed through both films
  by the turns of the head, the tones stand at 29.4, 39.2 and 49.0 a turn in the
  first, the tail's blades' third to fifth at 4.9 to 1, 5.1, 3.6 and 2.1 dB over
  the roar beside them; at 28.5, 38.1 and 47.6 in the second, 4.75 to 1, with
  one of its own at 68, 2.6 dB. A 700 class machine here has the third at 3.0,
  the fourth at 1.8, the motor's 101 at 3.3 and the gear's 121 at 1.5.

## A propeller

- A small rotor in an anechoic room (NTRS 20160009054, figure 14a), 5 400 rpm
  and 2.10 N at 1.905 m, its blade tone by elevation, nothing fitted:

  | | +45 | +22.5 | 0 | -22.5 | -45 |
  | --- | --- | --- | --- | --- | --- |
  | measured, dB | 41.5 | 46.5 | 49.5 | 50.0 | 48.0 |
  | here | 40.2 | 45.3 | 48.0 | 48.1 | 44.7 |

- What a drone is known by is its arms: alone the rotor's harmonics fall 20 dB
  each, over a rod they stand. The same rotor over a rod 0.1, 0.2 and 0.3 of
  its radius under it (NTRS 20180001470, figure 8a): 57.7, 49.8 and 48.2 dB
  measured, 57.3, 50.0 and 47.5 here, 46.2 and 44.7 with none.
- The hiss is as loud as Pegg's law for helicopters (NASA TM-80200) less 6 dB,
  what one 11 by 4.7 inch propeller alone gave. The measured quadcopter's
  between its tones is 0 to 9 dB over it, 5 in the mean of five microphones.
- A whole quadcopter at full throttle in an anechoic room
  (zenodo.org/records/17457069), its rear pair heard at 2 m: the blade tone
  within 5 dB, the whole 2 to 11 dB under, most in the rotors' plane, where
  the harmonics measured are 20 dB over these. What makes them there - the
  arm's own swinging force, the frame, the other pair's wake - is not told.
- Across a wind a blade's load swings: on the axis, silent in still air, the
  blade tone comes up by the wind's square, 12 dB for twice the wind.

## A pitch pulled up

- Two filmed 3D helicopters (youtu.be/QSiwyoQldfo from 6 s, EwNmlqAcezw from
  32 s) snap as the pitch is pulled: the roar, 0.8 to 5 kHz, comes up 6 to 12 dB
  in 60 ms and is chopped at the blades' rate, 29 to 57 % in the first and up to
  49 in the second; the blade tone's harmonics, the first three alike and 10 dB
  under at the sixth as the helicopter flies on, stand level to the twentieth.
- The helicopter hung still and pulled up, down, up in 40 ms (`soundbench.py
  pull`): 11 dB in 60 ms, chopped 42 %, and 29 as it is held, where the films'
  calmest thirds have 21 to 47; harmonics 8 to 16 dB under the first; in a pull 0, -4, -4, -11, -7, 2, 12, 8, 9, 7. Flown on
  evenly at 8 m/s, as the filmed one is while it is calm: 0, -5, -8, -8, -13,
  -12, -16, -18 for its 0, 0, 0, -10, -6, -10, -15, -16.
- A rotor's wash is a mass of air and comes late (NACA TN 3044), 13 to 30 ms on
  this head. Till then the blades stand at their whole pitch: they stall, up to
  10 dB louder and an octave and a half lower, and they meet the vortex of the
  blade before, which nothing has carried off: c / 4 h more load a pass. Before,
  told a held wash, the harmonics fell 7, 21, 34 and 40 dB and the roar was
  chopped 1 to 11 %.
- The roar stood 8 dB too dark at the full-scale helicopters' Strouhal number.
- The tail rotor whined through the whole flight, 5 dB under all that was heard
  where the films' are 19 to 23 under: it was told its pitch's most torque at any
  pitch, 0.62 N m for a thrust of 2.3 N. By its pitch, with a figure of merit of
  0.75 beside the head's 0.78, it is 10 under. What is left is the craft's own:
  the tail's tips go at up to 180 m/s. The same laws on a machine of the films'
  size, 1.58 m on a tail at 145 m/s, have it 15 under and the pulled comb at 0,
  4, 7, 7, 5, 4, 0, -3 where the second film's is 0, 6, 7, 0, 1, 4, 7, 6
  ([aircraft](aircraft.md)).

## Wings and rods in a wind

- A clean wing by Fink's law (NTRS 19770011166), the fifth power of the wind:
  32.8, 46.8, 62.8 and 71.7 dB at 5, 10, 20 and 30 m/s for 0.35 m2 at 2 m. A rod
  sheds by Curle's dipole, the sixth power, about a fifth of the wind over the
  rod's width.

## The robot in its lodge

The robot's page is heard as the crafts' are (`coaxial.audio.robot`), by the
same engine built for its size: 23 hubs with no blades, eight limbs that strike
something, a room. N switches the sound off and on. The ear hangs as a film's
microphone does, on the way to the page's eye, 1.2 m off the robot at the most.

- **Standing** makes none. The simulated soles bear the same newton pass after
  pass, and a drive at rest feels for its rotor at 25 kHz, over hearing.
- **A joint** is its motor's force wave and its gear's rollers, by the bill of
  materials: a wave box of 30 waves, 45 at the ankles, each roller pushed out
  once a turn of the motor. A knee at 5 rad/s whines at 1 003 and 716 Hz.
- The motor is held to NASA's (above), out of a housing a quarter open. The gear
  is held to VDI 2159 by the watts through it, less 8 dB: in one test a strain
  wave gear's teeth made up to 65 dB and a drive that rolls on smooth rings
  under 50 (IMSystems); rollers on waves lie between, assumed.
- **Clothes** are over most of them. Denim of 0.35 kg/m2 lets 35 mm/s of air
  through at 100 Pa (measured, 27 to 42) and takes 5 dB of a tone at 500 Hz, 9
  at 1 kHz and 12 at 2; a tee takes one. Rubbed, cloth goes by the speed squared,
  as a sportswear's 16 dB from 0.2 to 0.5 m/s has it; how loud is assumed.
  Jeans filmed as they are rubbed (youtu.be/Lwl3L8rB2HM) have their most at
  800 Hz, 6 dB less an octave over that, and the same colour all through a
  stroke. Ours lie 0.6 dB off; they had theirs at 4 kHz.
- **A step** is the force on the foot, told a pass apart - a thousand times a
  second -, through the sole's spring into the lodge's boards. A foot with its
  shank on a sneaker's sole, 20 mm at the heel and 13 at the ball, beats at
  30 Hz, a pad of the robot's at 60; 60 mm of spruce on joists 0.9 m apart at
  162 Hz, 162 times one, four, nine and sixteen its higher beats. Reckoned apart
  in steps a hundredth as long the same blow is 0.3 % off. On a joist the first
  beat is not struck, so no two steps are alike. A mattress lets nothing through.
- **A sole hisses** as it is pressed, by how fast the force comes on: gum, and
  the air from under it. How loud, and that it is dull, are assumed.
- **The room** is the lodge's, 96 m3, and takes what Britain's furnished living
  rooms do, 1.2 m2 of open window a m2 of floor: 0.33 s in 39 m3 at 500 Hz
  (Burgess and Utley). Spain's have 0.45 in 50 and Denmark's 0.55. A sound
  lasts 0.43 s in ours. Each of 64 lines is an echo, as late as the echoes of a
  room so large come in, and is turned into all the others. Who listens at a
  screen is given two fifths of it, assumed: in the room itself two ears set
  aside what comes after (Koenig, JASA 22, 61). What comes past 50 ms is 12 dB
  under what comes straight.
- **Something plays** there, faint (`lounge.py`): strings, a vibraphone, a bass
  and an ether wave on the cabin's own set, twelve chords of seven seconds at 72
  to the minute, never twice the same and nothing recorded. 40 dB(A) at either
  ear is 14 under one who talks at ease a metre off (ISO 9921) and no word is
  lost to it; no half second is 6 dB over its middle and next to nothing is
  over 4 kHz. A telephone's volume can be set by it.

| 1.2 m off, dB(A), walking 0.69 m/s | its middle | the loudest |
| --- | --- | --- |
| all of it, nothing playing | 29 | 49, a step |
| ... its joints alone | 23 | 32 |
| ... its clothes alone | 21 | 42 |
| on the bought modules, all of it | 33 | 47, a step |
| ... its joints alone | 29 | 38 |
| standing | none | none |

A quadruped of 15 kg was measured at 73.5 dB(A) on a wooden floor half a metre
from its feet, 0.5 m/s, 83 at the most, and 8 less on a gait taught to be quiet
(arXiv 2506.23114).

What misled:

- The stand heard the robot from its page's eye, 3.3 m off, where that page's ear
  hangs 1.2 m off at the most: the room lay 7 dB over the robot, and was heard
  as too much echo for a furnished one.
- A joint ran as loud as its watts had a 700's drive, and that at a walk's 3 rad/s:
  31 dB(A) of hiss between two steps, 41 on the bought modules. By its motor's
  torque and speed, at its pack's whole voltage, it has 27 and 29, lower.
- The first lodge sounded like a tin container. Sixteen lines have 0.55 tones a
  hertz, each 1.9 Hz broad, and ring one by one; a room so large has 7.5 at
  500 Hz. Held to noise:

  | | 10 ms | 20 ms | 30 ms | 50 ms | its tones stray by |
  | --- | --- | --- | --- | --- | --- |
  | noise | 1 | 1 | 1 | 1 | 5.6 dB |
  | 16 lines, echoes as dense | 0.01 | 0.03 | 0.06 | 0.15 | 8.9 dB |
  | 64 lines | 0.23 | 0.77 | 1.03 | 0.98 | 6.0 dB |

- Heard at the page's eye, 3.2 m off, the room lay 16 dB over the robot and no
  joint could be told from the next.
- The motors were heard as bare cans on a test stand, the gears as an industry's.
- A sole's hiss told with the states, 60 a second, was smeared over a tenth of a
  second. Told by the force itself it is over in 15 ms.
- Laid after forty recorded clips of steps (ESC-50), most of them in hard shoes,
  that hiss clattered; and hissing as the sole sprang back too, a landing was
  five taps where it is two or three.
- A bay of boards alone rings on at 1/Q 0.08, and any step was a drum; the bays
  beside it are as free, and take the beat along in two or three swings (0.35,
  assumed).
- What bears the robot was read off how much its contact gives (`edge.GIVE`), one
  law on a chair and a bed: the bed was a wooden floor. By where the pelvis is,
  now.
- A page that labours lets states go, and the passes in them: bridged straight,
  the walk with each fifth state lost is as loud and no sharper.

A block costs 0.26 ms, half of it the joints'; one that stands still costs
nothing.

## The same on every machine

- A flight is its own each time. On the stand (`tools/sim/soundstand.py`) each
  craft goes by one plan in still air - run up, held, pulled up, flown past, let
  down - and is played as a page has it played; with the bench's scenes 76 s,
  made in 7. Each is the same to the bit on every machine: its digest, its FLAC
  file's own, stands in `sound_rows.py`, no sound in the repository.
- The engine asks no machine's own mathematics but square roots: the robot's
  own functions (`wbc_libm.h`) stand for the rest. Built for AVX, FMA3, AVX2 and
  a desk's own sets it gives one digest.
- What is told once is told to nine digits. The speed of sound a share of 1e-13
  more moves no sample, 1e-12 a few, 1e-6 all of them 50 dB under the sound: the
  blades' own float sums, differenced twice over 1/24000 s. Two machines part in
  the last bit, 1e-16; rounded, in none.
- A craft or a law changed on purpose moves its digest. `mirrors.py --write`
  lays it anew, and its row tells how much louder each octave became.

## In step with its picture on a loaded host

A sound goes unnoticed up to 45 ms before its picture and 125 after it (ITU-R
BT.1359): what is heard is to lie between the picture seen 125 ms ago and the
one after that seen in 45.

- What turns on a craft turns by the card's clock, only the craft's way follows
  the page: at 5 to 7 frames a second and half of real time a tone strays
  0.1 % (99 % of the time). Played at the page's pace the whole sound slowed
  with the page, and a frame shown late swung a tone 4 %.
- The QUAD page in a real console: 28.6 frames a second, the craft heard 1 to
  40 ms after its picture, always in step. The HELICOPTER page on two cores
  beside 22 jobs of others: 34 ms before to 60 after, always in step. QUAD on one
  starved core, 8 frames a second and pictures standing up to 0.9 s: 76 % of the
  time.
- `test_sound.py`'s made-up computer - a clock, a card, the page's own beat and
  playback, turns that come late - at 5 to 7 frames a second, one picture in
  five shown twice: 89 to 96 % of the time in step, the rest the picture's leaps.
- What the page asks to be drawn is not what is seen: told that, the sound ran
  1.4 s ahead where the drawing fell behind. The picture's own state is told, at
  the time it is written.
- What waits in the card grows by how late the process has come: 60 ms on this
  desk, 160 at the most. Beside sixteen spinners on its own two processors
  Windows' multimedia scheduler had it 20 ms late at the most and the card never
  ran dry.

## The cabin behind the terminal

- The voices are made, none recorded: a throat's pulses through four resonances, and
  nought to nine in ten tongues as a reader of numbers says them. Sent as it is, a
  voice falls 6 dB an octave and its first resonance alone stood over the static, a
  murmur. Lifted from 500 Hz on and pressed, as a station does before it sends, its
  second and third stand 20 dB over it.
- Reckoned in Python by transforms it took 3 % of a core and 165 ms at a time as a
  station was made; in C, 5 ms at a time, half a per cent and 4 ms, the planning.
- To an ear the radio is -54 dB of the card, the chords -56, thunder -59 as it
  rolls, rain -64, the hull's rumble -73: the whole -52, over 30 under a craft.

## What it costs, and what is not known

- At 96 kHz, in floats of 24 bits, nothing under 4 kHz moved by more than half a dB;
  8 kHz came up by 1 to 3 and 16 kHz by 4 to 8. At 48 what is laid between two
  samples, and every pole near half the rate, had taken that. At 192 kHz 16 kHz has
  1.5 more, for three times the work. A craft takes 4 to 7 % of a core where 2 to 4 did.
- Floats round off 80 dB under two blades now, where it was 42: what the blades push
  aside is a bend of near equal numbers, scaled up first and taken from each other
  after. Near ones' differences are exact, so they are taken first. Told by the same
  engine built in doubles: through a start and a climb, -84 dB of the card for -68.
- The last step of every sound (`sound_last.c`) lets go of both ends. Under 15 Hz:
  the cabin had a tenth of its pressure under 10 Hz, and the heliquad's thumps, bent
  by the limiter, stood 2.8 % of the card off its middle; now 62 dB and more under
  the rest. Over 24 kHz by Bessel's four poles: 1 dB at 16 kHz, 32 at 40. At 20 Hz
  instead of 15 the thumps' parts were turned about so far that peaks went past full.
- A noise comes in bursts, and how loud one seed's is over a second strays 1.8 dB: a
  wing's growth by the wind's fifth power is read without them, 15.05 dB to 0.3.
- A block of 10 ms takes 0.08 to 0.19 ms of one core, a craft, its states told
  with it; 0.42 to 0.85 before. What stands about it takes 0.1 ms more. What it took was waiting, not reckoning: a
  sample's sums hung on one another in one long loop. Now a stretch lies in
  rows, a short loop a step; what goes smoothly is reckoned at every other sample
  and laid between by six taps; what a state sounds like, and what is played
  when, is C's too. Of the same noise the blades differ 32 dB or more under what
  they were, the tones 54, the noises 56.
- The process whole takes 2 to 3 % of a core by its cycles, waking a hundred
  times a second; 0.5 of it was the card's calls, looked up anew each time. The
  page itself lays 0.1 ms a frame. The sound stands 1 to 3 s after the page, 5
  where the engine is built first; 0.1 GB. The loop leaves nothing for the
  collector, which stands still meanwhile.
- No card reckons any of this: asked (`IsOffloadCapable`), none of this desk's
  three outputs - the motherboard's, a USB one's, a display's - takes a stream
  of any kind onto its own hardware. The lanes are the processor's.
- A tone's order need not be whole. Geared 10.1 to 1, a motor of 14 poles has
  its tone at 141.4 a turn of the head, and lost the 0.4 each time that came
  round: what this scattered stood 7 dB under the tone, and stands 85 under now.
- Assumed, none measured here: a rod's lift, how much a rotor's own wash unrests
  it, the share of a beating wing's lift as it turns over and how long that
  lasts, a gear's second harmonic and how far its wheel runs out; how much more a
  blade bears than the next, how it swings in its disc, how many grains lie on a
  pad and how loud one knocks, a microphone's basket.
- Heard on Windows' WASAPI alone: ALSA and AudioToolbox are written to their
  headers and run on no card yet.
