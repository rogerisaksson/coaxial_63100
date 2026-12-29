# Findings: sound

What is heard of the crafts (`coaxial.audio`, the engine
`tools.cores.sound`), held to what was measured on benches. The scenes run
anywhere, no sound card asked for: `python -X utf8 host/tools/sim/soundbench.py`
(`--wav FILE`: to listen to). Held by `test_sound.py`.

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
  ornithopter's beat - 75 dB at 17 and 34 Hz, 8.6 m off - set how loud all the
  rest was put out: the motors' whine, 51 dB, was gone; let through, the beat
  pressed the whine down under the soft bound 34 times a second.

## The inverter and the motor on a silent brake

- The switching is never heard: 49.8 kHz, 43.8 at the least a flight asks for.
- The inverter's dead time (0.199 V under the board's own law) leaves 0.05 to
  0.24 % of the current at six times the electrical frequency: under the
  motor's own cogging there, so no tone of the inverter's is told apart.
- An outrunner of 12 slots and 14 poles is loudest at twice its electrical
  frequency, 14 a turn: 38.8, 47.1, 53.2 and 56.6 dB at 2 m at 100, 250, 467
  and 650 rad/s; at 467, 52.2 dB with no load and 63.0 at 3.4 N m. The law is
  laid on one measured motor of that kind (NTRS 20160009054, figure 7b); the
  growth with the load is that motor's 10 dB under a propeller.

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
- The hiss is Pegg's law for helicopters (NASA TM-80200) less 6 dB: laid on one
  11 by 4.7 inch propeller, whose third octaves from 2 to 16 kHz it then has
  within 2.5 dB.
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
  pull`): 10 dB in 60 ms, chopped 31 %, harmonics 7 to 17 dB under the first to
  the twelfth; in a flown pull 0, -4, -4, -11, -7, 2, 12, 8, 9, 7.
- A rotor's wash is a mass of air and comes late (NACA TN 3044), 13 to 30 ms on
  this head. Till then the blades stand at their whole pitch: they stall, up to
  10 dB louder and an octave and a half lower, and they meet the vortex of the
  blade before, which nothing has carried off: c / 4 h more load a pass. Before,
  told a held wash, the harmonics fell 7, 21, 34 and 40 dB and the roar was
  chopped 1 to 11 %.
- The roar stood 8 dB too dark at the full-scale helicopters' Strouhal number,
  and swept like a flanger over a floor as hard at 4 kHz as at 100 Hz.
- The tail rotor's tone stands some 10 dB further over the rest than on the
  films: the tips of the craft's go at up to 180 m/s. The same laws on a machine
  of the films' size, 1.58 m on a tail at 145 m/s, have the tail where the films
  do and the pulled comb at 0, 4, 7, 7, 5, 4, 0, -3 where the second film's is 0,
  6, 7, 0, 1, 4, 7, 6 ([aircraft](aircraft.md)).

## Wings and rods in a wind

- A clean wing by Fink's law (NTRS 19770011166), the fifth power of the wind:
  31.8, 47.9, 62.6 and 71.6 dB at 5, 10, 20 and 30 m/s for 0.35 m2 at 2 m. A rod
  sheds by Curle's dipole, the sixth power, about a fifth of the wind over the
  rod's width.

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

## What it costs, and what is not known

- A block of 10 ms takes 0.26 to 0.63 ms of one core, a craft; 2.3 MB. The page
  itself lays 0.1 ms a frame. The process stands 1 to 3 s after the page, 5
  where the engine is built first; 0.1 GB. The loop leaves nothing for the
  collector, which stands still meanwhile.
- No card reckons any of this: asked (`IsOffloadCapable`), none of this desk's
  three outputs - the motherboard's, a USB one's, a display's - takes a stream
  of any kind onto its own hardware. The lanes are the processor's.
- A tone's order need not be whole. Geared 10.1 to 1, a motor of 14 poles has
  its tone at 141.4 a turn of the head, and lost the 0.4 each time that came
  round: what this scattered stood 7 dB under the tone, and stands 85 under now.
- Assumed, none measured here: a gear's share of the tooth's load that shakes the
  wheel (2 %), a rod's lift, how much a rotor's own wash unrests it.
- Heard on Windows' WASAPI alone: ALSA and AudioToolbox are written to their
  headers and run on no card yet.
