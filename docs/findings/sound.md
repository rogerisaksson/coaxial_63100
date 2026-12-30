# Findings: sound

What is heard of the crafts and of the robot (`coaxial.audio`, the engine
`tools.cores.sound`), held to what was measured on benches. The scenes run
anywhere, no sound card asked for: `python -X utf8 host/tools/sim/soundbench.py`;
to listen to, `soundstand.py --flac FOLDER`. Held by `test_sound.py`.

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
- What a noise is coloured by is the state its straight way left at. Taken off
  the floor's, 200 m up on the bench, it was a second old.

## Gears

- A gear is as loud as what it carries: 77.1 dB(A) of power at a kilowatt and
  12.3 for ten times that (the 80 % line of VDI 2159). A share of the tooth's
  load that shakes the wheel, 2 % assumed, had 47 dB at 1 m for 58 at 140 W, and
  the same 69 at 1.8 kW.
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
  pull`): 9 dB in 60 ms, chopped 32 %, harmonics 8 to 16 dB under the first to
  the twelfth; in a flown pull 0, -4, -4, -11, -7, 2, 12, 8, 9, 7. Flown on
  evenly at 8 m/s, as the filmed one is while it is calm: 0, -5, -8, -8, -13,
  -12, -16, -18 for its 0, 0, 0, -10, -6, -10, -15, -16.
- A rotor's wash is a mass of air and comes late (NACA TN 3044), 13 to 30 ms on
  this head. Till then the blades stand at their whole pitch: they stall, up to
  10 dB louder and an octave and a half lower, and they meet the vortex of the
  blade before, which nothing has carried off: c / 4 h more load a pass. Before,
  told a held wash, the harmonics fell 7, 21, 34 and 40 dB and the roar was
  chopped 1 to 11 %.
- The roar stood 8 dB too dark at the full-scale helicopters' Strouhal number,
  and swept like a flanger over a floor as hard at 4 kHz as at 100 Hz.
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

## A wing that beats

- The ornithopter's wings were drowned: its beat 42 dB(A) and its wings' hiss 38
  under motors of 58, the whole as even as a hum. What turns there has one
  energy: the wings' mass, 0.113 g m2 on the motor's shaft beside the motor's own
  0.120, slows the motor 24 % through a stroke's middle and gives it back at the
  ends, and turns the gear's load over, 2.3 times its mean either way. Told so,
  the whole swings 26 % at 37 Hz, twice a beat, where none of it did.
- A wing's lift peaks as the wing turns over at a stroke's ends (Dickinson,
  Lehmann and Sane, Science 284, 1954), and what is heard of a wing is how its
  force changes (elifesciences.org/articles/63107): a third of the mean lift
  there, over in a tenth of a beat, takes the beat from 42 to 57 dB(A).

## The air is never even

- How uneven a noise is: its power between 1 and 4 kHz swung at 8 to 256 Hz,
  over what an even hiss's own swings. Two filmed 3D helicopters have 11 to 21,
  6 to 10, 5 to 8, 19 to 27, 7 to 11 and 4 to 7 an octave each; ours had 7 to 11,
  3, 3, 21 to 26, 14 and 9 to 12: too even from 16 to 60 Hz, its blades' chop
  too much one like the next. Now 13, 6, 6, 16, 8 and 8.
- Every noise comes in bursts on eight scales an octave apart, as eddies break
  into eddies (Kolmogorov 1962), and is as loud as before.
- Two thirds of what a blade meets are eddies that stand in the disc and that
  the next blade meets again, a third is its own. A smaller one has less of the
  blade in it: weighed by its strength alone, the blade tone's seventh harmonic
  stood 13 dB over a filmed helicopter's. One blade bears 1.5 % more than the
  next. Half a turn after the canopy a blade passes the boom, a fortieth of
  that one's pull.
- The canopy's pull is laid on the whole blade, though it ends 0.26 m ahead of
  the mast. Under the innermost strip alone the chop lost 10 dB as the craft
  hovers, and the comb stood 13 dB off the filmed one's; whole, 8.
- A blade is a fork held at one end. The 700's bends stand at 42, 120 and 270 Hz
  as it turns, and the air damps them as a hand does a fork: all they change lies
  30 dB under the rest. A twist, at 234 Hz, the air hardly damps: gusts and
  slaps ring that, 4 dB more in that third octave, 11 dB under the whole where a
  film has 10. Stalled, a blade flutters there of itself; no flight of ours pulls
  it so far.
- On its way a sound is strayed by the air's own eddies, and its treble swells
  and fades with them.

## Each craft its own

- The ornithopter's wings are films on spars, 16 to 18 beats a second, both
  pairs turning over at once: 35 turns a second, its tips at 34 m/s. A slack
  film flutters as a flag does, at 0.3 of its speed over its chord, its lift
  with it by 0.15; its creases buckle by the work the wing does, two millionths
  of that heard, loudest at 2 kHz, where 3.4 mm facets ring.
- Most of what such a wing sounds, it sounds as it turns over
  (arxiv.org/abs/2610.37190): it snaps to its other side as a sail does, and
  runs back into the vortex it left. The root goes through a little of that,
  slowly, and hums; the tip, 23 degrees of the beat late on a spar that gives,
  whips through it all and tears it, no turn like the one before. Asked for no
  lift it beats on, 15 dB under a full stroke.
- Beside filmed wings: 60 % of 50 to 500 Hz lies in the beat's own tones, a
  hummingbird's 34; one turn strays from the next by 0.6, theirs by 0.8 to 0.9.
  From 400 Hz to 4 kHz it swells by 0.5 and one flap is 0.5 like the next: a
  dragonfly 0.64 and 0.27, a hummingbird 0.51 and 0.55, a film's 0.46 and 0.38.
- A propeller's blade is the fork a clamped carbon beam is: 67 Hz and a twist at
  520 on the quad's, 71 and 420 on the aerobat's, each yielding a third of what
  the 700's does and less. One blade of the two bears 2 % more.
- Where the flow leaves a wing it is 10 dB louder at a third of its Hz: by the
  lift it would have as it goes through the air, its propeller's wash with it. In
  that stand the aerobat's wheels, legs and tail.

## A start and a stop

- A rotor was seen to turn for a second and a half before it was heard, 20 to
  30 dB under the flight. An ear begins used to a quiet field, 45 dB, and opens
  up under 60 dB by more than half of what it misses.
- A flight ended with its rotors at their idle, put on the next ground at rest:
  they stopped between two pictures, their sound cut. Now a flight's last row
  waits till they stand. Let go, the 700's head is still after 8.4 s, the
  550's after 4.1, the aerobat's propeller after 1.6, the quad's after 0.7. On its
  drag alone, that goes by its speed's square, the 700's crept on for more than a
  minute: 0.05 N m rubs in each motor.
- What has sunk past 12 dB under what the ear is used to opens it at once, by a
  quarter of a second's mean: a flight's own swells it leaves. The 700's treble
  falls from 58 to -47 dB in eight seconds and is never up. What its blades
  displace, rounded and differenced twice, hissed at 26 dB from 4 to 12 kHz
  however slowly they went, and rose as they slowed: that goes through two poles
  by their turn.

## What stands about it

- A wall gives a sound back: a way to the ear's image behind it, as much of it as
  the wall is wide and high enough for (Fresnel's), read off what was heard
  straight by when it left: an echo has a doppler of its own. The hangar's lie 10
  to 20 dB under a craft.
- A house in the way is a screen: 6 dB under 250 Hz, the treble gone, little by
  little as the way round it grows.
- The course's hall, 750 m3 of boards on grass, rings for 0.9 s. A window lets
  that through as it fills the ball round one, either way. Let in at the wall it
  was heard as an effect.
- Under a low belly a sound goes to the ground and back and stands: +6 dB at
  1.2 kHz with the craft's middle 0.2 m over the pad, higher the lower it is,
  gone at 0.7 m. On the pad and the runway alone: grass takes the treble a belly
  gives back. What comes off pavement keeps its treble too.
- A rotor's wash goes along the ground 1.6 times as fast as through its disc.
  Over 4.5 m/s grains hop in it, more by its speed's cube; a disc as low as half
  its radius has them in its blades. The 700 has 10 a second as it leaves the
  pad and 230 as it is thrown over just above it. On grass, a seventh.
- An ear that faces a wind has 92 dB of it at 9.4 m/s, the most under 150 Hz and
  32 dB less four octaves up; the ear in the head's lee 8 dB more. Foam takes 20,
  assumed; one that rides along has a film's microphone's basket, 8 more. The
  wind a man has swings by a root of the weather's, 2.5 s late.
- The trees are cones: a spruce's needles, each a rod a millimetre thick that
  sheds at 0.2 of the wind over that, 1 kHz at 5 m/s. Their power is Fegeant's by
  way of Bolin (KTH TRITA-AVE 2006:86): 12 dB and an octave more in twice the
  wind. Their colour is two recorded stands of pines', 1.9 dB rms off either; they
  swell by 0.31 of their power's mean from one 10 ms to the next, seven stands
  recorded 0.23 to 0.61. In patches that hung still and let go they crackled. A
  gust comes to each tree as the wind carries it there.
- What stands about is as loud whatever flies there: opened up to as a rotor ran
  down, a wind that blew no harder rose by 13 dB. After a cut it comes over in
  1.5 s.
- A head comes round 0.22 s after its eyes. What goes past fast is heard off to a
  side till then.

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
- **A step** is the force on the foot, told a pass apart - a thousand times a
  second -, through the sole's spring into the lodge's boards. A foot with its
  shank on a sneaker's sole, 20 mm at the heel and 13 at the ball, beats at
  30 Hz, a pad of the robot's at 60; 60 mm of spruce on joists 0.9 m apart at
  162 Hz, 162 times one, four, nine and sixteen its higher beats. Reckoned apart
  in steps a hundredth as long the same blow is 0.3 % off. On a joist the first
  beat is not struck, so no two steps are alike. A mattress lets nothing through.
- **A sole hisses** as it is pressed, by how fast the force comes on: gum, and
  the air from under it. How loud, and that it is dull, are assumed.
- **The room** is the lodge's own boards, panes and bed, 13 m2 of open window in
  96 m3, and 12 m2 more for what a home has in it: a sound lasts 0.6 s, where
  measured living rooms have 0.5. Each of 64 lines is an echo, as late as the
  echoes of a room so large come in, and is turned into all the others. Who
  listens at a screen is given half of it, assumed: in the room itself two ears
  set aside what comes after (Koenig, JASA 22, 61).

| 1.2 m off, dB(A) | half a second's middle | the loudest |
| --- | --- | --- |
| standing | none | none |
| walking, 0.8 m/s | 37 to 43 | 51, a step |
| ... its joints alone | 36 to 41 | 49 |
| sitting down, rising | 16 to 37 | 53, a step |
| moving in the bed | 15 to 40 | 48 |

A quadruped of 15 kg was measured at 73.5 dB(A) on a wooden floor half a metre
from its feet, 0.5 m/s, 83 at the most, and 8 less on a gait taught to be quiet
(arXiv 2506.23114).

What misled:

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

## What it costs, and what is not known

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
