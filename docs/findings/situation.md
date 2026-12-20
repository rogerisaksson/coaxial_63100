# Findings: situation

Where the robot is, read from the sensors each pass
(`machine/senses/situation.py`), and the text that fits the situation laid over
the robot's law (`lisp/humanoid/situations.lisp`); tests/test_situation.py
holds both.

- Six readings the robot's law has anyway: the floor's grip, the least either
  sole has felt; the floor's rise a metre along the way under the
  standing soles; the share of the robot's weight borne off the soles;
  the pelvis's up along the world's; the push on the robot above the
  soles, of the weight; how high an edge met the swings.
  A situation is bounds on the readings, `(defsituation NAME (READING
  below|above X) ..)`, entered over the fifth inside each bound, and caps on the
  rhythm's amplitudes, blended in as far as the robot is in the situation
  (`situation.gripped`). Seven named: slippery under 0.25 of grip with
  `ice_walk`'s caps - the surfaces' text before the situations -, uphill and
  downhill past 0.08, seated and lying by half the weight borne and the pelvis's
  upright at 0.5, held by a fiftieth of the weight on the robot, stepping over 2
  cm.
- Read as the standing soles' mean, the ice was told 1.24 s after a sole landed
  on the ice: the left slid at 2.30 s and read 0.101, swung, and the right stood
  alone on 0.6 till the left stood alone again at 2.95. The least of the two
  tells the ice as the slide is read.
- Entered unannounced, by the world's own contacts, at 4 lays of 4 (0, 2e-4,
  -2e-4, 4e-4 rad): the ice told slippery 0.56-0.57 s after a sole lands bearing
  160 N (1.71 s; the slide read at 2.30); the ramp uphill 0.16 s after a sole
  lands (2.23 s); the chair seated 1 ms after the seat bears half the robot's
  weight (1.82 s); the wall held 2 ms after 22 N on the wall (2.21 s).
- Told at the slide, the unaware ice's caps hold the robot 0.65 s sooner: in the
  scene's 6 s of walking the robot goes 1.88 m where 2.17, standing, at 13 of 13
  lays; the scene's goal 2.0 -> 1.8 m. The other 21 held scenes, the 12 replays
  and the robot's flat walk the same to the digit: 51 s, 0.70 m/s, 408 J/m, 2.55
  off the band.
