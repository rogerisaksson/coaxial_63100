# Findings: pages

The terminal's pages and what they draw. The host's other findings:
[host](host.md); the board's: [FINDINGS](../FINDINGS.md).

- A `Feed` slept a period after the read: a 20 ms read at 50 ms fed 14 readings
  a second to a 20 fps page. Start to start now.
- HUMANOID rendered under `--keys` (a key a frame, `tools/render/page.py`): O
  turns the view, X puts the view at the other side; Shift+W runs the robot at
  0.90 m/s, W+A walks an arc the chase follows, C has the robot down with `[F]
  #201 stand` offered, the chair scene offers `[F] sit chair` at 0.8 m. The
  robot's process ran at 0.2-0.3 of real time on four cores, 8-10 frames a
  second. A frame at 15 a second showed the same state again 65 times in 235,
  the rest 0.036 s of the robot's time apart with 0.022 of spread, the process
  at 0.7 of real time in slices of 0.05 s (`terminal/views/playback.py`).
- HUMANOID's balloons (`gym.offered`, `coaxial.graphics.balloons`): from the
  robot's lay in the lodge facing +z the door 3.6 m at 12 deg, the bed 2.5 m at
  45, the chair 1.7 m at 62 - F1 go out, F2 lie down, F3 sit -, at 150 x 44 the
  bed behind the docked eyes and the bed's balloon at the eyes' edge. Numbered
  nearest first, F alone sent the robot from (0.12, 0.28) to the chair 56 deg
  aside, not the door ahead, and the robot fell at 5.19 s (scenarios item 9):
  numbered by the turn to each, F alone keeps what the robot faces. Lying on the
  bed the robot one offer read F where three had read F1-F3, and backing to the
  bed the door at the edge of the robot's sight came and went four times in 1.5
  s: one alone is F1 too, a thing once seen kept till the scene or the epoch is
  laid anew.
- The crafts' pages flew on a `Feed` thread in the page's process and drew the
  newest of the 20 ms steps: on a 200 x 56 truecolor terminal 13.4-18.7 frames a
  second, gaps p95 80-115 ms, the longest 484-639, the flight's Python sharing
  the GIL with a frame's 3D (16-33 ms) and rich's update (21-28 ms). Run apart
  as the robot's own is (`machine.process.apart`, `quad/flying.py`) and played
  back no further than 0.15 s behind what the flight said, a frame 0.1 s of
  flight time at the most: 18.7-19.3 frames a second, p95 66-77 ms, the longest
  75-89, flight time on at the wall's (1.00). HUMANOID on the same loop: 17.2.
- Played back at a frame's start, the flight reached the terminal 35-80 ms
  later, rich's update 24 ms and 51 at p95 - a collection of the whole heap in
  the update (28 at p95 with none): on screen the helicopter flew 0.67-1.48 of
  the true speed frame to frame (p5-p95), "it jerks". Each frame now leaves on a
  beat (`beat.Beat`: the last one's write and the 90th percentile of the work
  since), the heap before the page frozen, the flight shown at the beat's
  instant (`beat.drawn_at`): 0.98-1.02, the gap frame to frame 0.3 ms and 1.5
  at p95, a frame 61 ms where 55.
- A helicopter frame was 52 ms: the 3D 23 (the rotors' rings 7, 192 lines of a
  few numpy calls each), rich 20 (the CRT 18: every cell of the screen a list,
  twice, for the few dozen the CRT puts), compose 4. The chrome keeps rich's
  segments and splits the segments where the chrome puts (`chrome.Row`, the
  same cells on eight pages at seven instants), a ring's chords one call
  (`callouts.lines`, `line`'s dots): 35 ms, frames to 30 a second (`FPS_CAP`; a
  board read 20, `FEED_HZ`) - the helicopter 28.7, the quad 27.8 where 16.4 and
  13.8 -, each one a synchronized update (DEC 2026). On a course lap at 12.6 m/s
  the craft on screen is off smooth motion 0.04 dots (0.38 at p95), the path in
  the world 9 mm at p95; the chase holds the craft 15 dots off the middle, 43 at
  p95.
- HUMANOID drew a frame every 68 ms, the robot's motion on screen 0.59-1.07 of
  the true speed: the robot's playback eased to the process's ratio and caught
  up after the process. Held to what the page shows (`apart.LEAD_S`) and played
  back steady (`Playback.steady`, as the flights are): 0.92-1.03, the robot's
  wear window's passes a slowing, not a burst. The robot's frame was 57 ms: the
  room's edges 413 `line` calls (13 ms; `props.lines` an ink a call), the
  braille's runs a scan of every cell, rich 20. The robot's 3D drawn a frame
  ahead in a process apart (`terminal.ui.ahead`, the flights' too), the viewport
  two passes flatter (`Marquee` centres, `Chrome` takes the rate): a frame every
  36.6 ms (27.3 a second), what is left rich's layout of the robot's instruments
  (12 ms); the flights 33.8 (29.6), on the cap.
- HUMANOID's R crashed the page at once with no traceback
  kept; headless the page took R and saved 97 rows then, and R starting, three
  states and R saving is test_views_humanoid.py's. The
  suspect stands: a page started before `bus_block.FIELDS` changed (play and
  flex then; delta, delta_d and ahead) reads a block of
  another layout - a page is restarted after a pull.
- A page whose frame worked past 3 s could end the terminal, nothing said: its
  watch was faulthandler's timer, that reads every thread's stack from a thread
  of C's while they run on, and a call's frame or code let go of was read as it
  went. SHAFT ANGLE ended by an access violation in 3 of 3 with the watch
  falling in a frame's drawing, lived in 6 of 6 with it in the wait for the
  beat; a page whose calls go 400 deep ended in 7 of 8, within ten frames. Said
  by a thread of Python's, the interpreter's lock held
  (`terminal.ui.frame_watch`), it is drawn to its end in 8 of 8, each frame
  said, and no module of the robot's takes that timer (`layout_unheld_kit`).
- A terminal that found no C compiler drew every page in numpy, slow and with
  no word of it, the libraries built beside it: raster, identify, vision, way
  and prefetch each asked for the compiler before the library. SHAFT ANGLE's
  first frame took 2.8 s for 0.55, each after it 62 ms for 27. What is built is
  loaded now, and a core neither built nor to be built says so
  (`tools.cores.found`).
- The front page said a machine done by its sources' stamp alone: one whose
  libraries were gone, whose solids were not made, or whose cores a pull had
  left behind was let go, and a craft chosen so flew on numpy's own, x0.17 to
  x0.20 of real time for its first seconds. A machine's mark says all it was
  compiled on now (`tools.cores.marks`): the stamp, each library, the sources
  beside it, the card's CuPy. An entry waits while any of that is missing,
  queued too, and the one asked for is compiled next; sources that move under
  an open page are looked at every 3 s; a part that stays Python's is said on
  the entry, and in a page's corner how many run so now. Held by flying each
  craft its entry lets go.
- An entry was let go and its page built all the same. A drawing's compiled
  part is kept by the sources it is read of, and those were taken from what
  the process had loaded: two files in the page's drawing process, six where a
  solid's modules stood loaded, two names for one part. The heliquad's page
  laid its joints' C anew, 30 s. They are read off the files now, those a
  module imports as it is loaded: two files in every process, where all it can
  come to are 557; what a part is told besides is held by its value as the
  part is taken.
- What no warm-up had met was built on its page: the sparks of a craft that
  scrapes, the plates down the robot's back, and nine of the robot's parts
  that an errand alone asks for - three at the door, eight at the chair, five
  at the bed. The warm-up sits the robot on its chair, rises and hops, and a
  part met once is held on what it was called with. The measure is what a page
  writes to disk once its entry is let go: nothing, but the robot's page, its
  body.
- The robot's body is one of four, by what U undresses it to, and each was put
  together at the first press: 13.0 s from dressed to sheer. They are laid with
  its meshes, side by side, 21 s from nothing, and the press takes 0.5 s. A body
  off the disk drew no stick figure: the drives' axes were laid by building one.
  The figure's 2 063 lines were drawn one at a time, 153 ms a picture; in C, 32,
  the same to the bit.
- A terminal open as its tree went to another commit ran on with what it had
  loaded, 17 of 687 modules old, those that choose a part's C among them, on C
  compiled of the new ones. A terminal greys its entries at the first look that
  finds its own code moved and begins again at the second like it: about 6 s, and
  no old module as an entry is let go.
- A part laid anew at each pass binds its C each time: 1 ms, and the way home on
  three rotors went at x1.2 where it goes at x2.3 with the part kept.
- A core the compiler refuses ended the terminal: the front page's frame asked
  for the drawings' core anew each time, its sixteen sources compiled eight
  times in ten seconds, and raised what the compiler said. The bar before it
  had said READY. Now the core's numpy twin stands in for it, asked for no
  more; the bar names what is refused and why, and waits for Enter; the shell's
  screen is told after (`terminal.cold`, `terminal.warmup`).
- A terminal opened after a change of C stood with nothing on its screen: the
  interpreter's own three cores were built one after another, as the modules
  that load them were imported. They are laid side by side first, and said
  (`tools.cores.first`), and the rest are a task each on the bar. Every library
  gone, on a loaded desk: the first word at 4 s for 9 and 10, every core laid
  at 17 and 23 s for 26 and 27, two pairs.
- A page opened by its name after a pull compiled its machine's control system
  with the keys read by nobody: Q did nothing for the robot's 27 s, 100 where
  its C had changed. The compile is a task on the bar before the page now, as
  the cores are: Q leaves in 1.1 s, the compile ended with it.
- THERMAL OBSERVER said `AFE off` with AFE_ON high: no reading yet, the first
  sample is 30 s after opening. The page says which now.
- THERMAL OBSERVER and the side columns, a review's 29 findings against the
  refit:
  + `--switch` armed a real board with the break bypassed; now AFE_ON off,
    the latch cleared, the break in circuit, AFE_ON restored as found.
  + The map's centre patch was stripped, the middle 9.6 K off.
  + A hud counted one row and the column never paged: the
    page's 78 lines cut at 42; SESSION's THERMAL 17 of 20 nodes.
  + TUBES 37 cells in 36, the NTC's tube an ellipsis; ten rows on three pages
    wider than their boxes. The boxes: `terminal/views/thermal/boxes.py`.
  + The stand-in's budget never had seconds to the limit; the stand-in's load
    cycle put 45 A through the hot swap.
  + The trip's cap was asked equal to 1e-6 of a margin trimmed in 1e-3.
  + SENSE's `err` read +9 K on a model 0.1 K out.
  + The real board's `--switch` on the bench at 23.9 V: armed with the break
    in circuit, three legs at 50 % for 5 s (the observer's drivers 31 -> 41 C
    blind, the thermistor 0.9 K up after), disarmed, AFE_ON off as found.
- QUAD's pass on four stand-ins was 5.1 ms of 20, 16.2-17.0 frames a second
  on a lap: a slice's envelope weighed the identification's doubt a node, 42
  times (0.6 ms a pass), and the frame's forces were crossed a rotor a step in
  the world's frame, 40 crosses (1.0 ms). One margin a walk of the nodes and
  the four's torque once a pass about the frame's own axes (the frame the
  same to 1e-13 over 8 s of tumbling): 3.4 ms, 17.9-18.8 frames, 19.2 with
  nothing flown.
- QUAD's two plots inked and marked alike: a plot's left curve and scale one
  ink, the right another, the bus a mark a row as the height (orange and red had
  been the bus's and the temperature's).
- The board's raster on a GTX 1080 Ti (wgpu, Vulkan): 392x224 100 ms -> 2.1 ms;
  the menu's turntable 64 -> 13 ms at 52x18. BOARD ATTITUDE 66 -> 64 ms a frame
  at 200x60: the page's ground (32 ms) and paint (15) are the frame now.
- BOARD ATTITUDE, 150x44 on native://: 10.4 -> 29.6 fps turning (ANGLE 29.7).
  The page's frame was Python cell by cell - the face's paint 30 ms, the floor
  16, the shadow map 4 a new bin; on arrays now, bit for bit (test_paint,
  test_ground, 157 frames A/B), drawn a frame ahead in a process apart (`ahead`,
  `easel`), the page's own work 21 ms, rich's share 14-18. The page's feed asked
  a frame: 19 -> 27 new poses a second of 29.6 frames, the rest a read past a
  frame (25 ms beside the page, 14 alone). The page's start: one preload file
  for the machine's trees left each other's pages cold (decimates 1.5 s, outline
  1.0), a file a stamp now; the drawing's process 1.9 s cold, 1.5 of which
  wgpu's C types cffi parses in every process; a daemon, the process decimates a
  cold preload alone (a pool stopped the bench's page). On the bench from the
  front page 2.3 -> 0.9 s: the board's open 0.49 (the AFE's settle 0.3), the
  parts 0.10 (the map 0.25), the rotation vector 0.12, the first frame 0.15,
  drawn in-process on the warm card till the drawing's process is up, 2.1 s on,
  the exposure and vote carried; by name, the card cold, 2.5 s. The page's
  drawing kept from the terminal's start (`AHEAD`), a named page's before the
  loader's imports: by name 1.9 s, from the front page 0.9 s to the first frame
  of the process apart. The crew's decimates had dropped the bore's keep: a
  missing preload drew the two holes.
- The front page's model was drawn at inner height - 2 inside a 1-column
  padding: a blank row top and bottom, a column each wall. Now the box's
  full inside (checked at 90x28, 120x36, 200x60).
- The front page's stand shows the quad after the robot, 9 s alone in a
  hover and once over the nose: 10 ms a frame on the card, 69 on the CPU,
  where the stand keeps to the board (`terminal/stand.py`); QUAD's row had no
  kana.
- Rotor observer at a 200x60 terminal (can 95 dots, tuned at 21): the ring
  stroke grew to 3.0 dots half-width, pulled teeth floated loose. Stroke
  capped at 1.0 (0.8 broke into dots), the undriven tooth length drawn as
  track, kept out of any cell an area holds.
- One DC bus connector's screw hole drew as a box, then vanished into the
  connector (724f950 absorbs nested blocks): the circle test centred on the
  centroid and 14 unevenly spaced points read dev 0.047 (limit 0.03).
  Least-squares centre: a drum, like the other four; no other primitive moved.
- BOARD ATTITUDE face down drew the top's parts on the underside. The
  outline's grace adds the cell's depth span, and a tilted face spans
  0.036-0.08 a cell against a 0.032 slab: 533 of 535 drawn dots sat behind the
  slab. An edge on the slab's far face gets the fixed grace only; the face art
  (the top's layout) is not read from behind (rasters face down, up, tilted).
- A shaded cell keeps 0.4 of the dots at the least (`lit.braille`, 0.40 + 0.60
  of the light against the blue noise): on 0.04 + 0.96 of the light to the 1.5
  the crafts' mid-grey shells and the robot's clothes read as clouds of points
  beside the glTF and FBX models they were judged against. The robot's jeans
  (70, 98, 150), 0.062-0.068 m a thigh where 0.072-0.088, 0.052 m a hem where
  0.074; the shoulders' rings 0.118 m at 0.344 m where 0.14.
- The 3D world and what stands in it, a little dark beside the menus, are
  brought up by one curve, a channel's share of white to the power 0.8
  (`lit_cells.EXPOSURE`): 40 of 255 is drawn 57, white as it was. The drawn
  cells are 17-20 % lighter, their darkest quarter 27-30 %, their brightest
  hundredth 5 %; the menus' pictures, the HUD, the marks and the sparks as
  they were.
- The helicopter after the T-REX 700 beside the repo: the canopy a 0.57 m
  teardrop over the frames, red over black; a loft's fourth number drops a ring,
  and the lime canopy had sat under the frames, unseen from the side. The
  ornithopter's cabin 0.18 x 0.15 m, the wings a 0.085 m chord where 0.032 was
  drawn.
- The tty's face (VS Code 1.141's xterm 6.1 in Edge 154, WebGL, 125 %): a cell
  is the face's W wide, braille and boxes drawn to fill the cell.

| Face | Cell, device px | Note |
| --- | --- | --- |
| Consolas 14 | 9 x 22, 2.44 | 205 x 43 cells |
| Eurostile 14 | 17 x 19 | text strewn |
| Eurostile 12 px, lines 1.3, letters -3 | 11 x 22, 2:1 | read as Extended |
| Eurostile, letters -5 (VS Code's least), lines 1.2 | 9 x 20 | 205 x 47 cells |

  Latin glyphs past the cell overflow, never rescaled. Too wide and
  uneven either way: back on VS Code's own. DTC's Eurostile Extended reaches
  Chromium as Times New Roman: a cmap subtable truncated.

- The terminal's keys from one table (`terminal/ui/bindings.py`): HUMANOID's
  bound in five places, each page a different way; where the bindings met, the
  arrows lifted the robot's view and paged the column, Esc in the prompt left
  the page, F's choice outlived the keys that followed, the rotor's keys took
  lower case alone, SESSION's + - were unbound. At 150 x 44 the 13 pages open
  with the column a rail - the rail's arrow breathing with the screen's sweep, a
  key's ink to (28, 191, 191) and back over 5 s -, the front page's panels up
  (no Tab); HUMANOID's pairs ran 194 cells, the terminal's at the bar's right
  end now, the page's cut before the terminal's. Esc over HUMANOID showed a
  small second front page; now the front page, the band the page's name alone.
  Folded, BOARD ATTITUDE drew the open column's 106, chat, render a 24 column;
  now `taskbar.room`, 141.

- Every page on a 60 Hz screen drew 20 frames a second where 30 were asked:
  DWM tells its refresh period in the counter's whole ticks, 166 666 of 10 MHz,
  a thirtieth of a second 2.000008 of them and laid as 3 refreshes
  (`refresh.laid`); the suite told the refresh by `COAXIAL_REFRESH_HZ` and
  never read DWM's own. The rate DWM states where its period is that rate's cut
  to whole ticks (`refresh.stated`): 33.3 ms. SHAFT ANGLE drew the newest
  reading of a feed on a clock of its own: frames 50.0 ms apart against rounds
  51.0, a frame in 25 to 45 showed the reading before on the stand-in, one in
  10 on native:// with one in 13 taking two; at 33.3 ms one in three (34.4 %).
  Read as each frame asks (`Feed.kick`) and drawn between the two readings its
  frame falls between (`show_angle.Shaft`, `playback.Playback` at
  `beat.drawn_at`), parent and change run by turns: the needle's step over the
  shaft's rate and the frames' gap, 1 the even, spread 0.079-0.085 where
  0.18-0.26 on the stand-in (four runs each), 0.14-0.16 where 0.47-0.48 on
  native:// (two); steps under a half none where 2.3-4.1 %, and 0.9-1.4 % where
  10.0-10.5; over one and a half none where 0.5-2.3 % and 7.3-7.8.
  The playback's clock stood `LAG_S` less a frame behind the newest reading,
  its lag's error taken before a frame's own advance (`Playback.at`): 19-27 ms
  at 33.3 where 60, ROTOR OBSERVER's 3-9 at 50, on the newest itself in up to
  6 % of a run's frames (31 % at 50 on native://). Taken after the advance:
  59-61 ms and none, five runs each by turns.
  Left: the die and the field read again every 5 s stop the loop a round over
  100 ms on native://, the needle held two or three frames, no leap after; on
  native:// the needle's spread stays 0.14-0.19, the lag not its cause. At 33.3
  ms a frame comes late where the write of the frame before and its own lead
  pass the period, the loop waiting for that write (`screen._Frames._held`:
  every late frame of 7 runs begun over 8 ms past its time, the frame before
  still in the loop): the machine loaded, 65-75 % of 32 threads busy, ROTOR
  OBSERVER 15-36 % of its frames, QUAD 19-25, SHAFT ANGLE 0.4-15; at 23-40 %
  0.4, 0-13; at 50 ms 0-0.9 % did. ROTOR OBSERVER's frame asks the window of
  the console nine times, 2.2-3.3 ms; held for the frame's drawing, three
  asks, the frame was 14.5-17.1 ms where 14.8-21.9, no more than the runs
  differ - the asks are where the loop lets the feed's thread in -, and the
  hold was put back. The emulated board's pages not measured.
- The heliquad's page fell from 30 frames a second to 20 and back: of 500 frames at 190x55
  62 % came late, for a frame that misses its slot waits for the screen's next refresh, 50
  ms after the last and not 33. A frame's work was 18 ms at p50 and 33 at p90, over half of it in
  asking its flight's queue. Where the heliquad flies a laid line its law's row holds all of
  that, 26 214 steps of 23 numbers, and each state told the page took it along: 4.7 MB, 10
  ms to read and as long to write in the flight's own pass, whose pace fell to 0.84. A state
  leaves the line at home now and is 6 to 8 kB: 30.0 frames a second, none of 500 late, the
  work 9 ms at p50 and 15 at p90. The helicopter's, the aerobat's and the ornithopter's hold
  no such line.
- The heliquad's page opened in 43.5 s: each of its joints' meshes had its solids read off the
  disk and unpacked anew, 78 times 0.45 s. Read once a process the page opens in 14. They are
  193 000 triangles for the 1 100 dots it covers 2 m off; what of them lies in one cell of 4
  mm there and faces one way is one corner now, 65 000 for 0.1 % of its dots and 2.3 of 255
  of its colour: a drawing took 50 ms, and takes 25, so that each frame has its own.
- The robot's page drew 14.6 frames a second, its work 38 ms of each. Half of that was the
  lines from its labels to their things, 67 a frame, each laid on a picture of its own and
  read off all of that: 0.26 ms, dot by dot 0.008, and the same dots. 8 ms were waited in
  each frame for a drawing that takes four; one is waited for now where it takes as long as
  the last and is as near as that. 28.8 frames a second, none past 45 ms. The robot's own
  drawing is 143 ms, half its cloth and half its 364 000 triangles: 7 pictures a second.
- The physics' pace in the corner went from 1.00 to 0.28 and back though the world kept the
  wall's: a flight tells its state each pass, and the pace told was that pass's own, its
  loop's turns and rests in it. Told over half a second it stands.
- The corner draws its last 40 frames' periods, a Braille column each: a flat line, and a
  frame as high as it is late.
