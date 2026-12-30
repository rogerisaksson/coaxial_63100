# Findings: state kept in more than one place

A state machine nobody wrote down is a few flags that are read together. Each is
set on its own, so they can disagree, and then the machine is in a state nobody
thought of. This page lists the ones found in the robot, its errands and its
boards, what each did wrong, and what holds it now.

## How they were looked for

- **By reading**: every name given constant values in some places and compared
  with them in others. One that is set and never tested, or tested and never
  set, was read first.
- **By their loops**: a flag a loop sets one way and never back. The live
  machine's failsafe was one; the seven others say a line once.
- **By random words**: the robot told a word at random every few seconds, 100
  minutes of it: any fall or fault, any flag left over once it stood still.
- **By walking them whole**: every word told in every state a machine comes to,
  where its states can be counted (`tests/walked_kit.py`). The board's stage,
  drive, loop and joint have 756, the bootloader 2 570.
- **By asking at random**: 60 000 ops on the wire, half of them a program's own
  with a byte or two bent: one the board refuses leaves its memory as it was.
- **By counting flags**: `tools/dev/machines.py` lists every object of the
  host's that keeps where it stands in two flags or more. A flag read through
  a dict's `get` it did not see: counted so, five more stood in two flags.
  The steering is one value now; the two views, the stand and the keys' twist
  have their own page (view_states.md). None waits unwalked.
- **By counting moves**: `tools/dev/moves.py` counts, in C too, the moves of a
  kept state one function lays by hand in its branches, a loop's own variables
  with them. Forty-seven functions hid two or more - the board's lease, the
  solver's dual loop, the CRT's level, the keys held. Each reckons its next
  state in one place now, its answers the same to the bit.
- **By proof**: a move's table is refused before it is played, if a phase of it
  may never end or may find none after it (onward.md).

## What was found

| Machine | State kept in | What it did wrong |
| --- | --- | --- |
| A move of the robot's: bed, chair, floor | seven fields and nine numbers a phase | sat up with its feet past the bed's edge and slid off, 45 of 47; turned over anew where it lay on its side, 8 tries in 40 s (onward.md) |
| An errand of the robot's | a row's word, which could forget to stop it | trod against the loft for good (spots.md) |
| An errand docked at its thing | the errand, and the thing among what the robot sees | lost behind the robot, the chair was "nothing affords it": the errand over, the robot left standing before its chair |
| The robot's brake | four fields | laid down anew as it slowed from a run to a walk, it set out on the spot by itself |
| A walk's brake before a turn | one pace it began over and ended under | begun at 0.76 m/s it was let go at 0.74, 0.04 s on: the robot fell on its way to bed (spots.md) |
| The robot's steering | the pelvis ended a turn, the heading told it began one | told an arc and a spin by turns each pass; 0.1 s of it felled the robot by its bed |
| The same, its turn in place | two flags, a turn's and an arc's, and the turn told as soon as it was wanted | going 1.2 m/s it was told a turn in place, then an arc, an arc the other way and a stand, all in three seconds and its rhythm never still: the robot fell 11 s into an exit. One value now, a turn come to through a stop alone (`steer.stepped`) |
| The terminal's views: the rotor's demo, the front page's stand | flags read together | a burst's 80 A written 20 s after the board cut it; a raster held while a page ran, a menu never warmed (view_states.md) |
| A look's place on the floor | the map's, by the whole of its fit, and the estimate's, weighed | the loft stair told 6 cm near of a robot that stood still, every run on the gate's Mac (sight.md) |
| The robot's way | begun in a thing's margin, any line counted as free | walked over the bed's corner; 2.56 m through a bed in the test |
| The robot's tread | on until its point was reached | told to stop, it trod on |
| The robot's walk as it begins | whether a sole stood ahead of its capture point, a stand's within a hair of it | pushed off at once or 0.12 s late by 0.1 deg of its heading, its first step 7 or 3.5 cm: the same walk crossed a hole in the floor from 34 of 48 stands, from all of them with neither asked (scenarios.md) |
| The robot fallen | any touch but its soles | fallen as its hand brushed the stairs, standing |
| The robot settled | a reading kept over a reset | settled before it had stood |
| The bootloader | a state and a flag, `verified` | six ways, below |
| A machine run live by whoever writes to it | `status`, and a flag that its failsafe had been played | silent a second time, it held its last setpoints for good, its knees at 30 deg; stopped then, its failsafe was passed by |
| The same | `status`, and the queue it was sent | started again after a trip it played what the trip had left: a knee went to 35 deg unasked; started as it ran, it was disarmed under its player |
| The relay of the tests | what a suite is booked for, held from the suite's own jobs too | the errands' suite waited 18 minutes for memory it held itself |
| A suite of the relay's | its tally, and its process's exit code | every check passed and its process broken as it ended, the run was red and named no suite |
| A compiled part of the robot's law | the points it was traced on, `why` it stays numpy's | one more point bore the robot, and its legs' leave (`cascade.leave`) ran in numpy for good: 5 of 12 of what the robot does, 72 us a pass for 30 |
| The board's motor stage | its outputs, which a break clears, and the duty and the lease it was given, which stayed | armed again after a break it drove its old duty unasked; its lease ran on past it |
| The board's motion sensor | `ready` once its bus was up, its reset still on | held within 0.1 s of its supply it stayed silent for good, and told its last values as the robot's now |
| The board's drive, stage and loop | six modules' own flags | fourteen ways, below |
| The board's stand-in | its own copies of what the board holds once | parted from the board in ten ways: a refused mode armed the samples, a duty and a hold outlived a break, a duty was taken past the lease, its bootloader sealed over a record not in its flash |
| The rig (`Coaxial63100`) | a session, and whether it was made ready | an `open` refused at its supply left the session; the next `open` took the rig for open, its front end off |
| A part on its own thread | four flags that outlived the thread | stopped amid a long step and begun again, two threads stepped the one part |
| The page's writer | the frame in flight, and the thread that writes it | an error other than the terminal's ended the thread; the page waited for its frame for good |
| The CRT's level | a level, and whether it was a trial | resized amid the trial, the page forgot it was one |
| The loop's setpoint, on the host | the board's ring, and the host's memory of the last one written | rows told or dropped since, the same setpoint written again was sent nowhere: the board stayed on a row's |

The board's fourteen. Walked whole, the board as it was came to 2 740 states, and
2 226 of them broke a law:

| Told | the board |
| --- | --- |
| samples off, the drive running | held its last duty with the bridge on, the law and its trip blind; `mode off` did not help |
| a mode it refuses | armed the samples all the same, and locked the meter |
| the stage off and on again, a mode running | stood in the mode with its outputs off, dead |
| the joint's gate closed, or shorted | drove on: 0.5 A through a gate that said closed |
| a joint's config anew | drove on at the current the joint before had asked |
| the loop off | drove on at the loop's last current |
| samples off, a row playing | told that it plays, and played nothing; the lease never ran out |
| emergency power, its time run out | ended it in the envelope and left it in the drive |
| a dead time, amid a counted hold | stopped counting: the hold and the lease never ended |
| a break, amid a counted hold | kept the count |
| the stage on, while it is on | went to zero, and drove the old fraction again a period later |
| a recorder's task it refuses | took half of it: a stride of 10 bytes over 3 fields |
| a new task, after a ladder of rates | kept the ladder's filter: 8 triggers a record for 4 |
| the drive's polarity pulse, its length set amid it | began the pulse again |

The bootloader's six, each found by the walk with the ops that lead there:

| Told | the node |
| --- | --- |
| a `verify` that says no, sealed | stayed sealed: `go` ran an image that had just failed |
| the same, verified | stood verified and refused the seal |
| a `verify` that says yes, sealed | was taken back, and refused `go` |
| a `record` after the seal | stood sealed over a record its flash had not |
| `assign` after the seal | took a seal with no image offered |
| `erase` within 20 ms of `go` | jumped into the memory it was clearing |

Those that waited, taken one at a time:

| Machine | State kept in | What it did wrong |
| --- | --- | --- |
| The wire's chunks put together (`fusta_wire.Reassembler`) | the last sequence, whether any, the pending one and its count | a chunk of an older frame come amid a newer one took its place: the newer frame lost, in 12 of the 24 orders of two frames' chunks |
| A gate's count (`gate_spec`) | `armed` beside the window and the windows written | a count of 0 wrote one window; a word was taken and met in the robot's loop at the first window. `armed` is now read off the other two |
| A program's job (`jobs.Job`) | a handle, or a group | a second program started took the first's place: the first ran on past its job |
| The frame rate's tuner (`rate.Rate`) | level, wait, trial, frames held | at the cheapest level and still over its budget, the richer level was tried each `wait`: 15 slower frames for nothing |
| A view's mouse (`console_mouse.Mouse`) | four fields | the middle button's release let go of the left and the right, their presses still owed a release: the next press read as a chord |
| A client of the robot's world over the net (`FuStaClient`) | closed, connected, the server it began | the server it began itself and could not reach ran on: the dial stood outside what a failed opening undoes |
| A drawing ahead of its page (`ahead.Ahead`) | its worker, and whether an ask is out | closed while its worker was slow to end - 0.2 s after it was told to -, it held the worker and said it ran: `test_paint` red under the gate's load, 0 of 64 alone |
| A tube's frame on its way out (`tube_frames.Frames`) | the frame drawn, the frame waiting, its beat | a frame drawn while one waited for the writer was written ahead of it, or took its place unsaid: its page's two callers never do so, the tube did not hold them to it |
| The model's prompt line (`spinner.Prompt`) | busy, a row up, its thread | told busy again it forgot the rows printed since, and painted short of its line; told busy after its answer it showed the answered prompt busy, nothing turning it |
| The crew that draws a frame in bands (`crew.Crew`) | its pipes, its processes, the bands in flight | a collect cut short left the crew open with nothing in flight: the next frame was handed the strips of the one before, and every frame after came one late |
| The stand-in's STO chain (`SimulatedSto`) | the wall's clock, beside a stage on the board's own | a board told its seconds recovered from a break only as fast as its host was slow: `clear` after a break left BIF standing on a fast host, and the stand-in parted from the board's C on windows-arm64, 3 gates of 4 |
| The stand-in's thermal pair (`SimulatedThermal`) | the wall's clock at its haste, beside a board on its own | read with the chain's: what the pair times ran on the wall beside a board told its seconds. No test parted on it; on the board's clock now, as the chain |
| Setup's screen (`console.Screen`) | what the terminal was, kept at each taking | taken twice, what the terminal was before was forgotten and it was left unechoed; given back untaken, it closed a screen never opened; stepped aside from untaken, it took the terminal. No caller does so today |
| The stand-in's grant of emergency power (`SimulatedThermal`, `SimulatedDrive`) | the pair's grant, and none in the drive | the grant was the pair's alone: the stand-in's drive never left its continuous ceiling, where the board's goes out to its hexagon, and four granted turned 721 rad/s for the board's 744. The drive is told, from the stand world's one clock; the quad's space knows the hexagon's share (`pull.HEX`, 1.0491). The twins' walk tells the grant: 136 states. The walk's first try parted on a path with no grant - the stand-in's shaft is its model's and had turned to the loop's setpoint over the states before, where the board's stands as it is told; the walk writes the setpoint aside of the shaft at each state |
| A Renode kept ahead (`warm.Spare`) | gone, its process, whether it is up | ended amid its warming at any of three steps, nothing was left running: sound. Warmed twice, a second Renode was started over the first, which ran on unheld; no caller does so today (a thread a spare). A warming begins once, and none where the spare is ended already |
| The robot's limb on Renode (`boards.EmulatedLimb`) | disarm asked, disarmed, its thread | framed, left silent, disarmed and closed in every order held but one: a disarm asked of a limb closed told its closed boards' drives off once more - a server standing down as its terminal closes. Closed, the limb counts as disarmed |
| An emulation on Renode (`emulator.Emulator`) | its process, its monitor's socket, its spare | started again while it ran, it failed on its own work and its failing stopped the Renode that ran. A start is refused while its Renode runs. Walked on Renode: one Renode or none, and stopped, no socket, no log and no work left |
| The robot's vision apart (`vision.Apart`) | a look in flight, a ready owed | a join cut short let the look go with its answer unread: the next look's join was handed nothing of its own, and every answer after came one ask late. Answers are counted asked and read; a read goes past those a cut-short one left |
| The robot's wear's windows apart (`worn.Apart`) | the window in flight, the answers awaited, its landing | paced, a window shut while the one before still flew - its process a window behind - took that one's answer and let it go: the load its process had laid on its own body was never laid here, and the two parted till the next lay. A lean after a window shut wrote the next pass over that window's last row before it was read. One flight at a time now, and none of its rows written while it flies |
| The crew that draws on a card (`gpu.GpuCrew`) | its rasters, the frame drawn and not collected | closed with a frame drawn, it held that frame and said one flew: a closed crew handed a frame out |
| The robot's camera (`camera.Camera`) | a look in flight, a READY owed | a look's send cut after the look before's answer was taken left a look said in flight that none was: the next look waited on an answer nothing owed, the loop held for good |
| The robot's gates' scope (`gate.Scope`) | its gates, the rings laid for their streams, whether its commands are heard through it | a gate armed on some of the streams raised at the first stream left out, the gate half armed: its spec's `streams` never worked. A gate disarmed beside another left its rings laid, filled each pass for no gate |
| The robot's planner apart (`planner.Planner`) | the ask in flight, the things its process was last told | an answer's read cut let the ask go with its answer owed: the next ask was handed that one, and every ask after the one before's. An ask's send cut had noted its things as told: the next ask said the same things, or these rows of them, of things its process never had, and the process ended on it |
| A view's keys in a terminal (`console.Keys`) | the tty's line mode kept, the console's mode kept, the mouse held, the kitty protocol pushed, the view whose keys are held | an interrupt at a write to the terminal as the keys left - a second Ctrl+C - skipped the rest of the leaving: a tty stayed in cbreak, a console's mode was not put back, the dead view's keys stayed held. One at a write as the keys came left the same, no `with` leaving for them |
| A relay's warm containers (`linux_pool.Pool`) | its batons, the free ones, the jobs entered and ended, whether its batons still join | every job of the relay entered and each with its baton, a further baton's turn came in the ledger's queue: the baton joined and stood idle, its cores booked, till a job ended - the batons past the jobs were let go as a job entered or ended, never as one joined |
| The ornithopter's law beside its scalar twin (`ornithopter.Core`) | in a stunt last pass, each fed-forward memory none or held | the scalar reference counted the inflow along the thrust by its size alone (`copysign`): sinking under a hard pull - a fall's burn, 10 m/s down - the scalar law asked 33 rad/s more of the wings than the compiled law that flies. The parity check flies 3 s and never sinks |
| The robot's gaze (`gaze`'s `st`) | the places a scan has left, its dock fixed, the looks past a scan, walking, its floor anchor, exploring | an errand dropped by another than its own words - a key that took the walk over, another thing said, what it was to do refused - left the robot's eyes the errand's: on its dock, turned 50 deg back as the robot walked on by key, no floor anchor under them at any of 360 passes; dropped amid its scan, the looks past it were counted for good and no look explored |

The tuner, the mouse, the drawing ahead, a tube's frames and the net's client are walked; the reassembler, the gate and the job stand in one value each, as do a session's link, a boot's capsule - walked too - and a reservation's notice.

Walked and found sound: where each sole is in its step (`machine.law.soled`), two flags laid anew each pass till it was one value, the same asks to the bit, 6 places ([the stride's states](stride_states.md)); a tube's cell planes (`tty_plane.Plane`) against a terminal of the kit's own - frames plain and changed, a wide character's row and a link's, new styles till they are let go, a curtain, a resize, another profile -, 490 states; the robot's wear in its loop's own process (`worn.Here`); its garments as worn (`cloth_worn.Worn`) on a garment of the kit's own - hung anew after a still, a gap, time gone back or a tear, stepped on else; the FuSta server's disarm latch (`FuStaServer`) on a FuSa bridge told its seconds, 52 states - a pass that tells STO leaves the body attached told to disarm, once; a client of the robot's telemetry (`introspect`'s `c`) on a scope and a socket of the kit's own, 27 states - a gate armed only for a client keyed and not ended, no snapshot laid while it takes none of its frames; a console's keys held (`console_reads.Reads`) on a keyboard of the kit's own, 96 states - what is told held is what the keyboard holds, and nothing with its window left; a view's keys typed and pasted (`console.Keys`), a marker cut in two reads - pasted text is never read as keys, a paste ends at its end or a gap on; the helicopter's law beside its scalar twin (`helicopter.Core`), a pass of each kind its routine asks at each of six flight states, 14 states, and its routine flown 40 s: the two within 6e-13 at every pass; the page's vision scanner (`VisionScanner`) on a worker's own state, frame after frame, 30 states - a state asked again or with its kept scans let go is told the same, a still scene the same a frame on, nothing known forgotten while the scene is as it was, a scene laid anew told as a scanner new to it tells it; a compiled part (`bodied.Compiled`) on a three-line law, the store's answer and the clock the kit's own, 20 states - each call's result and state numpy's own bit for bit whether its C is held or not, its C held only once a build of it ended, no trace or hold begun paced with no spread on, and a part that said why it stays numpy stays so: called on a constant it was not traced on, a part lets its C go for good, by its design.

## What they have in common

Every one was two values for one thing. The way out was the same each time:

1. One value holds the state, and one function changes it (`enter`, `Brake`,
   `phases.entered`).
2. What follows from the state is worked out, never kept (`verified()`).
3. A phase says what has to be true for it to begin. Nothing says what comes
   next.
4. What a state owns goes with it: a `go` with the seal, a sensor's values with
   its supply.
5. Each phase has a longest time and a way out at the end of it.

## What holds it

| | |
| --- | --- |
| Moves | `defmove.checked` as a table is laid; `tests/onward_kit.py` |
| A function's branches | `tools/dev/moves.py`: one move of a state is a latch, a commit that lays a second is stopped |
| Errands | `tests/phases_kit.py`: each phase a body, a time and an end; a thing lost is sought |
| Brake | `tests/braking_kit.py`; `tests/steady_kit.py`: a walk a little fast turns straight |
| Steering, ways | `tests/way_begun_kit.py`: 58 752 turns ended, 288 ways begun by a bed; `tests/steady_kit.py` |
| A walk's first step | `tests/steady_kit.py`: as long from seven stands within half a degree |
| A sole in its step, a step placed | `tests/walked_soled_kit.py`: 6 places, 2 048 passes; `tests/walked_placing_kit.py`: 6 places, 256 |
| Falls | `machine.world.referee` |
| Bootloader | `tests/walked_boot_kit.py`: 2 570 states, 30 840 ops; its stand-in 474 |
| Board | `tests/walked_board_kit.py`: 756 states, 21 924 words, and 184 as a joint's servo; `tests/walked_wire_kit.py`: 60 000 ops at random |
| Stand-in | `tests/walked_twins_kit.py`: refused what the board is, standing as it does, 68 states |
| Rig | `tests/walked_rig_kit.py`: 11 states, 110 words |
| Records' reader, page's writer, broker's drain | `tests/walked_reader_kit.py`, `tests/walked_writer_kit.py`, `tests/walked_stream_kit.py`: 9, 5 and 10 states; the broker's count of who uses its port, `tests/walked_clients_kit.py` |
| A process beside the loop | `tests/walked_aside_kit.py`: 4 states; the camera's, the vision's and the wear's stand on it |
| Any object in two flags or more | `tools/dev/machines.py`: a new one is refused at the commit unless it is walked |
| Motion sensor | `tests/native_imu_kit.py`: held at seven points of its restart |
| Live machine | `tests/walked_live_kit.py`: 16 states, 112 words; `tests/controller_machine_kit.py`: silent twice, stopped as it runs |
| Relay | `tests/depends_commit_kit.py`; `tests/depends_warned_kit.py`: a red end told |
| Compiled parts | `tests/test_borne.py`: none of the law's gives its C up |

Read and found sound: the thermal identification, the torque-off chain, the
angle sensor's loop. The drive's modes and the recorder's tasks were read once
and called sound here; walked, neither was.

## What is not held yet

- None of the host's objects that stand in two flags or more waits to be walked
  (`tools/dev/machines_rows.py`): the ones found wrong are in the tables above.
- Flags one object sets on another, a module's globals and the C outside
  `board/`, `drive/`, `ctrl/` and `boot/` are not counted.
- Nor are the places the robot's law keeps in its arrays. A sole's in its step
  and a placed step's are one value each, walked; how far each is on it, its
  lead and its tread are shares beside them.
- The walks run the board's own C on this host. No bench has seen the changes.
