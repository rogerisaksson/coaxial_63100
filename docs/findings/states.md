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
  where its states can be counted. The bootloader has 2 048.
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
| The robot's way | begun in a thing's margin, any line counted as free | walked over the bed's corner; 2.56 m through a bed in the test |
| The robot's tread | on until its point was reached | told to stop, it trod on |
| The robot's walk as it begins | whether a sole stood ahead of its capture point, a stand's within a hair of it | pushed off at once or 0.12 s late by 0.1 deg of its heading, its first step 7 or 3.5 cm: the same walk crossed a hole in the floor from 34 of 48 stands, from all of them with neither asked (scenarios.md) |
| The robot fallen | any touch but its soles | fallen as its hand brushed the stairs, standing |
| The robot settled | a reading kept over a reset | settled before it had stood |
| The bootloader | a state and a flag, `verified` | six ways, below |
| A machine run live by whoever writes to it | `status`, and a flag that its failsafe had been played | silent a second time, it held its last setpoints for good, its knees at 30 deg; stopped then, its failsafe was passed by |
| The relay of the tests | what a suite is booked for, held from the suite's own jobs too | the errands' suite waited 18 minutes for memory it held itself |
| A suite of the relay's | its tally, and its process's exit code | every check passed and its process broken as it ended, the run was red and named no suite |
| A compiled part of the robot's law | the points it was traced on, `why` it stays numpy's | one more point bore the robot, and its legs' leave (`cascade.leave`) ran in numpy for good: 5 of 12 of what the robot does, 72 us a pass for 30 |
| The board's motor stage | its outputs, which a break clears, and the duty and the lease it was given, which stayed | armed again after a break it drove its old duty unasked; its lease ran on past it |
| The board's motion sensor | `ready` once its bus was up, its reset still on | held within 0.1 s of its supply it stayed silent for good, and told its last values as the robot's now |

The bootloader's six, each found by the walk with the ops that lead there:

| Told | the node |
| --- | --- |
| a `verify` that says no, sealed | stayed sealed: `go` ran an image that had just failed |
| the same, verified | stood verified and refused the seal |
| a `verify` that says yes, sealed | was taken back, and refused `go` |
| a `record` after the seal | stood sealed over a record its flash had not |
| `assign` after the seal | took a seal with no image offered |
| `erase` within 20 ms of `go` | jumped into the memory it was clearing |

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
| Errands | `tests/phases_kit.py`: each phase a body, a time and an end; a thing lost is sought |
| Brake | `tests/braking_kit.py`; `tests/steady_kit.py`: a walk a little fast turns straight |
| Steering, ways | `tests/way_begun_kit.py`: 58 752 turns ended, 288 ways begun by a bed; `tests/steady_kit.py` |
| A walk's first step | `tests/steady_kit.py`: as long from seven stands within half a degree |
| Falls | `machine.world.referee` |
| Bootloader | `tests/boot_states_kit.py`: 2 048 states, 24 588 ops |
| Motor stage | `tests/stage_rest_kit.py`: at rest however it went off |
| Motion sensor | `tests/native_imu_kit.py`: held at seven points of its restart |
| Live machine | `tests/controller_machine_kit.py`: silent twice, stopped as it runs |
| Relay | `tests/depends_commit_kit.py`; `tests/depends_warned_kit.py`: a red end told |
| Compiled parts | `tests/test_borne.py`: none of the law's gives its C up |

Read and found sound: the drive's modes, the thermal identification, the
recorder's tasks, the torque-off chain, the angle sensor's loop.
