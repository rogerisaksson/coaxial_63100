# Findings: the phase that takes the robot as it is

A move of the robot's (`defmove`: into and out of a bed, up onto a chair and
down, down onto the floor, sat up, up off it) is a state machine: its phases are
the states, what the robot senses ends them. This page says how the next phase
is chosen, and why not as before (`machine.moves.phases`, `sensed.onward`,
wbc_sensed.c).

## Before

Each phase named the one after it (`:next`), the one a stroke went back to
(`:again`), the one the robot fell back to (`:falls`), the one it went to from
its front (`:turns`), and numbers of the move's said when. Nothing asked whether
the robot was as the next phase had to have it. Faults that came of it, each
found by a run and not by reading:

| The robot | was told | and |
|---|---|---|
| across the bed, its feet past the edge | to sit up on them | slid off, 45 of 47 |
| at the bed's end, its feet hung in the air | the same | slid off, from 0.07 m aside on |
| leant to its front, an arm behind it | that arm over its head | caught it, 16.5 s to stand in the median |
| on its front, still rocking | to press itself up | rolled off its hands |
| on its side, stopped | to turn over, anew | lay there, 8 tries in 40 s |
| leant back at the bed's edge | to wait till it sat | waited for good |
| sat 0.18 m short of the edge | to lean till its feet bore it | leant for good |

Each had been put right by one more field and one more number.

## The rule

- A phase says how the robot has to lie for it to begin (`:from`) and to go on
  (`:while`): at most 4 and 2 spans of the robot's senses, of how short of where
  it goes the robot is, and of its parts' angles.
- Over, or no longer kept, it gives way to the first phase after it that takes
  the robot as it is, else to the nearest before.
- A phase that begins `:at-once` is gone to as soon as it takes the robot.
- The first phase asks nothing, so one always takes it. Done is done.

One rule stands for seven fields and nine numbers. A stroke still due, a robot
fallen back, one laid down halfway and one already past a phase are the same
case.

## A table is proved before it is played

`defmove.checked` walks a table as it is laid. From each phase's goals it works
out the span each joint may be left in, and which phases may take the robot from
there. Refused, each with the phases' names:

- a first phase that asks something: nothing might take the robot;
- a phase that asks nothing as it begins though another may break off into it;
- a phase nothing leads to;
- one that begins at once and may find nothing after it: from 27 deg to its
  front the robot went to and fro between two phases, a pass each;
- a round that no sense ends.

Four of the first draft's tables were refused, each for a fault a run then
showed. What each phase asks was not guessed: it was laid from how the robot lay
as each began in 125 rises that went well.

## Measured

| | before | now |
|---|---|---|
| Up off the floor, leant to its front, 24 | 16.5 s in the median | 8.7 s, all up |
| .. from lies at random, 48 and 60 not seen before | | 48, and 59 |
| .. among the lodge's things, 100 | 98 up, 1 fell | 99 up, 1 fell |
| Out of bed, 0.10 m aside to 0.13 the other way, 59 | failed past 0.07 | 59 up, 14 s at most |
| The bed's, the chair's and the floor's moves from their stands | | bit for bit as before |

The one of 60 has a hip folded 234 deg, its thigh through its trunk: the robot's
hips have no stops in its text. Past 0.10 m aside of the bed's middle 3 of 4
rises still fail.

The C is the python's, each phase come to on its spans' edges too, 56 000
passes.
