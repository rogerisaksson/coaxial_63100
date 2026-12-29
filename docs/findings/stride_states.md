# Findings: the stride's states

Where each sole is in its step is one value (`machine.law.soled`): it stands,
leaves, swings, lands, reaches or is raised. The rhythm moves it (`turned`),
then the floor does (`stepped`). What the law asks follows from the place and is
kept nowhere. Two flags said it before, "stands" and "off", each laid anew every
pass from that pass's loads and heights by functions of their own.

## What it changed

Nothing the robot does. The one value gives the asks the flags gave, to the bit,
on 130 486 passes recorded of them: 25 walks, stops, slopes and flights, two
leaps, a bed, a chair sat on and risen from. What it gave is a name for each
place, and with it:

- The machine is walked whole: 2 048 passes in each of six places
  (`tests/walked_soled_kit.py`), and is sound: a sole leaves only as its turn
  comes, none holds the robot in the air, one in the air swings as its turn
  comes or the other comes down.
- Two places the flags had one word for are told apart. "Stands and off" is a
  sole that leaves, behind the robot, or one that has just landed, ahead of it.
- The other's landing says a sole may leave by a number of its own (`COMES_U`),
  no more by how a sole is lowered (`FALL_U`).

## What was taken for a fault

- **A landed sole let go with no lift**, 151 times over 25 scenes. 108 of them
  come at a stop: the robot stands over one sole, the other bears 4 to 17 N,
  over and under the 16.2 N a sole stands from. This page called it a fault, and
  said it came where the robot walks fast. Both were wrong. Each pass such a
  sole is let go the law asks its pitch and its place; standing, it is a contact
  and is asked neither. The flicker is a light foot's control.
- **The kick as it is let go**, 28.5 m/s^2 in the median. One pass's ask, 3 ms,
  does not reach the body: with the sole asked to rest instead, 4.1, each
  segment's jerk was the same within 5 %, the hands' in one scene 20 % higher.
- **A swing dropped in the air** 20 times, its lead having brought it to its
  end. Kept a swing till the floor bore it, nothing measured changed.

## What was tried on it

Each alone, of 13 starts of the hole and 13 of the flight told:

| | hole | flight | and |
|---|---|---|---|
| a sole that stands or leaves waits 15 ms for its floor | 0 | 11 | |
| one that stands alone waits so | 13 | 13 | a light sole's heel up 10 deg, unsteered; fell before a loose chair, on the keys from 2 of 3 starts; 0.10 s aloft in a hop for 0.18 |
| a sole that lost its floor rests; a swing stays one till the floor | 13 | 13 | the gate red in five suites, each one course of many |
| a sole just landed waits too | 13 | 9 | |
| a leave the other sole's bounce does not take back | 13 | 11 | |
| any landed sole lets the other leave, however early | 13 | 11 | |
| off whole or none, not as far as the drive has come | 7 | 11 of 12 | |
| a swing reaches down from its own end, not from the rhythm's | 1 | 8 | |
| a swing begun before its turn starts from 0, not low | 1 | 11 | |
| a landed sole's knee and its place in the polygon as a standing one's | 13 | 0 | |

- As one sole comes down the other may begin its step, standing or in the air.
  Told a standing one alone, the robot fell after 4 leaps of 8: a sole 0.3 m up
  swung 66 ms late (`tests/soled_kit.py`).
- A riser's push is still taken for a landing three times a climb. A sole's load
  sums what its contacts push, whatever way they point. Counted as the floor's
  push up alone, the flight told stood 8 of 13 and a stop on it 1 of 12, where
  that tree's own were 9 and 9: the climb leans on the push.

## How it is counted

- `python -X utf8 host/tools/sim/landed.py stairs` reads each pass the stance
  the law asks and what bears each sole in MuJoCo's own contacts: a floor, a
  face, neither. `--rows` tells each landing no floor bore.
- A change of the law's form is held to the old law's own recordings: each
  pass's inputs, the state run on by itself. Walks, stops and stairs alone let
  three faults by; a leap, a chair, the keys and a hop showed them.
