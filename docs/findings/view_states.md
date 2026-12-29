# Findings: the terminal's views and keys kept in flags

Three of the terminal's things, and the robot's loop where it hears the keys,
kept where they stood in flags read through a dict's `get`. The count of flags
did not see those; it does now (states.md, `tools/dev/machines.py`). Each was
told every word in every state (`tests/walked_kit.py`): three did wrong, one is
sound.

## What was found

| Machine | State kept in | What it did wrong |
| --- | --- | --- |
| The rotor's demo (`rotor/motions`) | a flag its burst set, whether its loop had run, its cycle's stage | the board off amid a burst and on again 20 s later, the burst's 80 A were written at once; through a burst, and with the demo off, the loop kept the current it had held and went on from it |
| The front page's stand (`terminal/stand`) | whether a warming was at it, a count of its closes, and the flags of what was up | a page picked while the warming drew the quad had the 16x raster put up after its release, and held while the page ran; a stand closed under its warming kept the next menu's warming out, and that menu was never warmed |
| The robot's page's keys (`humanoid_keys`) | F's choice open, R's recording on | nothing: sound in 18 states |
| The keys as the robot hears them (`worker_heard`) | the key held, whether it waits, whether a twist is active, the twist asked, governed and its own | a key pressed while the robot still felt what it had walked into was held by nobody: nothing went by it and nothing told it again |

## The rotor's demo

What drives the shaft is one value (`motions.driven`): nothing, a burst, a
burst the board cut, the demo. A burst the board goes off amid is over: the
board on again, the demo drives, not the burst. Whenever the demo does not
drive, the cycle's stage and its loop are let go.

Walked (`walked_rotor_kit.py`): a frame, a burst, the board off and on, the
demo on and off, a stage's end, a lost estimate - 40 states, 320 words. No
burst's current is written but by a burst or as it ends. With the old flag
put back the walk tells the fault.

## The front page's stand

The stand's solids are warmed on a thread: the board first, then, the board
left alone 10 s, the robot and the quad on a 16x raster. A menu's end waits
0.15 s for that thread; a board's first drawing takes 2 s. So a warming
outlives its menu, and what it did then was wrong in three ways:

- A page picked while the warming drew the quad: no look at the stop came
  after the last act, the raster was put up after the page's release and held
  on the card while the page ran.
- A stand closed under its warming: the flag that a warming was at it stayed
  up, the next menu's warming was refused, and the old one's work was closed
  as stale. That menu was never warmed: no board on its front page.
- The closed stand's warming went on to make a crew and a raster for nothing.

Now the warming at the stage is one claim (`STAGE['by']`). A close or a page's
release takes the stage from its warming: what that warming makes after is
closed, not put up, and at its next look the warming ends. A warming whose
menu was left gives the stage up as it sees the stop, in one step: the next
menu's warming is never refused by one on its way out.

Walked (`walked_stand_kit.py`) on threads the kit parks in each drawing and in
the wait alone, on a card that counts what is made and closed: a menu opened
and left, a page entered, the stand closed, a warming gone on, broken or run
out. With a stop 233 states and 1 864 words, with none - a front page drawn so
many frames - 205 and 1 640. Nothing made on the card is lost or closed twice,
a closed stand has nothing up, no raster is up while a page runs, and a menu
that is up is warmed. On the flags as they were the same walk told the three
faults in 50 states.

## The keys as the robot hears them

The page sends the keys' twist as it changes, once. The robot's cocoon may
refuse it, and what the robot has just felt may (`touch.against`). A twist the
cocoon refused waited, and was told again as the robot stood; one the touch
refused did not. One function tells a key now (`worker_heard.key_told`): it
waits wherever the robot took nothing of it.

Walked (`walked_decoder_kit.py`) on the robot's own loop in the lodge, each
state kept and laid back by the loop's checkpoint (26 ms and 16 ms, the same
bits three times of three): four keys held and let go, a stand, a walk and a hop
said, a chair told, a scene laid, time - 61 states, 671 words. A key held is
gone by or waits, an errand's robot holds none, and a scene laid leaves nothing
of what was told. From each of 37 states met first the keys let go led back to
a robot standing with no flag left. A bump has a walk of its own, 9 states,
which tells the old rule's fault.

On a flight the steps placed from rest keep the twist till they are over
(`way.flight`), a second place that held the key: a stand said amid a climb let
the key go and left the steps' own, and the robot climbed 0.45 m on and walked
off at the top. One function lets go of both (`worker_heard._key_gone`): the
step under way is closed and the robot stands. The flight has its walk too.

The bump's walk told nothing at first: the touch cut the wrong way
(scenarios.md).

## The robot's page's keys

F opens a choice; a digit, Esc, a click, another key or the window's end shuts
it. R begins and ends a recording, and the robot's loop is told of each. Walked
(`walked_choice_kit.py`): 18 states, 144 words, sound. With the frame's lapse
or the page's mode taken out, the walk tells it.
