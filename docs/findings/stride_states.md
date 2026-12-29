# Findings: the stride's states

The robot's stride keeps where each sole stands in the law's arrays: the stance
it asks (`modal.STANCE`), the swing its rhythm has off (`modal.SWINGS`), where
that swing's share counts from (`modal.BEGUN`), its lead and its tread. Each is
laid anew every pass by a function of its own, from that pass's loads and
heights. No test walks them: `tools/dev/machines.py` reads an object's flags,
not an array's places. This page tells where those flags and the world part,
and what was tried on it.

## How it is counted

`python -X utf8 host/tools/sim/landed.py stairs` runs a scenario and reads
each pass the stance the law asks and what bears each sole in MuJoCo's own
contacts: from below, a floor, or from the side, a face - a riser, an edge. A
landing is a stance asked from 0 to 1; `--rows` tells each one no floor bore.

## What it counts

Main, wobble 0, a run a scene:

| | landings | on a floor | on a face | on neither | let and back | touch and go | pushed aloft |
|---|---|---|---|---|---|---|---|
| the 20 level scenes the suite holds | 421 | 376 | 0 | 45 | 97 | 80 | 0 |
| the flight told | 30 | 22 | 3 | 5 | 6 | 8 | 7 |

- **A landed sole is let go with no lift.** Where the robot walks fast a sole's
  stance is asked off and on again within 0.15 s where it stands: 97 times in
  421 landings, none or one on the slick floors and walking back. The stance
  follows the load of the pass (`leap.standing`). Read on the play's walk: at a
  stance's end the load crosses 16.2 N with the sole 2 to 4 mm over the floor
  the law runs under it, and the flag turns three or four times in 12 ms.
- **A push is taken for a landing.** On the flight three landings a run have
  no floor under the sole: a riser's face or a nosing pushes its toes 24 to 96
  N, and the law's load sums what a sole's contacts push whatever way they
  point. A sole in the air is pushed by a face seven times a run.

## What was tried

Each over 31 climbs - 13 wobbles of the flight told, 12 stops on it, 6 starts
by sight - on the tree before the told floor was laid from the ankles, whose
own count was 9, 9 and 6:

| | told | stops | sight |
|---|---|---|---|
| a swing let on a riser at a time, a held sole damped against the floor | 13 | 6 | 3 |
| the same, the limb's rhythm held while its swing is held | 10 | 2 | 2 |
| the limb's rhythm held so, alone | 7 | 2 | 5 |
| a sole that stood kept standing within 1 cm of the floor, alone | 13 | 6 | 1 |
| a sole that stood kept standing while it bears 5.4 N, alone | 10 | 7 | 3 |
| the same, with the first row's | 13 | 6 | 4 |

- No set beats that tree's sum. What makes the walked flight whole costs the
  stops and the climb by sight.
- A rhythm that waits fells the climb wherever it bites: the body goes on at
  its governed pace whatever the swing does.
- Under the first row's set two falls by sight follow a sole that landed and
  was let go 20 to 60 ms later with no lift. Let go so, the sole swings on a
  clock that is out: its height's ask is its landing less the reach down, 4
  cm, it waits before the next riser 0.44 s at that height, and the pelvis
  goes 0.49 to 0.87 m/s meanwhile.
- A stance kept within 1 cm ends the flicker, 171 to 29 over 26 runs of that
  tree, and loses the hole, both slick floors and both slopes: a sole kept
  standing over a floor that does not bear it. Kept while it bears 5.4 N the
  flicker stays, 171 to 140: most of it dips under that load.
- "Held before a riser" is not read off a sole's aim. The aim is drawn to the
  sole's own place through every landing's descent on a told floor
  (`landings.guarded`: the landing's own tread is the highest on its way). The
  sign is the first riser up between the sole and its landing, not yet
  cleared.

## What is left

The flight told is walked 13 of 13 on main now. What the stops on it and the
climb by sight wanted, a step up from rest, is no stride's: the law places it,
one value for where it stands ([a step placed from rest](step_up.md)). The
stride's own flags are as they were: a landed sole let go with no lift, and a
riser's push taken for a landing.
