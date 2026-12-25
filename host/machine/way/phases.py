"""A phase of the robot's errand: what ends it, what its body does, how long it lasts at most.

    phases.Phase(rows, meanwhile, body, most_s, late)          # a phase as its table states it, none of the five left out
    phases.entered(table, g, gym, er, heard, heard_say)        # its first pass: its clock begun, the robot's body told
    phases.taken(table, c, er, now)                            # (the phase next, what is said), its clock run out: `late`

The body is told here alone, by what the table says of the phase the errand is in, however the errand came to it: a row
that says where to go and forgets to stop the robot cannot be written. Told by each row's word, a stop said as the robot
trod onto its dock was not heard, and the robot trod against the loft for good (findings/spots.md).
"""
import enum
from typing import Any, Callable, NamedTuple

from machine.process import braking
from machine.way.steer import tell
from machine.way.tour import STOP
from machine.way.words import given_up

#: A row's test (its pass's context, its errand), and its word (g, gym, errand, context, heard, heard_say).
Test = Callable[[Any, dict[str, Any]], Any]
Word = Callable[..., Any]

#: How long a phase may last, s, by what ends it: its planner's answer; the robot stood still; a tread's point come to; a
#: way walked or looked round for; the robot come to rest on a thing, or up off one. Over twice the longest measured of
#: each: 7.0 s to stand still after a stop, 4.7 s for a tread, 12.9 s for a way through the lodge.
ASKED_S, STOOD_S, TROD_S, WENT_S, RESTED_S = 10.0, 16.0, 10.0, 60.0, 60.0
#: How long an errand may last, s, whatever its phases: a round of them that each end is ended too.
MOST_S = 240.0
#: How often an errand's phase may change within FLIPS_S s: a round of phases, none lasting, each begins its clock anew. A
#: way asked, told and stood at the end of is four changes in a pass each.
FLIPS, FLIPS_S = 8, 1.0


class Body(enum.Enum):

    """What the robot's body does through a phase: treads onto a point told it, stands, goes as its word steers it each
    pass, or what it did before."""

    TREADS, STANDS, GOES, KEEPS = range(4)


class Phase(NamedTuple):

    """A phase: its `rows` (test, the phase next, what is said) in order, the first true taken; what is said `meanwhile`;
    what the robot's `body` does; how long it lasts at `most_s`; and the phase and the word it ends by then, `late`."""

    rows: tuple[tuple[Test, str, Word], ...]
    meanwhile: Word
    body: Body
    most_s: float
    late: tuple[str, Word]


def entered(table: dict[str, Phase], g, gym, er: dict[str, Any], heard_fn, heard_say_fn) -> None:
    """The first pass of errand `er`'s phase: its clock begun and the robot's body told what it does in it, to stand too
    where it trod and is not to; nothing on the phase's later passes."""
    phase, was = er['phase'], er.get('clock')
    if was is not None and was[0] == phase:
        return
    er['clock'] = (phase, g['t'])
    er.setdefault('begun', g['t'])
    er['changes'] = [at for at in er.get('changes', ()) if g['t'] - at < FLIPS_S] + [g['t']]
    body = table[phase].body
    if body is Body.TREADS:
        # on no twist: out of a turn its spin, its brake and the stand said after it are let go
        g['_steer_spin'] = g['_steer_arc'] = g['_twist_active'] = False
        g['_twist_stop_until'], g[braking.KEY] = 0.0, braking.NONE
        g['asked'] = g['governed'] = g['twist'] = STOP
        heard_say_fn(g, gym, next(e for e in gym if e[0] == 'place'))
    elif body is Body.STANDS or was is not None and table[was[0]].body is Body.TREADS:
        tell(g, gym, heard_fn, {'twist': STOP})


def taken(table: dict[str, Phase], c, er: dict[str, Any], now: float) -> tuple[str, Word]:
    """(the phase next, what is said) this pass at `now`: the first true row's of errand `er`'s phase, its `late` one's
    once its time is out, else the phase it is in and its `meanwhile`; the errand itself longer than MOST_S, or its phase
    changed FLIPS times in FLIPS_S, given up."""
    row = table[er['phase']]
    if len(er.get('changes', ())) > FLIPS:
        return er['phase'], given_up
    for on, nxt, say in row.rows:
        if on(c, er):
            return nxt, say
    if now - er['begun'] > MOST_S:
        return er['phase'], given_up
    return row.late if now - er['clock'][1] > row.most_s else (er['phase'], row.meanwhile)
