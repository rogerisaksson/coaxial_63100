"""What a craft's figures have to spend, and what comes of a figure it has not the pull for.

    stands, holds = budget.weighed(stands, share, figure, holds, SPARES_M, dt)     # each pass, before the card is asked (`aerobatics.fly`)
    row = budget.raised(row, stands.up)                                             # ... and its row flown so much higher

`share` is the pull its board and its pack leave it now of what its figures are drawn on. Whole, they are flown as drawn, blades on the deck. Short of it
the craft flies on with more air under it, the shorter the more. Under SHORT a figure is broken off and the craft caught the right way up (`short`), where it
stands till READY of its pull is back - a hover takes a fifth of the amps, and its board cools; stood PATIENCE_S so, it is brought down (`spent`).
"""
from typing import NamedTuple

from machine.aircraft import aerobatics

#: The share of its pull a craft flies its figures as drawn on, at the least; the one a figure is broken off under, and the one it has back before the next is
#: begun; how long it stands for that, s.
FROM, SHORT, READY, PATIENCE_S = 0.96, 0.55, 0.90, 12.0
#: The stages of a show that are no figure: what they take is planned by the pull there is, or it stands on its pad.
PLAIN = frozenset(('idle', 'wait', 'spool', 'lift', 'burn', 'hold', 'descend', 'land'))
#: How fast it comes down from more air under it, and goes up to it, m/s; how much of that lifts its blades' tips off the ground they skim, m.
DOWN_M_S, UP_M_S, OFF_M = 1.5, 5.0, 0.25


class Stands(NamedTuple):

    """How a flight stands to what it has: how much higher than drawn it flies, m, and how long it has stood without the pull for its next figure, s."""

    up: float = 0.0
    waited: float = 0.0


def weighed(was, share, figure, holds, most_m, dt):
    """(how the flight stands `dt` s after `was`, what the card is told holds): `share` of its pull there, the row it is on a `figure` of its show or none,
    `holds` what holds else, `most_m` the air more that all of its pull gone is worth, m."""
    held, there = 'held' in holds, share >= READY or not figure
    to = most_m * max(0.0, FROM - share) * float(figure)
    stands = Stands(was.up + max(-DOWN_M_S * dt, min(UP_M_S * dt, to - was.up)), (was.waited + dt) * float(held and not there))
    told = [word for word in holds if word != 'held' or there]
    return stands, told + ['short'] * int(figure and share < SHORT) + ['spent'] * int(stands.waited > PATIENCE_S)


def raised(row, up):
    """The card's `row` flown `up` m higher, a height over the floor - one let fall under it, or out of reach, is its own -, its tips off the ground: told to
    skim that still, a ring on its back stayed down on it whatever its height."""
    there = float(aerobatics.PRESSED['height'] < row['height'] < aerobatics.TOP_M)
    return dict(row, height=row['height'] + up * there, skim=row.get('skim', 0.0) * max(0.0, 1.0 - up / OFF_M))
