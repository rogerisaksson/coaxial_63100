"""What is loose at a craft's hub as its engine is told it: what clicks, what swings and strikes.

    hub = sound.Hub(..., loose=Loose(clicks=0.3, hangs=48.0, strand=Strand(hz=47.6, ..), rings=((880.0, 0.06), (1600.0, 0.06))))
    row = laid(hub.loose)               # sound_places.h's places from SD_L_CLICKS on, WIDE doubles
"""
from typing import NamedTuple


class Strand(NamedTuple):

    """What hangs between two holds at a hub, a lead or a belt's slack run (sound_places.h's SD_N_): how often it swings
    as it stands, `hz` - none, there is none -; what of its pull a newton metre of its hub takes, a share (`slacks`);
    how fast what it hangs in is thrown about by its hub's pull, m/s2 a newton (`thrown`), less what that always has
    (`held`) and what the first hub's torque takes, m/s2 a newton metre (`turned`); the `rooms` it has to either side,
    m; how far its wheel `runs` out of true, m; how its own swing is damped, over a whole turn's (`damps`); how `loud`
    it strikes, Pa a metre off for a metre a second; the `teeth` that go by a turn where it strikes one that runs the
    other way, none: a knock there too; how loud a tooth cracks as it `skips` its wheel, Pa a metre off."""

    hz: float = 0.0
    slacks: float = 0.0
    thrown: float = 0.0
    held: float = 0.0
    turned: float = 0.0
    rooms: tuple = (1.0, 1.0)
    runs: float = 0.0
    damps: float = 1.0
    loud: float = 0.0
    teeth: float = 0.0
    skips: float = 0.0


class Loose(NamedTuple):

    """What is loose at a hub: how hard a blade `clicks` in its grip as its load turns over, a servo `shakes` as it
    steers and a small `screw` in the shell bounces first, Pa a metre off; the N the hub bears as the craft `hangs`; its
    `strand`; what that and the screw strike `rings` at, twice (Hz, one over its Q)."""

    clicks: float = 0.0
    shakes: float = 0.0
    screw: float = 0.0
    hangs: float = 1.0
    strand: Strand = Strand()
    rings: tuple = ((1000.0, 1.0), (1000.0, 1.0))


#: The places it takes.
WIDE = 20


def laid(loose):
    """`loose` as sound_places.h lays it."""
    strand = [v for part in loose.strand for v in (part if isinstance(part, tuple) else (part,))]
    return [loose.clicks, loose.shakes, loose.screw, loose.hangs, *strand, *(v for ring in loose.rings for v in ring)]
