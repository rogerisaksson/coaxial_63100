"""The elbow's hose over its joint and its two outlets: bowed one way through the whole travel.

    span = elbow_hosed.span()                                    # the hose as `hung` takes it
    span, still, turning, marks, pad = elbow_hosed.fitted()      # its outlets' triangles, the guard's marks, its holder's pad

The stator's outlet is a T-cross on the hose's holder on the guard's ring (`covered.across`), the trunk into its other arm out of the stator's
saddle's back end (`tees.fed`); the rotor's a pipe out of its own saddle's back end under the stack. They stand and lean so that the hose has one
lie alone the whole travel through (`BOWED_DEG`), sought by an elastica clamped in both for the least bend.
"""
import functools
import math

from tools.render import covered as cv
from tools.render import elbow_mount as em
from tools.render import tees

#: As `tees.BOWED_DEG`, the elbow's: bowed the other way, its cross stands up along the upper arm. Behind the arm, 56 mm off the hinge, it went
#: into the back's plates from 44 deg of the waist's turn on, the arms hanging; here it clears them by 8 mm at the turn's end, 20 mm behind.
BOWED_DEG = -60.0, -5.0, 44.0


def span():
    """The elbow's hose's span in the elbow's frame, the arm straight (`hung`); the board's guard and the two bands as cylinders CLEAR_M grown;
    its travel from the drive's own end to the elbow's stop."""
    return fitted()[0]


def outlet():
    """([(tri, colour)], its fitting's end, the way its hose leaves it): the rotor's pipe out of its saddle's back end, the arm straight."""
    lay = em.laid()
    reach, face, spot = lay[7][1], lay[11][0], (-(lay[12] + em.ROTOR_AIR + em.ROTOR_M / 2.0), 0.0)
    way = tees.leant(spot, BOWED_DEG[2])
    return *tees.pipe((-reach, *spot), way, -reach - face + tees.STUB_M), way


@functools.lru_cache(maxsize=None)
def fitted():
    """(the hose's span, the stator's pipes' triangles, the rotor's, the guard's marks [(kind, (y, z) shares of its bore)], the holder's pad
    (y, z))."""
    from machine.body import drives
    lay = em.laid()
    g1, reach, (back, x1, band), cover, guard, over, (first, rotor) = lay[1][1], lay[7][1], lay[9], lay[10], lay[11], lay[12], lay[13]
    travel = drives.TRAVEL['elbow'][0], em.stop()
    pipe_s, fit_s, toward = outlet()
    pad, marks = cv.across(math.pi + math.radians(BOWED_DEG[0]), travel, cover[2], cover[3])
    aim = tees.leant(pad, BOWED_DEG[1])
    pipe_t, fit_t, _line = tees.fed((guard[0], *pad), aim, (-reach, over + 0.5 * (em.ARM_SADDLE_M + em.ARM_SEAT_M), 0.0))
    drums = [('still', guard[0], guard[1], guard[2]), ('still', back, x1, band), ('turning', first, g1, rotor)]
    span_ = {'name': 'elbow', 'kind': 'bus', 'travel': travel,
             'from': ('still', tuple(fit_t), (0.0, *aim)), 'to': ('turning', tuple(fit_s), (0.0, *toward)),
             'solids': [(side, (0.5 * (a + b), 0.0, 0.0), (1.0, 0.0, 0.0), r + em.CLEAR_M, 0.5 * (b - a)) for side, a, b, r in drums]}
    return span_, pipe_t, pipe_s, marks, pad
