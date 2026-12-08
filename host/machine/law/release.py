"""Each joint's clamp's share of the robot's drives, as what bears the robot needs it.

    hang = release.passengers(g, ask)                                    # each hung leg's share its law mutes
    release.released(g['release'], w, a, distal, side, hang)             # the shares, in place (compiled, `motion`)

A joint none of what bears the robot needs keeps the suite's passive cone of its clamp (RELEASED); a let-go leg's
its whole; a hung one's knee and ankle (DISTAL) - a passenger's, the seat bearing the robot - muted as far as it
hangs.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.body import figure
from machine.law import modal
from machine.moves import cascade
from machine.senses import borne

#: A joint none of what bears the robot needs, of its clamp: the suite's passive cone (-32 dB). The robot's
#: ankles and knees are its soles' (`ortho.MANIFOLDS`), the rest of its let go as it lies (dorsal) or on its
#: side (trochanter): lying back on the bed, its law held to its soles, its legs swung 483 deg/s.
RELEASED = libm.power(10.0, -32.0 / 20.0)
DISTAL = ('knee', 'ankle', 'ankle_roll')
#: Each side's knee among the robot's joints: a program that drives it drives a leg its law does not mute.
KNEES = (figure.JOINTS.index('left_knee'), figure.JOINTS.index('right_knee'))


_NO_HANG = np.zeros(2)
_NO_HANG.setflags(write=False)


def passengers(g, ask):
    """Each hung leg's share (2,) its distal drives are muted by (`released`): a passenger's only while the robot
    is parked on its seat, nothing told to slide it there, its soles told nothing (`cascade.nothing`), no program
    driving the knee (`played`'s own joints), and the seat alone holds the robot's centre of mass with the
    kernel's residual-cone margin (`cascade.MARGIN_NM`). On a bed's edge during a side lie, the seat alone does
    not hold the robot's centre of mass and its legs remain active as counterweights; parked deep on a chair,
    the seat holds it with wide margin and the hanging shanks ride mute."""
    h = ask['hang']
    if not (float(h[0]) or float(h[1])):
        return _NO_HANG
    sl = ask['slide']
    if float(sl[0]) or float(sl[1]) or float(sl[2]):
        return _NO_HANG
    hang = np.asarray(h, float)
    nothing = float(cascade.nothing(g['told']))
    if nothing <= 0.0:
        return np.zeros(2)
    mine = (g.get('played') or {}).get('mine', ())
    free = np.array([float(KNEES[0] not in mine), float(KNEES[1] not in mine)])
    if not free.any():
        return np.zeros(2)
    s = g.get('s') or {}
    seat = [c for c in s.get('contacts', ()) if c['patch'] < borne.CARPAL]
    if not seat:
        return np.zeros(2)
    pts = np.array([c['p'][[0, 2]] for c in seat], float)
    room = np.array([c['room'] for c in seat], float)
    com = np.asarray(s['com'], float)[[0, 2]]
    margin = float(cascade.reached(com, pts, room, np.ones((1, len(seat)))).min())
    held = float(cascade.smooth((float(g['fr'][modal.WEIGHT]) * margin - cascade.MARGIN_NM) / cascade.MARGIN_NM))
    return hang * nothing * held * free


def released(release, w, a, distal, side, hang):
    """`release` (in place), each joint's clamp's share: whole as far as what bears the robot needs it - a `distal`
    joint the robot's soles' (`w`, what bears it weighed), the rest also as it lies neither back nor
    on its side -, a let-go leg's (`a`'s, by its `side`) kept whole, but a hung one's parked on its seat (`hang`,
    `passengers`) distal joints muted as far as it hangs: its knee and ankle ride as passengers, their drives
    none - asked passive yet driven, the robot's hung legs swung and pressed its toes on the floor -; numpy's
    alone, so compiled (`motion`'s `g['released']`)."""
    kept = np.maximum(w[0], a[modal.LET_GO][side])
    release[:] = (1.0 - (1.0 - RELEASED) * (1.0 - (distal * kept + (1.0 - distal) * np.maximum(1.0 - w[2] - w[3], kept)))
                  ) * (1.0 - distal * hang[side])
