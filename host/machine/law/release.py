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

#: A joint none of what bears the robot needs, of its clamp: the suite's passive cone (-32 dB). The robot's
#: ankles and knees are its soles' (`ortho.MANIFOLDS`), the rest of its let go as it lies (dorsal) or on its
#: side (trochanter): lying back on the bed, its law held to its soles, its legs swung 483 deg/s.
RELEASED = libm.power(10.0, -32.0 / 20.0)
DISTAL = ('knee', 'ankle', 'ankle_roll')
#: Each side's knee among the robot's joints: a program that drives it drives a leg its law does not mute.
KNEES = (figure.JOINTS.index('left_knee'), figure.JOINTS.index('right_knee'))


def passengers(g, ask):
    """Each hung leg's share (2,) its distal drives are muted by (`released`): a passenger's - the robot parked on
    its seat, nothing told to slide it there, its soles told nothing to bear (`cascade.nothing`) and no program
    driving the leg (`played`'s own joints). While its seat slides the robot's legs push with its hands (the
    kernel's slide offloads onto its toes and hands): muted then, its hands alone stuck it 10 cm short of the
    seat's middle. Told to bear or driven by a program - a rise's dismount squaring them onto the robot's feet -,
    a leg sways what bears the robot and its drives are its own."""
    parked = float(not np.any(np.asarray(ask['slide'], float)))
    mine = (g.get('played') or {}).get('mine', ())
    programmed = np.array([float(KNEES[0] in mine), float(KNEES[1] in mine)])
    return np.asarray(ask['hang'], float) * parked * float(cascade.nothing(g['told'])) * (1.0 - programmed)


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
