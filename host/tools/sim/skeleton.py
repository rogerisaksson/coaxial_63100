"""A take's skeleton weighed as the robot is: its centre of mass (`stunts.modes`)."""
from coaxial.model.blocks import numpy as np  # behind the OpenBLAS cap
from machine import blas
from machine.body import figure
from tools.sim import fbx

#: Each of the robot's segments' bone, its share of the robot's weight (`figure.SEGMENTS`, de Leva's for a
#: woman) and where its centre lies: this far along the bone to the next joint's, or at the
#: joint itself with none below it.
CHAIN = {'torso': 'neck', 'neck': 'head', 'upper_arm': 'forearm', 'forearm': 'hand', 'hand': 'fingers',
         'thigh': 'shank', 'shank': 'foot', 'foot': 'toes'}


def _centres():
    by = {seg[0]: seg for seg in figure.SEGMENTS}
    out = []
    for name, _above, _joints, _offset, _z, share, com, _size in figure.SEGMENTS:
        side, _bar, rest = name.partition('_')
        below = CHAIN.get(rest if side in ('left', 'right') else name)
        child = by.get((side + '_' + below) if below and side in ('left', 'right') else below) if below else None
        along = np.array(child[3], float) if child else None
        f = float(blas.mm(np.array(com), along) / blas.mm(along, along)) if along is not None else 0.0
        out.append((fbx.bone(name), fbx.bone(child[0]) if child else None, share, f))
    return tuple(out)


CENTRES = _centres()


def com(joints):
    """A skeleton's centre of mass, (n, 3), by the robot's segments' shares laid on its bones (CENTRES);
    a bone the take lacks weighs nothing."""
    total, mass = 0.0, 0.0
    for bone, child, share, f in CENTRES:
        if bone not in joints:
            continue
        at = joints[bone]
        if child in joints:
            at = at + f * (joints[child] - at)
        total, mass = total + share, mass + share * at
    return mass / total
