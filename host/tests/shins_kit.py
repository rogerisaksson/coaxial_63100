"""What of a shin's mechanism stands out through its trouser as the robot strides (test_views_cloth)."""
import numpy as np

#: A trouser leg is read in cells so high up its shin, m, and so wide round it, rad; what counts as out of one, m; how far in over
#: the hem a rod is read from, m, a cuff being held off it, and how far under the knee to.
CELL_M, CELL_RAD, OUT_M, HEM_M, KNEE_M = 0.006, np.radians(6.0), 0.001, 0.015, -0.15


def _round(places, frame):
    """(height, angle, radius) of `places` about the limb whose `frame` (turn, spot) is told."""
    own = (places - frame[1]) @ frame[0]
    return own[:, 1], np.arctan2(own[:, 0], own[:, 2]), np.hypot(own[:, 0], own[:, 2])


def through(body, laid, frames, jeans):
    """The corners of the ankles' rods of the drawn `body` that stand out of its trouser legs over their hems, how many of those read:
    its corners as `laid`, its parts' `frames`, the `jeans` among its corners."""
    names, out, read = [part[0] for part in body.parts], 0, 0
    shins = {side: frames[names.index(side + '_shank')] for side in ('left', 'right')}
    legs = {side: _round(laid[jeans], frame) for side, frame in shins.items()}
    for side, other in (('left', 'right'), ('right', 'left')):
        high, angle, far = legs[side]
        own = (far < 0.13) & (far < legs[other][2]) & (high < KNEE_M)
        hem, cells = float(np.percentile(high[own], 1)), {}
        for key, reach in zip(zip((high[own] // CELL_M).tolist(), (angle[own] // CELL_RAD).tolist()), far[own].tolist()):
            cells[key] = max(cells.get(key, 0.0), reach)
        for number, name in enumerate(names):
            if name.startswith('coaxrod_%s_ankle' % side):
                high, angle, far = _round(laid[slice(*body.spans[number])], shins[side])
                under = (high > hem + HEM_M) & (high < KNEE_M)
                cloth = np.array([cells.get(key, np.inf) for key in zip((high[under] // CELL_M).tolist(), (angle[under] // CELL_RAD).tolist())])
                out, read = out + int((far[under] > cloth + OUT_M).sum()), read + int(under.sum())
    return out, read
