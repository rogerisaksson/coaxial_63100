"""What is cut out of a print once its solids are one: the cables' ways through it, its screws' holes.

    tools = bored.tools('stator clamp')      # [CadQuery solids], mm, the print's drawing's frame: cut from its one solid

A sketch draws a print as solids laid into each other and a hole as a mark on its skin; `softened.whole` fuses them and cuts these from
the one that comes of it. A cable goes down a limb's tube, out of its end into a well in the print it stands in - LEDGE narrower than the
tube, which stands on the ledge - and from there by a channel to the outlet its pipe is bonded in, ROOT_M deep. A hole that lies across the
print's layers has a roof of two flats, a little steeper than 45 degrees.
"""
import math
from typing import Any

from tools.render import socketed as so
from tools.render import tees

#: How deep a pipe's root is bonded in, its play round it, and how much narrower than the pipe the channel behind it is, m.
ROOT_M, PLAY_M, THROUGH_M = 0.008, 0.0001, 0.001
#: How deep a well in a clamp is, m; how far a tool reaches past what it cuts, m.
WELL_M, PAST_M = 0.007, 0.001
#: A thread-forming screw's hole in the print, a share of its thread, and how deep it goes, threads.
FORMED, DEEP_D = 0.82, 5.0


def _hole(at, way, r, long, up):
    """The CadQuery solid of a hole `r` m round from `at` (3,) m on along `way`, `long` m, in a print grown along `up`: with its roof where it
    lies across that."""
    import cadquery as cq
    import numpy as np
    at, way, up = (np.asarray(v, float) for v in (at, way, up))
    way, up = way / np.linalg.norm(way), up / np.linalg.norm(up)
    mm = lambda q: cq.Vector(*(1e3 * float(v) for v in q))
    body: Any = cq.Solid.makeCylinder(1e3 * r, 1e3 * long, mm(at), cq.Vector(*map(float, way)))
    over = up - (up @ way) * way                         # what of the layers' way stands across the hole
    if np.linalg.norm(over) < math.sqrt(0.5):
        return body
    over /= np.linalg.norm(over)
    side, flank = np.cross(way, over), (r * math.cos(so.ROOFED), r * math.sin(so.ROOFED))
    gable = [at + flank[0] * over + flank[1] * side, at + r / math.cos(so.ROOFED) * over, at + flank[0] * over - flank[1] * side, at]
    face = cq.Face.makeFromWires(cq.Wire.makePolygon([mm(q) for q in gable], close=True))
    return body.fuse(cq.Solid.extrudeLinear(face, mm(long * way)))


def _stator():
    """The knee's stator clamp's: the well under the thigh's tube, leant with it, and the trunk's channel out of the saddle's back."""
    import numpy as np
    from tools.render import knee_clamped as kc, knee_hose, leg_clamped as lc
    ahead, thigh, bone = lc.stated(), kc.stack()[3], kc.laid()['bone']
    lean, top, up = kc.tilt(ahead), kc.seats(ahead)[0], (-1.0, 0.0, 0.0)
    down = np.array((0.0, -math.cos(lean), math.sin(lean)))
    end = np.array((bone, top * math.cos(lean) + ahead * math.sin(lean), ahead * math.cos(lean) - top * math.sin(lean)))
    out = knee_hose.outlets()[0]
    return [_hole(end - PAST_M * down, down, thigh - so.LEDGE_M, WELL_M + PAST_M, up)] + _way_out(out, (1.0, 0.0, 0.0), bone - out[0], up)


def _way_out(at, way, long, up):
    """An outlet's two bores from its face at `at` on along `way`: its pipe's root, and the channel `long` m from the face."""
    import numpy as np
    at, way, r = np.asarray(at, float), np.asarray(way, float), tees.PIPE[1]
    return [_hole(at - PAST_M * way, way, r + PLAY_M, ROOT_M + PAST_M, up), _hole(at, way, r - THROUGH_M, long, up)]


def _shank():
    """The multi-clamp's: the well over the shank's tube's end, the trunk's channel into it from the foot's face, and the holes the collar's
    screws form their threads in, in the cage's rim."""
    import numpy as np
    from tools.render import knee_clamped as kc, knee_hose
    lay, shank, up = kc.laid(), kc.stack()[4], (-1.0, 0.0, 0.0)
    end = np.array((lay['bone'], kc.seats()[1], kc.shank_line()))
    at, way = knee_hose.outlets()[1]
    (cy, cz), (_c0, _c1, r_c, o_c), thread = lay['pitch'][1], lay['cage'], 1e-3 * lay['rim'][1]
    ring, turns = 0.5 * (r_c + o_c), np.arange(kc.SCREWS) * 2.0 * math.pi / kc.SCREWS
    formed = [_hole((lay['bed'][2] - PAST_M, cy + ring * math.cos(t), cz + ring * math.sin(t)), (1.0, 0.0, 0.0), 0.5 * FORMED * thread,
                    DEEP_D * thread + PAST_M, up) for t in turns]
    return [_hole(end - np.array((0.0, PAST_M, 0.0)), (0.0, 1.0, 0.0), shank - so.LEDGE_M, WELL_M + PAST_M, up)] + _way_out(
        at, way, float(np.linalg.norm(at - end)), up) + formed


def _collar():
    """The calf's collar's: its screws' holes through its flange."""
    import numpy as np
    from tools.render import knee_clamped as kc
    lay = kc.laid()
    (cy, cz), (_c0, _c1, r_c, o_c), thread = lay['pitch'][1], lay['cage'], 1e-3 * lay['rim'][1]
    ring, turns = 0.5 * (r_c + o_c), np.arange(kc.SCREWS) * 2.0 * math.pi / kc.SCREWS
    return [_hole((lay['bed'][2] + PAST_M, cy + ring * math.cos(t), cz + ring * math.sin(t)), (-1.0, 0.0, 0.0), 0.5 * thread + PLAY_M,
                  kc.COLLAR_M + 2.0 * PAST_M, (-1.0, 0.0, 0.0)) for t in turns]


def _fork():
    """The ankle's fork's: the foot's cable's way out of the well under the shank's tube, through the yoke."""
    from tools.render import knee_clamped as kc, knee_hose, leg_clamped as lc
    out = knee_hose.out(lc.ARM_X, lc.under())            # up into the cone over the yoke
    return _way_out(out, (0.0, 1.0, 0.0), ROOT_M + so.bore_r(kc.stack()[4]), (0.0, -1.0, 0.0))


#: What each print is cut by.
CUT = {'stator clamp': _stator, 'multi-clamp': _shank, 'collar': _collar, 'fork': _fork}


def tools(name):
    """[CadQuery solids]: what the print `name` is cut by, mm, its drawing's frame; none where none is told of it."""
    return CUT[name]() if name in CUT else []
