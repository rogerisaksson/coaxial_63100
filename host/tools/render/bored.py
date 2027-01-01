"""What is cut out of a print once its solids are one: the cables' ways through it, its screws' holes.

    tools = bored.tools('stator clamp')      # [CadQuery solids], mm, the print's drawing's frame: cut from its one solid

A sketch draws a print as solids laid into each other and a hole as a mark on its skin; `softened.whole` fuses them and cuts these from
the one that comes of it. A cable goes down a limb's tube, out of its end into a well in the print it stands in - LEDGE narrower than the
tube, which stands on the ledge - and from there by a channel to the outlet its pipe is bonded in, ROOT_M deep. A hole that lies across the
print's layers has a roof where it is too wide to bridge (`socketed.holed`).
"""
import math
from typing import Any

from tools.render import knee_loads as kl
from tools.render import socketed as so
from tools.render import tees

#: How deep a pipe's root is bonded in, its play round it, and how much narrower than the pipe the channel behind it is, m.
ROOT_M, PLAY_M, THROUGH_M = 0.008, 0.0001, 0.001
#: How deep a well in a clamp is, m; how far a tool reaches past what it cuts, m, and a well's down into the tube's bore: begun 1 mm down there its end lay just where the cable's channel touched it, and the kernel
#: parted the clamp in three.
WELL_M, PAST_M, INTO_M = 0.007, 0.001, 0.002
#: A thread-forming screw's hole in the print, a share of its thread, and how deep it goes, threads.
FORMED, DEEP_D = 0.82, 5.0
#: How wide the edge is off the mouth of a screw's hole, and of a cable's way out, and how much deeper an insert's hole is than that one is long, for its screw's end, m.
SUNK_M, WORN_M, END_M = 0.0006, 0.0015, 0.0015


def _hole(at, way, r, long, up) -> Any:
    """The CadQuery solid of a hole `r` m round from `at` (3,) m on along `way`, `long` m, in a print grown along `up`: with its roof where it
    lies across that."""
    import cadquery as cq
    import numpy as np
    at, way, up = (np.asarray(v, float) for v in (at, way, up))
    way, up = way / np.linalg.norm(way), up / np.linalg.norm(up)
    mm = lambda q: cq.Vector(*(1e3 * float(v) for v in q))
    over = up - (up @ way) * way                         # what of the layers' way stands across the hole
    if np.linalg.norm(over) < math.sqrt(0.5) or not so.gabled(r):
        return cq.Solid.makeCylinder(1e3 * r, 1e3 * long, mm(at), cq.Vector(*map(float, way)))
    over /= np.linalg.norm(over)
    return cq.Solid.extrudeLinear(so.holed(r, at, over, np.cross(way, over)), mm(long * way))


def _sunk(at, way, r, wide):
    """The CadQuery solid that takes the edge off a hole's mouth: a cone from `wide` m past its radius `r` in to it, at the face at `at` on along `way`."""
    import cadquery as cq
    import numpy as np
    at, way = np.asarray(at, float), np.asarray(way, float) / np.linalg.norm(way)
    start = 1e3 * (at - PAST_M * way)
    return cq.Solid.makeCone(1e3 * (r + wide + PAST_M), 1e3 * r, 1e3 * (wide + PAST_M), cq.Vector(*map(float, start)), cq.Vector(*map(float, way)))


def _stator():
    """The knee's stator clamp's: the well under the thigh's tube, leant with it, the trunk's channel out of its socket's back."""
    import numpy as np
    from tools.render import knee_clamped as kc, knee_hose, leg_clamped as lc
    ahead, thigh, bone = lc.stated(), kc.stack()[3], kc.laid()['bone']
    lean, top, up = kc.tilt(ahead), kc.seats(ahead)[0], (-1.0, 0.0, 0.0)
    down = np.array((0.0, -math.cos(lean), math.sin(lean)))
    end = np.array((bone, top * math.cos(lean) + ahead * math.sin(lean), ahead * math.cos(lean) - top * math.sin(lean)))
    out = knee_hose.outlets()[0]
    return [_hole(end - INTO_M * down, down, thigh - so.LEDGE_M, WELL_M + INTO_M, up)] + _way_out(
        out, (1.0, 0.0, 0.0), bone - out[0], up)


def _way_out(at, way, long, up):
    """An outlet's two bores from its face at `at` on along `way`: its pipe's root, and the channel `long` m from the face."""
    import numpy as np
    at, way, r = np.asarray(at, float), np.asarray(way, float), tees.PIPE[1]
    return [_hole(at - PAST_M * way, way, r + PLAY_M, ROOT_M + PAST_M, up), _hole(at, way, r - THROUGH_M, long, up)]


def _inserts(kind, up):
    """The holes the inserts go in that an ankle drive's cover is screwed to (`ankle_covered.stands`), in the clamp it stands on: as wide as that one's maker asks, and deeper than it is long by a screw's end, their mouths' edges off."""
    import numpy as np
    from machine.body import mechatronics
    from tools.render import ankle_covered as ac
    spots, face, way = ac.stands(kind)
    r, deep, out = 0.5 * (1e-3 * mechatronics.materials()['fasteners'][ac.SCREW][1]), 1e-3 * mechatronics.materials()['pinch'][ac.SCREW][3] + END_M, np.array((way, 0.0, 0.0))
    return [tool for y, z in spots for at in (np.array((face, y, z)),) for tool in (_hole(at + PAST_M * out, -out, r, deep + PAST_M, up), _sunk(at, -out, r, SUNK_M))]


def _shank():
    """The multi-clamp's: the well over the shank's tube's end, the trunk's channel into it from the foot's face, and the holes the collar's
    screws form their threads in, in the cage's rim."""
    import numpy as np
    from tools.render import knee_clamped as kc, knee_hose
    lay, shank, up = kc.laid(), kc.stack()[4], (-1.0, 0.0, 0.0)
    end = np.array((lay['bone'], kc.seats()[1], kc.shank_line()))
    at, way = knee_hose.outlets()[1]
    (cy, cz), thread = lay['pitch'][1], 1e-3 * lay['rim'][1]
    ring, turns = kc.bolted(lay), np.arange(kc.SCREWS) * 2.0 * math.pi / kc.SCREWS
    formed = [tool for t in turns for y, z in ((cy + ring * math.cos(t), cz + ring * math.sin(t)),)
              for tool in (_hole((lay['bed'][2] - PAST_M, y, z), (1.0, 0.0, 0.0), 0.5 * FORMED * thread, DEEP_D * thread + PAST_M, up),
                           _sunk((lay['bed'][2], y, z), (1.0, 0.0, 0.0), 0.5 * FORMED * thread, SUNK_M))]
    return [_hole(end - np.array((0.0, INTO_M, 0.0)), (0.0, 1.0, 0.0), shank - so.LEDGE_M, WELL_M + INTO_M, up)] + _way_out(
        at, way, float(np.linalg.norm(at - end)), up) + [_sunk(*kc.way_in(), tees.PIPE[1] - THROUGH_M, WORN_M)] + formed + _inserts('ankle', up)


def _collar():
    """The calf's collar's: its screws' holes through its flange, their mouths' edges off."""
    import numpy as np
    from tools.render import knee_clamped as kc
    lay = kc.laid()
    (cy, cz), thread = lay['pitch'][1], 1e-3 * lay['rim'][1]
    ring, turns = kc.bolted(lay), np.arange(kc.SCREWS) * 2.0 * math.pi / kc.SCREWS
    r, back = 0.5 * (thread + 1e-3 * kl.SAG) + PLAY_M, (-1.0, 0.0, 0.0)
    spots = [np.array((lay['bed'][2], cy + ring * math.cos(t), cz + ring * math.sin(t))) for t in turns]
    return [tool for at in spots for tool in (_hole(at + (PAST_M, 0.0, 0.0), back, r, kc.COLLAR_M + 2.0 * PAST_M, back), _sunk(at, back, r, SUNK_M),
                                              _sunk(at - (kc.COLLAR_M, 0.0, 0.0), (1.0, 0.0, 0.0), r, SUNK_M))] + _inserts('ankle_roll', back)


#: What each print is cut by.
CUT = {'stator clamp': _stator, 'multi-clamp': _shank, 'collar': _collar}


def tools(name):
    """[CadQuery solids]: what the print `name` is cut by, mm, its drawing's frame; none where none is told of it."""
    return CUT[name]() if name in CUT else []
