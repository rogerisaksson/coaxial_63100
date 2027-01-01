"""The knee's clamps' sizes: what each one's solid is told, and where its ears stand.

    ears = knee_eared.stator_ears(lay)           # `pinched.Ears`, mm, of the clamp round the knee's motor; `collar_ears` of the calf's collar
    sizes = knee_eared.thigh_sizes(ahead)        # the stator clamp's (`thigh_linked.Sizes`); `link_sizes` the multi-clamp's (`knee_linked.Sizes`)

Each from the knee's layout (`knee_clamped.laid`), m there and mm here. An ear stands where a driver comes straight to its screw with the leg put together.
"""
import math
from typing import Any

from tools.render import calf_wired as cw, covered as cv, knee_clamped as kc, knee_loads as kl, pinched, socketed as so, thigh_linked

#: Where round the knee the stator clamp is slit, rad from the thigh toward ahead: its ear's side and the socket's front run into each other just off the ring; with 125 degrees they did on it, a millimetre of
#: that between them, the weakest place there was, and the kernel took no edge off.
STATOR_SLIT = math.radians(116.0)
#: Where round the calf's axis the collar is slit, rad from the thigh toward ahead: over it behind, midway between two of its flange's screws. Ahead the hose's clips stood 3 mm off its driver's middle, and under it behind the
#: roll's rod comes in with the toes down.
COLLAR_SLIT = math.radians(330.0)


def thigh_sizes(ahead):
    """The stator clamp's `thigh_linked.Sizes`, the thigh's tube `ahead` of the knee's axis, m."""
    lay, thigh, (wall, bed, roof), top = kc.laid(), kc.stack()[3], kc.socketed_in('thigh'), kc.seats(ahead)[0]
    mm: Any = lambda *row: tuple(round(1e3 * float(v), 6) for v in row)
    (x0, bore, outside), (x1, _bore, _outside) = lay['stator'][0], lay['stator'][-1]
    clear = (cv.span(*lay['cover'])[2] if lay['cover'] else outside) + kc.AIR_M
    fold = lay['cage'][3] + kc.AIR_M                        # the calf's cage's as it stands folded behind the knee
    (near, foot), (tube, thick, under, over), (off, round_) = mm(x0, x1), mm(thigh, wall, bed, roof), mm(clear, fold)
    return thigh_linked.mouthed(thigh_linked.Sizes(mm(bore, outside), near, foot, mm(lay['bone'], ahead), tube, thick, under, over, mm(top, top + so.deep(thigh)), off, round_, -kc.tilt(ahead), stator_ears(lay)))


def stator_ears(lay):
    """The stator clamp's ears (`pinched.Ears`): ahead of the knee under the saddle's flank, where the calf never comes, clear of the board's cover's lap; their screws driven from above, for under them the multi-clamp
    stands right in a driver's way."""
    (x0, bore, outside), (x1, _bore, _outside) = lay['stator'][0], lay['stator'][-1]
    lap = cv.span(*lay['cover'])[1] + 0.25 * kc.AIR_M if lay['cover'] else x0
    mm: Any = lambda *row: tuple(1e3 * float(v) for v in row)
    inner, outer = mm(bore, outside)
    return pinched.turned_over(pinched.Ears((0.0, 0.0), STATOR_SLIT, inner, outer, mm(max(lap, x0), x1), 2, 'M4', beside=(mm(x0, x1, outside),)))


def collar_ears(lay):
    """The calf's collar's ears (`pinched.Ears`): over it behind, their screw driven from behind; within the flange they stand on: past its rim that was one edge, in part a hollow one, that no tool takes."""
    (x0, bore, outside), (x1, _bore, _outside) = lay['collar'][:2]
    mm: Any = lambda *row: tuple(1e3 * float(v) for v in row)
    (inner, outer), out = mm(bore, outside), (0.0, math.cos(COLLAR_SLIT), math.sin(COLLAR_SLIT))
    return pinched.Ears((0.0, 0.0), 0.0, inner, outer, mm(x0, x1), 1, 'M4', beside=(mm(x1, lay['collar'][-1][0], lay['collar'][-1][2]),), over=kl.THIN,
                        frame=pinched.facing((1.0, 0.0, 0.0), out, mm(0.0, *lay['pitch'][1]), -1.0))


def link_sizes(lay, low):
    """The multi-clamp's `knee_linked.Sizes`, its tube's end's level `low` (y, m)."""
    from tools.render import knee_linked
    (wall, bed, roof), shank = kc.socketed_in('shank'), kc.stack()[4]
    long_ = so.deep(shank)
    mm: Any = lambda *row: tuple(1e3 * float(v) for v in row)
    still, near, foot = mm(lay['output'][0][0], lay['cage'][1], lay['bed'][1])
    tube, thick, over, sole, mouth, stands, clear = mm(shank, wall, roof, low, low - long_, so.footed(shank, wall, long_, bed), lay['cage'][3] + kc.AIR_M)
    slots: Any = tuple((turn, *mm(a, b, wide)) for turn, a, b, wide in cw.slots(lay))
    return knee_linked.Sizes(mm(*lay['output'][0][1:]), still, mm(*lay['pitch_band'][-1][1:]), near, foot, mm(*lay['pitch'][1]), mm(*lay['cage']), mm(lay['bone'], kc.shank_line()), tube, thick, over, sole, mouth, stands, clear,
                             slots)
