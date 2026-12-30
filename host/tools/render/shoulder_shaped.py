"""The pectoral abduction mount shaped by its loads: thick revolved/lofted chamfered PAHT-CF CAD.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/shoulder_shaped.py [OUT.png]

Each pectoral abduction stack (`shoulder_rolled.pectoral`) sits in the chest's bust envelope facing +z; a thick
parametric CAD mount (`csg`) combines a chamfered motor collar (`z = 106.8..115.6 mm`), 12 mm revolved conical motor
bells (`revolve_profile`) with bevelled rim/end chamfers and C1 smooth chamfered spine arch lofts cradling the 40 mm
carbon spine saddle (`y = 140..293 mm`), keeping <=42-deg overhangs and zero thin walls. `case()` verifies FEM loads.
"""
import functools
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import csg_flat, primitives  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import shoulder_rolled as sr  # noqa: E402
from tools.render import topo  # noqa: E402

#: Voxel size mm, target volume share, print direction (+1 face-down on motor band along -z, -1 along +x), band wall mm.
H_MM, SHARE, UP, BAND_MM = 4.0, 0.44, 1.0, 5.0
#: The air a block's mount keeps off the trunk's drives' housing and the spine's foot, m; the lower arch's foot's
#: face as a block's mount has it, (x0, x1, y0, y1, z) in the torso's frame, m (`foot`).
AIR_M = 0.002
#: How much deeper than at its drive's collar a block's lower arch is at its foot, m - under its drive's guard it
#: can rise no higher, and 18 mm deep there it bent across its layers at a third of its loads -, and how far out
#: it reaches there, m: inside where the trunk's drives' levers turn.
DEEP_M, NECK_X = 0.018, 0.052
#: The least an arch's leg is wide across the chest where the trunk's levers' eyes narrow it, m: a leg's thickness.
LEG_M = 0.014
_FOOT: dict = {}
#: The two legs' ends along y, m, the upper's and the lower's, 13 mm thick: all solid the mount alone carries its loads
#: x1.40 (`topo.whole`) at 808 g - 19 and 22 mm thick it carried them x1.80 at 896 g, 11 mm x1.25 at 785 g with 0.4 cm2
#: hung, 9 mm x1.16; its legs' flare toward the drive is what bears (0.015 -> 0.008: x1.15); with the drive's housing
#: mounted in its collar x1.79.
TOP_Y0, TOP_Y1, BOT_Y0, BOT_Y1 = (0.262, 0.275, 0.158, 0.171) if sr.SLIM else (0.280, 0.293, 0.140, 0.153)
#: The bore's play round the motor and the saddle's round the spine's tube, m; the legs' inner face, x m.
BORE_FIT_M, SPINE_FIT_M, LEG_X = 0.0002, 0.0006, 0.008
#: How far such a collar's legs lean with the drive as far ahead as the stock's, m: they lean less by what it stands back.
LEANT_M = 0.065
#: The bells' outside round the drive - round a slim drive (`sr.SLIM`: its board apart, or no wider than its motor) the
#: collar's alone, no bell: the bells went round the board's guard. Such a collar is COLLAR_M thick and its legs' roots
#: stand in by the drive (TOP_Y0 to BOT_Y1), leant toward its middle at the spine. Round a drive 25 mm behind the
#: stock's, its board on its motor's back, the legs lean 40 mm: all solid the mount carries its loads x1.12 at 412 g
#: and hangs nothing over its bed - leant 47 mm it hung 1.1 cm2, leant 34 it carried x1.10. Round a drive 40 mm back
#: with no board it carried x1.35 at 347 g leant 32 mm; 52 mm round and 9 thick x0.56; its roots where a bell's stood, it
#: hung 6.9 cm2.
BELL_R, COLLAR_M, LEAN_M = (0.0600, 0.0220, LEANT_M - sr.BACK_M) if sr.SLIM else (0.0685, 0.0088, None)
#: As far back as the drive (`sr.BACK_M`), z m: the collar's and the legs' inner ends; where the bells are at their widest
#: and the legs' rise is told from; and where the legs are as wide and as deep as at the drive.
COLLAR_Z, BELL_Z, WIDE_Z, RISE_Z = (z - sr.BACK_M for z in (0.1156 - COLLAR_M, 0.1008, 0.062, 0.0595))
FULL_Z = 0.095 - sr.BACK_M, 0.090 - sr.BACK_M
#: The steepest the saddle's bore hangs over the bed, deg off upright; the legs' rise toward the drive for a length up.
HANG_DEG, LEG_RISE = 38.0, 0.90
#: A chamfer on a leg's end at the spine and on its end at the bed, m; a corner's round, and the most of an edge it takes.
END_EDGE_M, BED_EDGE_M, CORNER_M, CORNER_SHARE = 0.0015, 0.0011, 0.0045, 0.42
#: What is held and loaded in the voxels: how far past the band's wall the collar is kept and how deep under the bed's
#: face, how far round the spine's tube the saddle is held, from and to along y and up to z, mm.
KEPT_MM, KEPT_DEEP_MM, HELD_MM, HELD_Y0, HELD_Y1, HELD_Z = 13.5, 15.0, 32.0, 138.0, 294.0, 34.0


def _block():
    """(z of the lower arch's foot's face, y the spine's saddle starts at, how far out the upper arch may reach
    behind that face), m, the torso's frame, where the build's chest is a block (`[frame] chest`): the spine's tube
    ends on the trunk's drives there, so the lower arch stands on their housing, its face AIR_M before the
    housing's round, the upper arch grips the tube AIR_M over its foot, and behind the face it stays inside
    where the trunk's levers' eyes turn. None where the mount cradles the spine alone."""
    from machine.body import mechatronics
    if mechatronics.robot().get('frame', {}).get('chest') != 'block':
        return None
    from tools.render import knee_clamped as kc, trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    return (tl.HUB[2] + kc.laid()['cage'][3] + AIR_M, tc.seat() + em.FLANGE_M + AIR_M,
            tr.inside() - AIR_M - 0.001)


def _inside(block, z, x0, x1, ch):
    """How far out the upper arch reaches at `z`, m: `x1`, and behind a block chest's lower arch's foot's face no
    farther than the trunk's levers' eyes leave it (`_block`), a leg's width at the least, its chamfer `ch` off."""
    if block is None or z > block[0]:
        return x1
    return min(x1, max(block[2], x0 + LEG_M) - ch)


def foot():
    """(x0, x1, y0, y1, z): the lower arch's foot's face on the trunk's drives' housing, the left mount's, the
    torso's frame, m - None where the mount cradles the spine alone (`_block`)."""
    pectoral()
    return _FOOT.get('face')


def _collar(pec, can, r_in):
    """[(tri, colour)]: the mount's collar round the drive's `can`, its two legs' roots at the spine, `r_in` its bore:
    known(form: its outline round the drive, m and deg)."""
    import math
    import numpy as np
    (cx, cy), z_top, (th0, th1) = pec['xy'], pec['band'][1], (math.radians(62.0), math.radians(365.0))

    def round_(r, angs):
        return [(cx + r * math.cos(a), cy + r * math.sin(a)) for a in angs]
    ang_hi = np.linspace(math.radians(268.0), th1, 17)
    ang_up = np.linspace(th0, math.radians(102.0), 12)
    arc_out = (round_(BELL_R, ang_up) + [(0.058, TOP_Y1), (LEG_X, TOP_Y1), (LEG_X, TOP_Y0)]
               + round_(0.056, np.linspace(math.radians(144.0), math.radians(216.0), 17))
               + [(LEG_X, BOT_Y1), (LEG_X, BOT_Y0), (0.058, BOT_Y0)] + round_(BELL_R, ang_hi))
    rim = csg_flat.filleted2d(arc_out + round_(r_in, np.linspace(th1, th0, 49)), r=0.003)
    return [(t, em.FRAME) for t in primitives.shaped(rim, (), COLLAR_Z, z_top, 2, 0.0014, 0.0011)]


def _bells(pec, r_in, block):
    """[(tri, colour)]: the collar's two thick 12 mm axisymmetric conical bells, bed-level chamfer kept crisp <=37 deg, top
    corners rounded; a `block`'s (`_block`) end at the foot's face: behind it turn the trunk's drives' cranks.
    known(form: their profile (r, z) and their spans round the drive, m and deg)"""
    import math
    if sr.SLIM:
        return []
    (cx, cy), z_top = pec['xy'], pec['band'][1]
    top_rz = list(csg_flat.filleted2d([(BELL_R, WIDE_Z), (0.0580, 0.0235), (0.0566, 0.022), (0.0474, 0.022),
                                  (0.0460, 0.0235), (0.0565, WIDE_Z)], r=0.0015))[1:-1]
    if block is not None:
        z_c = max(block[0], WIDE_Z)
        r_c = 0.0565 - (z_c - WIDE_Z) / (BELL_Z - WIDE_Z) * (0.0565 - r_in)
        top_rz = [(BELL_R, z_c + 0.0015), (0.0670, z_c), (r_c + 0.0015, z_c), (r_c, z_c + 0.0015)]
    rz = [(r_in, z_top - 0.0016), (r_in + 0.0012, z_top), (0.0673, z_top), (BELL_R, z_top - 0.0016)] + top_rz + [(r_in, BELL_Z)]
    return [(t, em.FRAME) for span, start in ((39.0, 62.0), (90.0, 270.0))
            for t in primitives.revolved(rz, math.radians(span), math.radians(start), 2, (cx, cy), 0.0015)]


def _corner_ring(x0, x1, y0, y1, z, r=CORNER_M):
    """[(x, y, z)]: a leg's rounded rectangle at the height `z`."""
    import math
    import numpy as np
    r = min(r, CORNER_SHARE * (x1 - x0), CORNER_SHARE * (y1 - y0))
    return [(x + r * math.cos(a), y + r * math.sin(a), z)
            for x, y, turn in ((x1 - r, y0 + r, -0.5), (x1 - r, y1 - r, 0.0), (x0 + r, y1 - r, 0.5), (x0 + r, y0 + r, 1.0))
            for a in np.linspace(turn * math.pi, (turn + 0.5) * math.pi, 4)]


def _bored(seat):
    """(the legs' low end z, what their inner face keeps off at a height: the saddle's bore round the spine's tube `seat`
    (its y, z, radius), hung no more than HANG_DEG)."""
    import math
    (_y, sp_z, sp_r), ang = seat, math.radians(HANG_DEG)
    r_sp, lean = sp_r + SPINE_FIT_M, math.tan(ang)
    z_t, x_t = sp_z - r_sp * math.sin(ang), r_sp * math.cos(ang)

    def x_bore(z):
        if z >= sp_z + r_sp:
            return LEG_X
        if z >= z_t:
            return max(LEG_X, math.sqrt(max(0.0, r_sp * r_sp - (z - sp_z) ** 2)))
        return max(LEG_X, x_t - (z_t - z) * lean)
    return z_t - (x_t - LEG_X) / lean, x_bore


def _foot_ring(pec, block, z, ch, *, x0, x1, y1):
    """(a block's lower leg's ring at the height `z`, its x from `x0` to `x1` and its top `y1`, its end's chamfer `ch` - its
    corners where it is the foot's face, kept in _FOOT): under the drive's guard as far as that reaches no higher,
    deeper toward its foot, inside where the trunk's drives' levers turn."""
    y0, far, at_foot = BOT_Y0, pec['guard'][1], abs(z - block[0]) < 1e-9
    if z <= far:
        y1 = min(y1, pec['xy'][1] - pec['guard'][2] - AIR_M)
        share = (far - z) / (far - block[0])            # 1 at the foot, none where the guard ends: no step in it
        y0, x1 = BOT_Y0 - DEEP_M * share, min(x1, NECK_X + (x1 - NECK_X) * (1.0 - min(2.0 * share, 1.0)))
    low = END_EDGE_M if at_foot else ch
    if at_foot:
        _FOOT['face'] = (x0, x1, y0, y1, float(z))
    return _corner_ring(x0 + low - ch, x1 - low + ch, y0 + low, y1 - low, float(z))


def _legs(pec, seat, block):
    """(the upper leg's rings, the lower's) the two arches are lofted through, from the saddle on the spine's tube `seat` up
    to the bed: their depth and their width eased from the tube out to the drive; over a `block`'s foot (`_block`) no
    lower behind it, and the lower leg from its face on: known(form: those heights, the legs' middle and where each
    is as wide and as deep as at the drive, m)."""
    import math
    import numpy as np
    sp_z, z_top, (z_aft, x_bore) = seat[1], pec['band'][1], _bored(seat)
    zs = np.concatenate([[z_aft, z_aft + 0.0020], np.linspace(z_aft + 0.0036, COLLAR_Z, 16),
                         [z_top - 0.00145, z_top]])
    y_mid = 0.218
    rise = LEG_RISE * (RISE_Z - sp_z) if LEAN_M is None else LEAN_M
    y_top_sp, y_bot_sp = max(y_mid, TOP_Y0 - rise), min(y_mid, BOT_Y1 + rise)
    aft_top = 0.208
    if block is not None:
        y_top_sp = aft_top = max(y_top_sp, block[1])
        zs = np.array(sorted(set(zs.tolist()) | {block[0], block[0] + 0.0020}))

    def eased(z, to):
        return 0.5 * (1.0 - math.cos(math.pi * float(np.clip((z - sp_z) / (to - sp_z), 0.0, 1.0))))
    top_rings, bot_rings = [], []
    for z in zs:
        ch = END_EDGE_M if abs(z - z_aft) < 1e-6 else (BED_EDGE_M if abs(z - z_top) < 1e-6 else 0.0)
        x0 = x_bore(z) + ch
        x1 = max(0.048 + 0.015 * eased(z, FULL_Z[0]), x0 + 0.014) - ch
        if z >= sp_z:
            y0_t = y_top_sp + (TOP_Y0 - y_top_sp) * eased(z, FULL_Z[1])
            y1_b = y_bot_sp + (BOT_Y1 - y_bot_sp) * eased(z, FULL_Z[1])
        else:
            s_dn = (sp_z - z) / max(sp_z - z_aft, 1e-6)
            y0_t = y_top_sp + (aft_top - y_top_sp) * s_dn
            y1_b = y_bot_sp + (0.228 - y_bot_sp) * s_dn
        top_rings.append(_corner_ring(x0, _inside(block, float(z), x0, x1, ch), y0_t + ch, TOP_Y1 - ch, float(z)))
        if block is None:
            bot_rings.append(_corner_ring(x0, x1, BOT_Y0 + ch, y1_b - ch, float(z)))
        elif z >= block[0] - 1e-9:
            bot_rings.append(_foot_ring(pec, block, z, ch, x0=x0, x1=x1, y1=y1_b))
    return top_rings, bot_rings


@functools.lru_cache(maxsize=None)
def pectoral():
    """[(tri, colour)]: the left pectoral mount in `torso` m (bed flat at `z = z_top`) as CAD solids
    (`primitives`) - its collar extruded, its two bells revolved, its two arches lofted through their rings."""
    from tools.render import neck_laid as nl
    pec, can, seat, block = sr.pectoral(), sr.stack()['motor'][0], nl.laid()['seat'], _block()
    r_in = can + BORE_FIT_M
    out = _collar(pec, can, r_in) + _bells(pec, r_in, block)
    return out + [(t, em.FRAME) for rings in _legs(pec, seat, block) for t in primitives.lofted(rings)]


@functools.lru_cache(maxsize=None)
def _room(up=UP, place=topo.PLACES[0]):
    """(room, kept, held [across, up, deep], band voxels, the drive's housing mounted in it MPa, bed corner mm, turn):
    parametric pectoral mount voxelized."""
    import numpy as np
    pec, st, lay_n = sr.pectoral(), sr.stack(), nl_seat_and_xy()
    tris = pectoral()
    way = (0.0, 0.0, -1.0) if up > 0 else (1.0, 0.0, 0.0)
    room, turn, corner, (x, y, z) = topo.filled(tris, way, H_MM, fine=3, place=place)
    cx, cy = 1e3 * pec['xy'][0], 1e3 * pec['xy'][1]
    sp_z, sp_r = 1e3 * lay_n[1], 1e3 * lay_n[2]
    can_mm, z_top = 1e3 * st['motor'][0], 1e3 * pec['band'][1]
    r_pec, r_sp = np.hypot(x - cx, y - cy), np.hypot(x, z - sp_z)
    band = room & (r_pec <= can_mm + BAND_MM + KEPT_MM) & (z >= z_top - KEPT_DEEP_MM)
    held = room & (r_sp <= sp_r + HELD_MM) & (y >= HELD_Y0) & (y <= HELD_Y1) & (z <= HELD_Z)
    block = _block()
    if block is not None:                                # held on the spine over its foot and by the foot's face
        x0, x1, y0, y1, _z = (1e3 * v for v in foot() or (0.0,) * 5)
        held = (held & (y >= 1e3 * block[1])) | (room & (z <= 1e3 * block[0] + 1.5 * H_MM) & (x >= x0) & (x <= x1)
                                                 & (y >= y0) & (y <= y1))
    bed_ring = room & (z >= z_top - 1.5 * H_MM)
    motor = topo.housed(r_pec, can_mm, (z >= 1e3 * pec['band'][0]) & (z <= z_top), room, H_MM)
    return room, held | band | bed_ring, held, band, motor, corner, turn


def nl_seat_and_xy() -> Any:
    from tools.render import neck_laid as nl
    return nl.laid()['seat']


@functools.lru_cache(maxsize=None)
def case(share=SHARE, up=UP, place=topo.PLACES[0]):
    """`topo` case for the pectoral mount in bed coordinates, mm: the drive's housing mounted in its collar
    (`topo.housed`), the drive's loads on that housing."""
    import numpy as np
    room, kept, held, band, motor, corner, turn = _room(up, place)
    band = motor > 0.0 if motor.any() else band              # no housing stated: on the collar itself
    pec = sr.pectoral()
    _ld, own, _push, rod_f = sr.carried()
    cx, cy = 1e3 * pec['xy'][0], 1e3 * pec['xy'][1]
    z_band = 0.5e3 * (pec['band'][0] + pec['band'][1])       # known(the middle of the two, m to mm)
    z_crank = 1e3 * sr.Z_CRANK

    def load(force, moment, about_torso):
        return (band, np.asarray(force, float) @ turn.T, np.asarray(moment, float) @ turn.T,
                np.asarray(about_torso, float) @ turn.T - corner)
    loads = [[load((0.0, 0.0, 0.0), (0.0, 0.0, own), (cx, cy, z_band))]]
    for deg, sgn in ((sr.TRAVEL[0], 1.0), (sr.TRAVEL[1], -1.0)):
        _th, _cp, _hp, u_rod = sr.crank_at(deg)
        f_vec = tuple(float(sgn * rod_f * v) for v in u_rod)
        loads.append([load(f_vec, (0.0, 0.0, sgn * own), (cx, cy, z_crank))])
    return topo.case('shoulder hood', room, kept, held, loads, H_MM, share, extruded=True, mounted=motor)


def shaped(log=None, share=SHARE, up=UP) -> dict[str, Any]:
    """Run or load the SIMP-checked pectoral mount from `.cache/topo`."""
    return topo.shaped(case(share, up), log)


@functools.lru_cache(maxsize=None)
def sketched(up=UP):
    """[(tri, colour)] of the parametric <=45-deg self-supporting pectoral CSG mount in `torso` m."""
    return pectoral()


@functools.lru_cache(maxsize=None)
def drawn(share=SHARE, up=UP):
    """[(tri, colour)] of the clean parametric pectoral CSG mount in `torso` m (zero voxel artifacts)."""
    return pectoral()


def told(log=None, share=SHARE, up=UP):
    """{'room', 'grams', 'margin', 'level', 'lost', 'hung'} of the pectoral mount."""
    got = shaped(log, share, up)
    layers = got['solid'].transpose(1, 0, 2)
    return {'room': round(float(got['room']), 1), 'grams': round(float(got['grams']), 1),
            'margin': round(float(got['margin']), 2), 'level': float(got['level']), 'lost': int(got['lost']),
            'hung': int((layers & ~topo.stood(layers)).sum())}


def main(argv=None):
    """The mount told and drawn: known(form: the sheet's tiles, px, its views, deg and m, and its inks)."""
    from PIL import Image, ImageDraw
    from tools.render import mounting as m, shoulder_mount as sm
    out = (sys.argv[1:] if argv is None else argv)[:1]
    got = told(log=print)
    print('pectoral mount %(grams).1f g of %(room).1f g at %(level).1f, margin x%(margin).2f, %(hung)d hung, '
          '%(lost)d lost' % got)
    if out:
        views = [(0.0, 28.0, 14.0), (0.0, -155.0, 14.0), (sr.TRAVEL[1], 25.0, 12.0), (sr.TRAVEL[0], 35.0, 12.0)]
        sheet = Image.new('RGB', (760 * len(views), 800), m.PAPER)
        for i, (roll, yaw, tilt) in enumerate(views):
            tris = [t for part in sm.posed(0.0, roll, chest=True).values() for t in part]
            sheet.paste(m.draw(tris, yaw=yaw, pitch=tilt, px=760, half=0.19, centre=(0.04, -0.05, -0.04)), (760 * i, 40))
        ImageDraw.Draw(sheet).text((12, 10), 'pectoral CSG mount: %(grams).0f g, margin x%(margin).2f' % got,
                                   fill=m.INK)
        sheet.save(out[0])
        print(out[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())