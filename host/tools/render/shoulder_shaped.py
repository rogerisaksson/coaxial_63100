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

from tools.render import csg, primitives  # noqa: E402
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
TOP_Y0, TOP_Y1, BOT_Y0, BOT_Y1 = 0.280, 0.293, 0.140, 0.153
#: The bore's play round the motor and the saddle's round the spine's tube, m; the legs' inner face, x m.
BORE_FIT_M, SPINE_FIT_M, LEG_X = 0.0002, 0.0006, 0.008
#: The bells' outside round the drive, and the collar's and the legs' inner ends, z m.
BELL_R, COLLAR_Z, BELL_Z = 0.0685, 0.1068, 0.1008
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


@functools.lru_cache(maxsize=None)
def pectoral():
    """[(tri, colour)]: the left pectoral mount in `torso` m (bed flat at `z = z_top`) as CAD solids
    (`primitives`) - its collar extruded, its two bells revolved, its two arches lofted through their rings. known(form: the
    collar's and the bells' outlines round the drive and the legs' rings, m and deg)"""
    import math
    import numpy as np
    from tools.render import neck_laid as nl
    pec, st, lay_n = sr.pectoral(), sr.stack(), nl.laid()
    (cx, cy), z_top = pec['xy'], pec['band'][1]
    can, (_sy, sp_z, sp_r) = st['motor'][0], lay_n['seat']
    r_in, x_min = can + BORE_FIT_M, LEG_X
    y_top0, y_top1, y_bot0, y_bot1 = TOP_Y0, TOP_Y1, BOT_Y0, BOT_Y1
    th0, th1 = math.radians(62.0), math.radians(365.0)
    ang_hi = np.linspace(math.radians(268.0), th1, 17)
    ang_up = np.linspace(th0, math.radians(102.0), 12)
    arc_out = ([(cx + BELL_R * math.cos(a), cy + BELL_R * math.sin(a)) for a in ang_up]
               + [(0.058, y_top1), (x_min, y_top1), (x_min, y_top0)]
               + [(cx + 0.056 * math.cos(a), cy + 0.056 * math.sin(a))
                  for a in np.linspace(math.radians(144.0), math.radians(216.0), 17)]
               + [(x_min, y_bot1), (x_min, y_bot0), (0.058, y_bot0)]
               + [(cx + BELL_R * math.cos(a), cy + BELL_R * math.sin(a)) for a in ang_hi])
    arc_in = [(cx + r_in * math.cos(a), cy + r_in * math.sin(a)) for a in np.linspace(th1, th0, 49)]
    rim = csg.filleted2d(arc_out + arc_in, r=0.003)
    collar = [(t, em.FRAME) for t in primitives.shaped(rim, (), COLLAR_Z, z_top, 2, 0.0014, 0.0011)]

    # Thick 12 mm axisymmetric conical bells (bed-level chamfer kept crisp <=37 deg; top corners rounded).
    top_rz = list(csg.filleted2d([(BELL_R, 0.062), (0.0580, 0.0235), (0.0566, 0.022), (0.0474, 0.022),
                                  (0.0460, 0.0235), (0.0565, 0.062)], r=0.0015))[1:-1]
    block = _block()
    if block is not None:                                # a block's bells end at the foot's face: behind it turn the
        z_c = max(block[0], 0.062)                       # trunk's drives' cranks
        r_c = 0.0565 - (z_c - 0.062) / (BELL_Z - 0.062) * (0.0565 - r_in)
        top_rz = [(BELL_R, z_c + 0.0015), (0.0670, z_c), (r_c + 0.0015, z_c), (r_c, z_c + 0.0015)]
    rz = [(r_in, z_top - 0.0016), (r_in + 0.0012, z_top), (0.0673, z_top), (BELL_R, z_top - 0.0016)] + top_rz + [(r_in, BELL_Z)]
    bell_top, bell_bot = ([(t, em.FRAME) for t in primitives.revolved(rz, math.radians(span), math.radians(start), 2,
                                                                       (cx, cy), 0.0015)]
                          for span, start in ((39.0, 62.0), (90.0, 270.0)))

    r_sp = sp_r + SPINE_FIT_M
    ang = math.radians(HANG_DEG)
    sin38, cos38, tan38 = math.sin(ang), math.cos(ang), math.tan(ang)
    z_t, x_t = sp_z - r_sp * sin38, r_sp * cos38

    def _x_bore(z):
        if z >= sp_z + r_sp:
            return x_min
        if z >= z_t:
            return max(x_min, math.sqrt(max(0.0, r_sp * r_sp - (z - sp_z) ** 2)))
        return max(x_min, x_t - (z_t - z) * tan38)

    def _rect(x0, x1, y0, y1, z, r=CORNER_M):
        r = min(r, CORNER_SHARE * (x1 - x0), CORNER_SHARE * (y1 - y0))
        pts = [(x1 - r + r * math.cos(a), y0 + r + r * math.sin(a), z) for a in np.linspace(-0.5 * math.pi, 0.0, 4)]
        pts += [(x1 - r + r * math.cos(a), y1 - r + r * math.sin(a), z) for a in np.linspace(0.0, 0.5 * math.pi, 4)]
        pts += [(x0 + r + r * math.cos(a), y1 - r + r * math.sin(a), z) for a in np.linspace(0.5 * math.pi, math.pi, 4)]
        pts += [(x0 + r + r * math.cos(a), y0 + r + r * math.sin(a), z) for a in np.linspace(math.pi, 1.5 * math.pi, 4)]
        return pts

    z_aft = z_t - (x_t - x_min) / tan38
    zs = np.concatenate([[z_aft, z_aft + 0.0020], np.linspace(z_aft + 0.0036, COLLAR_Z, 16),
                         [z_top - 0.00145, z_top]])
    y_mid = 0.218
    y_top_sp = max(y_mid, y_top0 - LEG_RISE * (0.0595 - sp_z))
    y_bot_sp = min(y_mid, y_bot1 + LEG_RISE * (0.0595 - sp_z))
    aft_top = 0.208
    if block is not None:                                # the saddle over the spine's foot, no lower behind it; the
        y_top_sp = aft_top = max(y_top_sp, block[1])    # lower arch from its foot's face on
        zs = np.array(sorted(set(zs.tolist()) | {block[0], block[0] + 0.0020}))
    top_rings, bot_rings = [], []
    for z in zs:
        ch = END_EDGE_M if abs(z - z_aft) < 1e-6 else (BED_EDGE_M if abs(z - z_top) < 1e-6 else 0.0)
        x0 = (_x_bore(z) if z < sp_z + r_sp else x_min) + ch
        t_x = 0.5 * (1.0 - math.cos(math.pi * float(np.clip((z - sp_z) / (0.095 - sp_z), 0.0, 1.0))))
        x1 = max(0.048 + 0.015 * t_x, x0 + 0.014) - ch
        t_y = 0.5 * (1.0 - math.cos(math.pi * float(np.clip((z - sp_z) / (0.090 - sp_z), 0.0, 1.0))))
        if z >= sp_z:
            y0_t = y_top_sp + (y_top0 - y_top_sp) * t_y
            y1_b = y_bot_sp + (y_bot1 - y_bot_sp) * t_y
        else:
            s_dn = (sp_z - z) / max(sp_z - z_aft, 1e-6)
            y0_t = y_top_sp + (aft_top - y_top_sp) * s_dn
            y1_b = y_bot_sp + (0.228 - y_bot_sp) * s_dn
        top_rings.append(_rect(x0, _inside(block, float(z), x0, x1, ch), y0_t + ch, y_top1 - ch, float(z)))
        if block is None:
            bot_rings.append(_rect(x0, x1, y_bot0 + ch, y1_b - ch, float(z)))
        elif z >= block[0] - 1e-9:
            y0_b, far = y_bot0, pec['guard'][1]
            if z <= far:                                 # under the drive's guard as far as that reaches: no higher,
                y1_b = min(y1_b, cy - pec['guard'][2] - AIR_M)       # deeper toward its foot, inside the levers
                share = (far - z) / (far - block[0])    # 1 at the foot, none where the guard ends: no step in it
                y0_b, x1 = y_bot0 - DEEP_M * share, min(x1, NECK_X + (x1 - NECK_X) * (1.0 - min(2.0 * share, 1.0)))
            low = END_EDGE_M if abs(z - block[0]) < 1e-9 else ch
            bot_rings.append(_rect(x0 + low - ch, x1 - low + ch, y0_b + low, y1_b - low, float(z)))
            if abs(z - block[0]) < 1e-9:
                _FOOT['face'] = (x0, x1, y0_b, y1_b, float(z))
    return (collar + bell_top + bell_bot
            + [(t, em.FRAME) for t in primitives.lofted(top_rings)]
            + [(t, em.FRAME) for t in primitives.lofted(bot_rings)])


@functools.lru_cache(maxsize=None)
def _room(up=UP):
    """(room, kept, held [across, up, deep], band voxels, the drive's housing mounted in it MPa, bed corner mm, turn):
    parametric pectoral mount voxelized."""
    import numpy as np
    pec, st, lay_n = sr.pectoral(), sr.stack(), nl_seat_and_xy()
    tris = pectoral()
    way = (0.0, 0.0, -1.0) if up > 0 else (1.0, 0.0, 0.0)
    room, turn, corner, (x, y, z) = topo.filled(tris, way, H_MM, fine=3)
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
def case(share=SHARE, up=UP):
    """`topo` case for the pectoral mount in bed coordinates, mm: the drive's housing mounted in its collar
    (`topo.housed`), the drive's loads on that housing."""
    import numpy as np
    room, kept, held, band, motor, corner, turn = _room(up)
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


def shaped(log=None, share=SHARE, up=UP):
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
        sheet = Image.new('RGB', (760 * len(views), 800), (18, 18, 18))
        for i, (roll, yaw, tilt) in enumerate(views):
            tris = [t for part in sm.posed(0.0, roll, chest=True).values() for t in part]
            sheet.paste(m.draw(tris, yaw=yaw, pitch=tilt, px=760, half=0.19, centre=(0.04, -0.05, -0.04)), (760 * i, 40))
        ImageDraw.Draw(sheet).text((12, 10), 'pectoral CSG mount: %(grams).0f g, margin x%(margin).2f' % got,
                                   fill=(235, 235, 235))
        sheet.save(out[0])
        print(out[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())