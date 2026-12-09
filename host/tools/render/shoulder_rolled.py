"""The shoulder's abduction: pectoral drive, clamped crank and carbon pushrod to a direct clevis.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/shoulder_rolled.py OUT.png

Each pectoral MN6007+B sits in `shoulder_shaped` (`PEC_AT`, +z) and drives Stage 1's integral clevis
(`Z_HORN`, `TRAVEL` -30..+95 deg) via a clamped crank (`sized.band`) and pushrod in `shoulder_laid`'s frame.
"""
import argparse
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import (  # noqa: E402
    clamped as cl, csg, elbow_mount as em, hip_frame as hf,
    knee_mount as km, leaves, mounting as m, shoulder_kinematics as _sk, shoulder_laid as sl, sized, tees,
)

KIND, TRAVEL, X_ABD, PEC_AT = _sk.KIND, _sk.TRAVEL, _sk.X_ABD, _sk.PEC_AT
CRANK_R, Z_CRANK, HORN_R, Z_HORN, ROD_R, PIN_R = _sk.CRANK_R, _sk.Z_CRANK, _sk.HORN_R, _sk.Z_HORN, _sk.ROD_R, _sk.PIN_R
AIR_M, CHEEK_T, FORK_T, HUB_R, WIDE_M = _sk.AIR_M, _sk.CHEEK_T, _sk.FORK_T, _sk.HUB_R, _sk.WIDE_M
CLEVIS_PIN_R, BUSH_M = _sk.CLEVIS_PIN_R, _sk.BUSH_M
STOP_M, LAP_M, REACH_M, POLYMER = _sk.STOP_M, _sk.LAP_M, _sk.REACH_M, _sk.POLYMER
_torso_frame, to_sketch, to_torso = _sk.torso_frame, _sk.to_sketch, _sk.to_torso
stack, gap, linkage, crank_at = _sk.stack, _sk.gap, _sk.linkage, _sk.crank_at
pectoral, carried, laid = _sk.pectoral, _sk.carried, _sk.laid


def _ann(r_in, r_out, z0, z1, col, at=(0.0, 0.0)):
    """Annular cylinder from `z0` to `z1` along z around `at` (`csg`)."""
    return csg.extrude(csg.circle2d(r_out, 24, at), (csg.circle2d(r_in, 24, at),), z0, z1, axis=2, colour=col).tris()


def _plate(pts, bore, z0, z1):
    """Chamfered carbon plate extruded along z with `bore` hole."""
    return csg.extrude(pts, (bore,), z0, z1, axis=2, colour=em.CARBON, chamfer_lo=0.0008, chamfer_hi=0.0008).tris()


def _hull(*rings):
    """Filleted convex hull of `(center, radius)` circles."""
    return cl.filleted(leaves.hull([pt for at, r in rings for pt in leaves.ring(at, r)]))


def _rect(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def held():
    """{name: margin} of the pectoral crank, carbon pushrod, gimbal cheeks, crossbar fork, pins, stops and hose."""
    from machine.body import mechatronics, structural
    ld, own, push, rod_f = carried()
    lay, lk = laid(), linkage()
    carbon, steel, allow = structural.CARBON[2], structural.STEEL[2], structural.PAHT_CF[2]
    rod_mm, l_mm = 1e3 * ROD_R, 1e3 * lk['length']
    euler = math.pi ** 2 * 1e3 * structural.ROD[0] * (math.pi * rod_mm ** 4 / 4.0) / (l_mm * l_mm)
    rod_stress = rod_f / (math.pi * rod_mm * rod_mm)
    pin_bend = 32.0 * rod_f * 8.0 / (math.pi * (2e3 * PIN_R) ** 3)
    c_pin = 1e3 * lay['pin']
    c_shear = (push + 0.5 * rod_f) / (math.pi * c_pin * c_pin)
    bush_p = (push + 0.5 * rod_f) / (2.0 * c_pin * 1e3 * FORK_T)
    wide = 1e3 * WIDE_M
    cheek_s = 6.0 * (0.5 * ld['torsion'] * 0.35 + 0.5 * own) / (1e3 * CHEEK_T * wide * wide)
    fork_s = 6.0 * (0.5 * ld['swing'] + 0.5 * ld['torsion'] * 0.4) / (1e3 * FORK_T * (wide + 4.0) ** 2)
    horn_s = 6.0 * (0.5 * own) / (14.0 * 28.0 * 28.0)
    hoop = sized._hoop(own, 1e3 * stack()['gear'][0])
    pinch = next((p for p, _h in sized.PINCHES if sized.PINCH * p >= hoop), sized.PINCHES[-1][0])
    stop_f = own / (1e3 * (HUB_R + 0.0025))
    return {'crank band': sized.PINCH * pinch / hoop, 'crank pin': structural.ROD[2] / pin_bend,
            'rod buckle': euler / rod_f, 'rod carbon': structural.ROD[2] / rod_stress,
            'horn': allow / horn_s, 'cheeks': carbon / cheek_s, 'fork': carbon / fork_s,
            'clevis pins': (0.58 * steel) / c_shear, 'bushings': 80.0 / bush_p,
            'stop': allow * 1e6 * STOP_M * LAP_M / stop_f,
            'span bend': span_least() / float(mechatronics.materials()['hoses']['bus'][4])}


@functools.lru_cache(maxsize=8)
def _pectoral_drive_cached(robot):
    """(`hc._drive`, rot_z, cx, cy, can, ring) of the left pectoral stack."""
    import numpy as np
    from tools.render import hip_clamped as hc
    _ = robot
    pec, st = pectoral(), stack()
    cx, cy = pec['xy']
    can, ring, r_b = st['motor'][0], st['gear'][0], st['board'][0]
    drv = hc._drive({'board': pec['board'] + (r_b,), 'motor': pec['motor'] + (can,),
                     'gear': (pec['house'][0], pec['ring'][1], ring)},
                    pec['band'][2] - can, 0.5 * math.pi, leave=0.5 * math.pi)
    rot_z = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
    return drv, rot_z, cx, cy, can, ring


def _pectoral_drive():
    """(`hc._drive`, rot_z, cx, cy, can, ring) of the left pectoral stack."""
    from machine.body import mechatronics
    return _pectoral_drive_cached(mechatronics.ROBOT)


@functools.lru_cache(maxsize=8)
def _pectoral_still_cached(robot):
    """Cached tuple of `(tri, col)` for the stationary left pectoral drive, guard, lid and mount."""
    from tools.render import shoulder_shaped as ss
    _ = robot
    drv, rot_z, cx, cy, _can, _ring = _pectoral_drive()
    tris = [((t @ rot_z) + (cx, cy, 0.0), c) for k in ('still', 'leads', 'guard', 'lid') for t, c in drv[k]]
    mount = ss.drawn() or ss.sketched()
    return tuple(tris + mount)


def _pectoral_still():
    """[(tri, col)] of the stationary left pectoral drive, guard, lid and mount."""
    from machine.body import mechatronics
    return list(_pectoral_still_cached(mechatronics.ROBOT))


def _crank_arm(cx, cy, c_pin, th, z0, z1, out_r):
    """Printable PAHT-CF crank arm and raised clevis boss (`over = 0.0`)."""
    import numpy as np
    root = [(cx + (out_r - 0.001) * math.cos(th + a), cy + (out_r - 0.001) * math.sin(th + a))
            for a in np.radians(np.linspace(-34.0, 34.0, 9))]
    arm_2d = cl.filleted(leaves.hull(root + leaves.ring((float(c_pin[0]), float(c_pin[1])), PIN_R + 0.0065)))
    neck = (cx + (out_r + 0.002) * math.cos(th), cy + (out_r + 0.002) * math.sin(th))
    boss_2d = _hull((neck, PIN_R + 0.0036), ((float(c_pin[0]), float(c_pin[1])), PIN_R + 0.0055))
    return (em._rounded(arm_2d, z0, z1, em.FRAME, axis=2, r=0.0012, steps=1)
            + em._rounded(boss_2d, z0 + 0.001, Z_CRANK - 0.0056, em.FRAME, axis=2, r=0.001, steps=1))


def _crank_parts(roll=0.0):
    """{'ring', 'band', 'arm', 'pin', 'rod', 'ends': tris} of the rotating crank and pushrod."""
    pec = pectoral()
    drv, rot_z, cx, cy, _can, ring = _pectoral_drive()
    z0, z1, out_r = pec['crank']
    th, c_pin, h_pin, u_rod = crank_at(roll)
    ring_tris = [((t @ rot_z) + (cx, cy, 0.0), c) for t, c in drv['ring']]
    band = [((t @ rot_z) + (cx, cy, 0.0), col)
            for t, col in cl.turned([(z0, ring + 3e-4, out_r), (z1, ring + 3e-4, out_r)], th + 0.5 * math.pi)]
    arm = _crank_arm(cx, cy, c_pin, th, z0, z1, out_r)
    pin = km._rod((c_pin[0], c_pin[1], z0 + 0.0005), (c_pin[0], c_pin[1], Z_CRANK + 0.0058), PIN_R, hf.STEEL)
    rod = km._rod(c_pin + 0.013 * u_rod, h_pin - 0.013 * u_rod, ROD_R, em.CARBON)
    ends = []
    for pt, ax_z in ((c_pin, 1.0), (h_pin, -1.0)):
        at, zp = (float(pt[0]), float(pt[1])), float(pt[2])
        ends += _ann(PIN_R + 0.0012, PIN_R + 0.0036, zp - 0.0045, zp + 0.0045, hf.STEEL, at)
        ends += _ann(PIN_R + 0.0004, PIN_R + 0.0012, zp - 0.0055, zp + 0.0055, POLYMER, at)
        if ax_z < 0.0:
            ends += _ann(PIN_R + 0.0004, PIN_R + 0.0018, zp - 0.0086, zp - 0.0055, hf.STEEL, at)
            ends += _ann(PIN_R + 0.0004, PIN_R + 0.0018, zp + 0.0055, zp + 0.0086, hf.STEEL, at)
        ends += km._rod(pt + ax_z * (PIN_R + 0.0036) * u_rod, pt + ax_z * 0.014 * u_rod, ROD_R, em.FRAME)
    return {'ring': ring_tris, 'band': band, 'arm': arm, 'pin': pin, 'rod': rod, 'ends': ends}


@functools.lru_cache(maxsize=16)
def _crank_and_rod_cached(robot, roll):
    """Cached tuple of `(tri, col)` for the rotating output ring, clamped crank and pushrod."""
    _ = robot
    return tuple(t for v in _crank_parts(roll).values() for t in v)


def _crank_and_rod(roll=0.0):
    """[(tri, col)] of the rotating output ring, clamped crank and pushrod at `roll` deg."""
    from machine.body import mechatronics
    return list(_crank_and_rod_cached(mechatronics.ROBOT, float(roll)))


def chest(roll=0.0, right=False):
    """{name: tris} of one side's pectoral drive, mount, crank and pushrod."""
    tris = _pectoral_still() + _crank_and_rod(roll)
    if right:
        tris = [((t * (-1.0, 1.0, 1.0))[::-1], col) for t, col in tris]
    return {'pectoral': tris}


def _clevis_parts(lay):
    """(sock, bridge): thick PAHT-CF crossbar socket and gimbal bridge shared with `prints`."""
    from tools.render import foot
    c1, (f0, f1), (bx0, bx1), root = lay['cheek'][1], lay['fork'], lay['bridge'], lay['root']
    web_xz = cl.filleted([(0.094, f0), (0.098, f1), (root + 0.003, 0.022),
                          (root + 0.003, -0.022), (root + 0.003, -f1), (root, -f0), (root, 0.020)], r=0.0015)
    sock = [(t[:, (1, 0, 2)][::-1], col) for t, col in foot._slab(web_xz, -0.017, 0.017, em.FRAME)]
    bridge = em._rounded(_rect(-0.018, 0.018, -c1 - 0.001, c1 + 0.001),
                         bx0, bx1, em.FRAME, axis=0, r=0.002)
    return sock, bridge


@functools.lru_cache(maxsize=8)
def _parts_cached(robot):
    """Cached Stage-1 parts dict for `robot`."""
    _ = robot
    lay = laid()
    (c0, c1), (f0, f1), (bx0, bx1), root = lay['cheek'], lay['fork'], lay['bridge'], lay['root']
    bore_f = csg.circle2d(lay['pin'] + BUSH_M + 0.0002, fn=24, at=(X_ABD, 0.0))
    bore_c = csg.circle2d(lay['pin'] + 0.0002, fn=24, at=(X_ABD, 0.0))
    fork_tris = (_plate(cl.filleted(leaves.hull(leaves.ring((X_ABD, 0.0), HUB_R) + _rect(0.094, 0.098, -0.017, 0.017))),
                        bore_f, f0, f1)
                 + _plate(cl.filleted(leaves.hull(leaves.ring((X_ABD, 0.0), HUB_R) + _rect(root, root + 0.003, -0.017, 0.017))),
                          bore_f, -f1, -f0))
    sock, bridge = _clevis_parts(lay)
    stops = []
    for deg, way in ((TRAVEL[0], -1.0), (TRAVEL[1], 1.0)):
        b = math.radians(deg) + way * (math.atan2(0.5 * STOP_M, HUB_R) + 0.24)
        ca, sa = math.cos(b), math.sin(b)
        pts = [(X_ABD - r_i * sa - t_i * ca, -r_i * ca + t_i * sa)
               for r_i, t_i in ((0.0178, -0.003), (0.0225, -0.003), (0.0225, 0.003), (0.0178, 0.003))]
        stops += em._rounded(cl.filleted(pts, r=0.0005), -f0 - 0.001, -c1 - 0.0015, em.FRAME, axis=2, r=0.0004, steps=1)
    _turn, arm, _p = _torso_frame()
    h_sk = (crank_at(0.0)[2] - arm) @ _turn.T
    hx0, hy0, hz = float(h_sk[0]), float(h_sk[1]), lay['horn_z']
    cheek_pts = cl.filleted(leaves.hull(leaves.ring((X_ABD, 0.0), HUB_R - 0.001) + _rect(bx0, bx0 + 0.002, -0.016, 0.016)))
    cheeks = _plate(cheek_pts, bore_c, c0, c1) + _plate(cheek_pts, bore_c, -c1, -c0)
    stop_rib = em._rounded(_rect(X_ABD - 0.5 * STOP_M, X_ABD + 0.5 * STOP_M, -0.0225, -HUB_R + 0.001),
                           -f0 + 0.0015, -c1 + 0.001, em.FRAME, axis=2, r=0.0005)
    p_base, p_a, p_b, p_u = (0.068, -0.009), (0.034, -0.028), (0.047, -0.034), (0.042, -0.009)
    horn = [t for p2, za, zb in (
        (_hull((p_base, 0.007), (p_b, 0.007)), -c1 + 0.0005, -c0 + 0.0012),
        (_hull((p_a, 0.007), (p_b, 0.007)), hz + 0.0092, -c1 + 0.0025),
        (_hull((p_a, 0.007), (p_u, 0.0055), ((hx0, hy0), 0.0085)), hz + 0.0092, hz + 0.0165),
        (leaves.ring(p_u, 0.005), hz - 0.0145, hz + 0.0105),
        (_hull((p_u, 0.005), ((hx0, hy0), 0.0080)), hz - 0.0145, hz - 0.0092),
    ) for t in em._rounded(p2, za, zb, em.FRAME, axis=2, r=0.001)] + km._rod(
        (hx0, hy0, hz - 0.015), (hx0, hy0, hz + 0.017), PIN_R, hf.STEEL)
    lz0, lz1 = _lever_z()
    pins = []
    for sgn, z_out in ((1.0, lz1), (-1.0, -f1 - 0.0015)):
        z_a, z_b = min(sgn * (c0 - 0.001), z_out), max(sgn * (c0 - 0.001), z_out)
        pins += [(t[:, (1, 2, 0)] + (X_ABD, 0.0, 0.0), col) for t, col in em._drum(lay['pin'], z_a, z_b, em.BOLT)]
        bz0, bz1 = min(sgn * f0, sgn * f1), max(sgn * f0, sgn * f1)
        pins += _ann(lay['pin'] + 0.0002, lay['pin'] + BUSH_M, bz0 + 0.0002, bz1 - 0.0002, POLYMER, (X_ABD, 0.0))
    lever = em._rounded(_rect(X_ABD - 0.008, X_ABD + 0.008, -REACH_M - 0.006, 0.008), lz0, lz1, em.FRAME, axis=2, r=0.0018)
    return {'still': tuple(fork_tris + sock + stops), 'yoke': tuple(cheeks + bridge + stop_rib + horn + lever),
            'ring': tuple(pins)}


def parts():
    """{name: tris} at the shoulder in `shoulder_laid`'s frame (`roll = 0`): 'still', 'yoke', 'ring'."""
    from machine.body import mechatronics
    return {k: list(v) for k, v in _parts_cached(mechatronics.ROBOT).items()}


def _lever_z():
    """(From, to) along +z (behind) of the bus span's lever on the rear clevis pin, m."""
    f1 = laid()['fork'][1]
    return f1 + 0.0025, f1 + 0.0100


def rolled(tris, roll):
    """`tris` turned `roll` deg about Stage 1's z-axis through `(X_ABD, 0, 0)`."""
    import numpy as np
    c, s = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    rz = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    piv = np.array([X_ABD, 0.0, 0.0])
    return [((tri - piv) @ rz.T + piv, colour) for tri, colour in tris]


#: Turn from `hung`'s frame `(a, b, c) -> (-c, b, a)` (shifted by `(X_ABD, 0, 0)`) to `shoulder_laid`'s frame.
BACK = ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))


@functools.lru_cache(maxsize=None)
def span():
    """Bus hose across Stage 1's rear clevis pin (`hung`), facing across `(X_ABD, 0)` at mid-travel."""
    lay, (l0, l1) = laid(), _lever_z()
    x, near = l1 + tees.FITTING[0], lay['pin'] + 0.005
    a = math.radians(0.5 * (TRAVEL[0] + TRAVEL[1]))
    return {'name': 'abduction', 'kind': 'bus', 'travel': (-TRAVEL[1], -TRAVEL[0]),
            'from': ('still', (x, REACH_M * math.cos(a), -REACH_M * math.sin(a)), (0.0, -math.cos(a), math.sin(a))),
            'to': ('turning', (x, -REACH_M, 0.0), (0.0, 1.0, 0.0)),
            'solids': [('still', (0.5 * sum(lay['fork']), 0.0, 0.0), (1.0, 0.0, 0.0), near, 0.5 * FORK_T),
                       ('turning', (0.5 * (l0 + l1), 0.0, 0.0), (1.0, 0.0, 0.0), near, 0.5 * (l1 - l0))]}


def span_least():
    """Least bend radius of the rear Stage-1 bus span across `TRAVEL`, m (`hung.least`)."""
    from tools.render import hung
    return hung.least(span())


def posed(roll=0.0, chest_parts=False):
    """{name: tris}: Stage-1 clevis, turned gimbal and bus span at `roll` deg (plus pectoral & pushrod when asked)."""
    import numpy as np
    from tools.render import hung
    got = parts()
    line = hung.path(span(), -roll) @ np.array(BACK).T + np.array([X_ABD, 0.0, 0.0])
    out = {'still': got['still'], 'yoke': rolled(got['yoke'] + got['ring'], roll), 'span': tees.hose(line)}
    if chest_parts:
        out['pectoral'] = to_sketch(chest(roll)['pectoral'])
    return out


@functools.lru_cache(maxsize=None)
def aired(step=5.0, ease=3.0):
    """Least air, m, between Stage-1 turning parts + Stage 2 and the fixed fork across `TRAVEL`."""
    import numpy as np
    from tools.render import shoulder_mount as sm
    piv, h, near = np.array([X_ABD, 0.0, 0.0]), 0.006, laid()['pin'] + BUSH_M + 0.003
    fixed = km._points([t for t in parts()['still'] if np.hypot(t[0][:, 0] - X_ABD, t[0][:, 1]).min() > near - 0.001]
                       + sm.still()['crossbar'], 0.002)
    keys = km._key(np.floor(fixed / h).astype(np.int64))
    order = np.argsort(keys)
    mov_pts = km._points(parts()['yoke']
                         + [t for k, v in sm.still().items() if k != 'crossbar' for t in v]
                         + [t for v in sm.turning().values() for t in v if t[0][:, 1].min() > -laid()['down']], 0.002)
    moving = mov_pts[np.hypot(mov_pts[:, 0] - X_ABD, mov_pts[:, 1]) > near] - piv
    out = 9.0
    for roll in np.arange(TRAVEL[0] + ease, TRAVEL[1] - ease + 0.1, step):
        c, s = math.cos(math.radians(roll)), math.sin(math.radians(roll))
        out = min(out, float(km._least(keys[order], fixed[order], moving @ np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]).T + piv, h)))
    return out


@functools.lru_cache(maxsize=None)
def crossed():
    """Triangle crossings across `TRAVEL`: bilateral overlap plus moving crank/rod vs stack/arm."""
    from tools.render import clips, shoulder_mount as sm
    still, total = _pectoral_still(), 0
    for roll in (TRAVEL[0], -15.0, 0.0, 45.0, 90.0, TRAVEL[1]):
        cr = _crank_parts(roll)
        mov = [t for k, v in cr.items() if k != 'ring' for t in v]
        left = still + [t for v in cr.values() for t in v]
        sh_p = sm.posed(0.0, roll)
        total += (clips.crossed(left, [((t * (-1.0, 1.0, 1.0))[::-1], c) for t, c in left])
                  + clips.crossed(mov, still) + clips.crossed(cr['rod'], to_torso(sh_p['housing'] + sh_p['arm saddle'])))
    return total


def checked():
    """{'held', 'air', 'travel', 'reaches', 'bend', 'length', 'lever', 'crossing'}: suite checks."""
    from machine.body import mechatronics
    from tools.render import hung
    return {'held': round(min(held().values()), 3), 'air': round(1e3 * aired(), 2), 'travel': TRAVEL,
            'reaches': TRAVEL[1] + sl.pivot()[1],
            'bend': (round(1e3 * span_least(), 1), 1e3 * float(mechatronics.materials()['hoses']['bus'][4])),
            'length': round(1e3 * hung.long(span()), 1), 'lever': round(linkage()['eff'], 3), 'crossing': crossed()}


def main(argv=None):
    """Render 4-view abduction contact sheet and print safety margins."""
    from PIL import Image
    from tools.render import shoulder_mount as sm
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('out')
    args = ap.parse_args(argv)
    views = ((0.0, 28.0, 14.0), (0.0, -155.0, 14.0), (TRAVEL[1], 25.0, 12.0), (TRAVEL[0], 35.0, 12.0))
    sheet = Image.new('RGB', (760 * len(views), 800), (18, 18, 18))
    for i, (roll, yaw, tilt) in enumerate(views):
        tris = [t for part in sm.posed(0.0, roll, chest=True).values() for t in part]
        sheet.paste(m.draw(tris, yaw=yaw, pitch=tilt, px=760, half=0.19, centre=(0.04, -0.05, -0.04)), (760 * i, 40))
    sheet.save(args.out)
    print(args.out, checked(), {k: round(v, 2) for k, v in held().items()})
    return 0


if __name__ == '__main__':
    sys.exit(main())
