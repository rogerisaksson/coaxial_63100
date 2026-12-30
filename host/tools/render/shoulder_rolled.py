"""The shoulder's abduction: pectoral drive, clamped crank and carbon pushrod to a direct clevis.

Each pectoral MN6007+B sits in `shoulder_shaped` (`PEC_AT`, +z) and drives Stage 1's integral clevis
(`Z_HORN`, `TRAVEL` -30..+95 deg) via a clamped crank (`sized.band`) and pushrod in `shoulder_laid`'s frame;
`shoulder_checked` sweeps it for air and crossings and draws its sheet.
"""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import (clamped as cl, csg_flat, elbow_mount as em, hip_frame as hf, knee_mount as km, leaves,
                          shoulder_kinematics as _sk, sized, tees)

KIND, TRAVEL, X_ABD, PEC_AT, BACK_M, APART = _sk.KIND, _sk.TRAVEL, _sk.X_ABD, _sk.PEC_AT, _sk.BACK_M, _sk.APART
CRANK_R, Z_CRANK, HORN_R, Z_HORN, ROD_R, PIN_R = _sk.CRANK_R, _sk.Z_CRANK, _sk.HORN_R, _sk.Z_HORN, _sk.ROD_R, _sk.PIN_R
AIR_M, CHEEK_T, FORK_T, HUB_R, WIDE_M = _sk.AIR_M, _sk.CHEEK_T, _sk.FORK_T, _sk.HUB_R, _sk.WIDE_M
CLEVIS_PIN_R, BUSH_M = _sk.CLEVIS_PIN_R, _sk.BUSH_M
STOP_M, LAP_M, REACH_M, POLYMER = _sk.STOP_M, _sk.LAP_M, _sk.REACH_M, _sk.POLYMER
_torso_frame, to_sketch, to_torso = _sk.torso_frame, _sk.to_sketch, _sk.to_torso
stack, gap, linkage, crank_at = _sk.stack, _sk.gap, _sk.linkage, _sk.crank_at
#: Whether the drive wears a cap or a cup no wider than its motor's rim: its board apart, or coaxial and no wider than the motor.
SLIM = APART or stack()['board'][0] <= stack()['motor'][0]
pectoral, carried, laid = _sk.pectoral, _sk.carried, _sk.laid

#: A carbon plate's chamfer, m; the play a bore has round its pin or its bush, and a bush's ends have in its fork, m.
PLATE_EDGE_M, FIT_M = 0.0008, 0.0002
#: The room the crank's band is drawn with round its ring, and a cap with round its motor, m.
BAND_FIT_M, CAP_FIT_M = 3e-4, 5e-4
#: The share of the twist's half that bends a cheek across its width, and that bends a fork's plate.
CHEEK_TWIST, FORK_TWIST = 0.35, 0.4
#: The horn's section, deep and wide, mm; the pressure a polymer bush bears, MPa.
HORN_DEEP_MM, HORN_WIDE_MM, BUSH_MPA = 14.0, 28.0, 80.0
#: Steel's shear yield as a share of its tensile one: von Mises' 1 / sqrt(3).
SHEAR_SHARE = 0.58
#: The stop: where its rib meets it past the hub's radius, m; how far past the rib's flank its block's middle stands at
#: the travel's end, rad; the air the block keeps off the cheek and the rib off the fork, m.
STOP_OUT_M, STOP_PAST_RAD, STOP_AIR_M = 0.0025, 0.24, 0.0015
#: The air the bus span's lever keeps off the fork, and how far past the clevis pin's radius the hose's path clears, m.
LEVER_AIR_M, HOSE_CLEAR_M = 0.0025, 0.005


def _ann(r_in, r_out, z0, z1, col, at=(0.0, 0.0)):
    """Annular cylinder from `z0` to `z1` along z around `at`, a CAD solid (`primitives`)."""
    from tools.render import primitives
    outer, inner = csg_flat.circle2d(r_out, 24, at), csg_flat.circle2d(r_in, 24, at)
    return [(t, col) for t in primitives.shaped(outer, (inner,), z0, z1, 2)]


def _plate(pts, bore, z0, z1):
    """Chamfered carbon plate extruded along z with `bore` hole, a CAD solid (`primitives`)."""
    from tools.render import primitives
    return [(t, em.CARBON) for t in primitives.shaped(pts, (bore,), z0, z1, 2, PLATE_EDGE_M, PLATE_EDGE_M)]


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
    # known(a round pin's bending stress, 32 M / (pi d^3), its lever 8 mm)
    pin_bend = 32.0 * rod_f * 8.0 / (math.pi * (2e3 * PIN_R) ** 3)
    c_pin = 1e3 * lay['pin']
    c_shear = (push + 0.5 * rod_f) / (math.pi * c_pin * c_pin)
    bush_p = (push + 0.5 * rod_f) / (2.0 * c_pin * 1e3 * FORK_T)
    wide = 1e3 * WIDE_M
    cheek_s = 6.0 * (0.5 * ld['torsion'] * CHEEK_TWIST + 0.5 * own) / (1e3 * CHEEK_T * wide * wide)
    fork_s = 6.0 * (0.5 * ld['swing'] + 0.5 * ld['torsion'] * FORK_TWIST) / (1e3 * FORK_T * (wide + 4.0) ** 2)
    horn_s = 6.0 * (0.5 * own) / (HORN_DEEP_MM * HORN_WIDE_MM * HORN_WIDE_MM)
    hoop = sized.hoop_pull(own, 1e3 * stack()['gear'][0])
    pinch = next((p for p, _h in sized.PINCHES if sized.PINCH * p >= hoop), sized.PINCHES[-1][0])
    stop_f = own / (1e3 * (HUB_R + STOP_OUT_M))
    return {'crank band': sized.PINCH * pinch / hoop, 'crank pin': structural.ROD[2] / pin_bend,
            'rod buckle': euler / rod_f, 'rod carbon': structural.ROD[2] / rod_stress,
            'horn': allow / horn_s, 'cheeks': carbon / cheek_s, 'fork': carbon / fork_s,
            'clevis pins': (SHEAR_SHARE * steel) / c_shear, 'bushings': BUSH_MPA / bush_p,
            'stop': allow * 1e6 * STOP_M * LAP_M / stop_f,
            'span bend': span_least() / float(mechatronics.materials()['hoses']['bus'][4])}


@functools.lru_cache(maxsize=8)
def _pectoral_drive_cached(robot):
    """(`hc._drive`, rot_z, cx, cy, can, ring) of the left pectoral stack - slim (SLIM), the motor and the gearbox in their
    band under a cup on the motor's back, its board in that cup unless it stands apart, as the shoulder's pitch drive is
    drawn (`shoulder_mount.turning`)."""
    import numpy as np
    from tools.render import covered as cv, hip_clamped as hc
    _ = robot
    pec, st = pectoral(), stack()
    cx, cy = pec['xy']
    can, ring, r_b = st['motor'][0], st['gear'][0], st['board'][0]
    if SLIM:
        (m0, m1), (h0, r1), (g0, g1, rim) = pec['motor'], (pec['house'][0], pec['ring'][1]), pec['guard']
        split, fit = h0 + em.OUTPUT_SHARE * (r1 - h0), can + CAP_FIT_M
        board = [] if APART else em.drum(r_b, pec['board'][0], pec['board'][1], em.BOARD)
        drv = {'still': board + em.drum(can, m0, m1, em.SERVO) + em.drum(ring, h0, split, em.GEAR),
               'ring': em.drum(ring, split, r1, em.OUTPUT),
               'band': cl.turned([(m0 + hc.IN_M, can, pec['band'][2]), (m1 - hc.IN_M, can, pec['band'][2])], 0.5 * math.pi),
               'leads': [], 'guard': [(t, cv.BLACK) for t, _c in cl.turned([(g0 + cv.WALL_M, fit, rim), (g1, fit, rim)], None)],
               'lid': em.drum(rim, g0, g0 + cv.WALL_M, cv.BLACK)}
    else:
        drv = hc.drive({'board': pec['board'] + (r_b,), 'motor': pec['motor'] + (can,),
                         'gear': (pec['house'][0], pec['ring'][1], ring)},
                        pec['band'][2] - can, 0.5 * math.pi, leave=0.5 * math.pi)
    rot_z = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
    return drv, rot_z, cx, cy, can, ring


def _pectoral_drive():
    """(`hc._drive`, rot_z, cx, cy, can, ring) of the left pectoral stack."""
    from machine.body import mechatronics
    return _pectoral_drive_cached(mechatronics.ROBOT)


def pectoral_drive() -> dict[str, Any]:
    """{'still', 'ring', 'band', 'guard', 'lid', 'leads'}: the left pectoral drive's parts drawn along x, as `chest` lays them."""
    return dict(_pectoral_drive()[0])


@functools.lru_cache(maxsize=8)
def _pectoral_still_cached(robot):
    """Cached tuple of `(tri, col)` for the stationary left pectoral drive, guard, lid and mount."""
    from tools.render import shoulder_shaped as ss
    _ = robot
    drv, rot_z, cx, cy, _can, _ring = _pectoral_drive()
    tris = [((t @ rot_z) + (cx, cy, 0.0), c) for k in ('still', 'leads', 'guard', 'lid') for t, c in drv[k]]
    mount = ss.drawn() or ss.sketched()
    return tuple(tris + mount)


def pectoral_still():
    """[(tri, col)] of the stationary left pectoral drive, guard, lid and mount."""
    from machine.body import mechatronics
    return list(_pectoral_still_cached(mechatronics.ROBOT))


def crank_arm(cx, cy, c_pin, th, z0, z1, out_r):
    """Printable PAHT-CF crank arm and raised clevis boss (`over = 0.0`): known(form: the arm, its root on the band and
    its boss round the pin, m and deg)."""
    import numpy as np
    root = [(cx + (out_r - 0.001) * math.cos(th + a), cy + (out_r - 0.001) * math.sin(th + a))
            for a in np.radians(np.linspace(-34.0, 34.0, 9))]
    arm_2d = cl.filleted(leaves.hull(root + leaves.ring((float(c_pin[0]), float(c_pin[1])), PIN_R + 0.0065)))
    neck = (cx + (out_r + 0.002) * math.cos(th), cy + (out_r + 0.002) * math.sin(th))
    boss_2d = _hull((neck, PIN_R + 0.0036), ((float(c_pin[0]), float(c_pin[1])), PIN_R + 0.0055))
    return (em.rounded(arm_2d, z0, z1, em.FRAME, axis=2, r=0.0012, steps=1)
            + em.rounded(boss_2d, z0 + 0.001, Z_CRANK - 0.0056, em.FRAME, axis=2, r=0.001, steps=1))


def crank_parts(roll=0.0):
    """{'ring', 'band', 'arm', 'pin', 'rod', 'ends': tris} of the rotating crank and pushrod: known(form: the pin's
    length, the rod's ends, their races, liners and washers, m)."""
    pec = pectoral()
    drv, rot_z, cx, cy, _can, ring = _pectoral_drive()
    z0, z1, out_r = pec['crank']
    th, c_pin, h_pin, u_rod = crank_at(roll)
    ring_tris = [((t @ rot_z) + (cx, cy, 0.0), c) for t, c in drv['ring']]
    band = [((t @ rot_z) + (cx, cy, 0.0), col)
            for t, col in cl.turned([(z0, ring + BAND_FIT_M, out_r), (z1, ring + BAND_FIT_M, out_r)], th + 0.5 * math.pi)]
    arm = crank_arm(cx, cy, c_pin, th, z0, z1, out_r)
    pin = km.rod((c_pin[0], c_pin[1], z0 + 0.0005), (c_pin[0], c_pin[1], Z_CRANK + 0.0058), PIN_R, hf.STEEL)
    rod = km.rod(c_pin + 0.013 * u_rod, h_pin - 0.013 * u_rod, ROD_R, em.CARBON)
    ends = []
    for pt, ax_z in ((c_pin, 1.0), (h_pin, -1.0)):
        at, zp = (float(pt[0]), float(pt[1])), float(pt[2])
        ends += _ann(PIN_R + 0.0012, PIN_R + 0.0036, zp - 0.0045, zp + 0.0045, hf.STEEL, at)
        ends += _ann(PIN_R + 0.0004, PIN_R + 0.0012, zp - 0.0055, zp + 0.0055, POLYMER, at)
        if ax_z < 0.0:
            ends += _ann(PIN_R + 0.0004, PIN_R + 0.0018, zp - 0.0086, zp - 0.0055, hf.STEEL, at)
            ends += _ann(PIN_R + 0.0004, PIN_R + 0.0018, zp + 0.0055, zp + 0.0086, hf.STEEL, at)
        ends += km.rod(pt + ax_z * (PIN_R + 0.0036) * u_rod, pt + ax_z * 0.014 * u_rod, ROD_R, em.FRAME)
    return {'ring': ring_tris, 'band': band, 'arm': arm, 'pin': pin, 'rod': rod, 'ends': ends}


@functools.lru_cache(maxsize=16)
def _crank_and_rod_cached(robot, roll):
    """Cached tuple of `(tri, col)` for the rotating output ring, clamped crank and pushrod."""
    _ = robot
    return tuple(t for v in crank_parts(roll).values() for t in v)


def _crank_and_rod(roll=0.0):
    """[(tri, col)] of the rotating output ring, clamped crank and pushrod at `roll` deg."""
    from machine.body import mechatronics
    return list(_crank_and_rod_cached(mechatronics.ROBOT, float(roll)))


def chest(roll=0.0, right=False):
    """{name: tris} of one side's pectoral drive, mount, crank and pushrod."""
    tris = pectoral_still() + _crank_and_rod(roll)
    if right:
        tris = [((t * (-1.0, 1.0, 1.0))[::-1], col) for t, col in tris]
    return {'pectoral': tris}


def clevis_parts(lay):
    """(sock, bridge): thick PAHT-CF crossbar socket and gimbal bridge shared with `prints`: known(form: the socket's
    web (x, z) and the bridge's plate, m)."""
    from tools.render import foot
    c1, (f0, f1), (bx0, bx1), root = lay['cheek'][1], lay['fork'], lay['bridge'], lay['root']
    web_xz = cl.filleted([(0.094, f0), (0.098, f1), (root + 0.003, 0.022),
                          (root + 0.003, -0.022), (root + 0.003, -f1), (root, -f0), (root, 0.020)], r=0.0015)
    sock = [(t[:, (1, 0, 2)][::-1], col) for t, col in foot.slab(web_xz, -0.017, 0.017, em.FRAME)]
    bridge = em.rounded(_rect(-0.018, 0.018, -c1 - 0.001, c1 + 0.001),
                         bx0, bx1, em.FRAME, axis=0, r=0.002)
    return sock, bridge


@functools.lru_cache(maxsize=8)
def _parts_cached(robot):
    """Cached Stage-1 parts dict for `robot`: known(form: the fork, the cheeks, the stops, the horn, the pins and the
    lever in the sketch's frame, m)."""
    _ = robot
    lay = laid()
    (c0, c1), (f0, f1), (bx0, _bx1), root = lay['cheek'], lay['fork'], lay['bridge'], lay['root']
    bore_f = csg_flat.circle2d(lay['pin'] + BUSH_M + FIT_M, fn=24, at=(X_ABD, 0.0))
    bore_c = csg_flat.circle2d(lay['pin'] + FIT_M, fn=24, at=(X_ABD, 0.0))
    fork_tris = (_plate(cl.filleted(leaves.hull(leaves.ring((X_ABD, 0.0), HUB_R) + _rect(0.094, 0.098, -0.017, 0.017))),
                        bore_f, f0, f1)
                 + _plate(cl.filleted(leaves.hull(leaves.ring((X_ABD, 0.0), HUB_R) + _rect(root, root + 0.003, -0.017, 0.017))),
                          bore_f, -f1, -f0))
    sock, bridge = clevis_parts(lay)
    stops = []
    for deg, way in ((TRAVEL[0], -1.0), (TRAVEL[1], 1.0)):
        b = math.radians(deg) + way * (math.atan2(0.5 * STOP_M, HUB_R) + STOP_PAST_RAD)
        ca, sa = math.cos(b), math.sin(b)
        pts = [(X_ABD - r_i * sa - t_i * ca, -r_i * ca + t_i * sa)
               for r_i, t_i in ((0.0178, -0.003), (0.0225, -0.003), (0.0225, 0.003), (0.0178, 0.003))]
        stops += em.rounded(cl.filleted(pts, r=0.0005), -f0 - 0.001, -c1 - STOP_AIR_M, em.FRAME, axis=2, r=0.0004, steps=1)
    _turn, arm, _p = _torso_frame()
    h_sk = (crank_at(0.0)[2] - arm) @ _turn.T
    hx0, hy0, hz = float(h_sk[0]), float(h_sk[1]), lay['horn_z']
    cheek_pts = cl.filleted(leaves.hull(leaves.ring((X_ABD, 0.0), HUB_R - 0.001) + _rect(bx0, bx0 + 0.002, -0.016, 0.016)))
    cheeks = _plate(cheek_pts, bore_c, c0, c1) + _plate(cheek_pts, bore_c, -c1, -c0)
    stop_rib = em.rounded(_rect(X_ABD - 0.5 * STOP_M, X_ABD + 0.5 * STOP_M, -0.0225, -HUB_R + 0.001),
                           -f0 + STOP_AIR_M, -c1 + 0.001, em.FRAME, axis=2, r=0.0005)
    p_base, p_a, p_b, p_u = (0.068, -0.009), (0.034, -0.028), (0.047, -0.034), (0.042, -0.009)
    horn = [t for p2, za, zb in (
        (_hull((p_base, 0.007), (p_b, 0.007)), -c1 + 0.0005, -c0 + 0.0012),
        (_hull((p_a, 0.007), (p_b, 0.007)), hz + 0.0092, -c1 + 0.0025),
        (_hull((p_a, 0.007), (p_u, 0.0055), ((hx0, hy0), 0.0085)), hz + 0.0092, hz + 0.0165),
        (leaves.ring(p_u, 0.005), hz - 0.0145, hz + 0.0105),
        (_hull((p_u, 0.005), ((hx0, hy0), 0.0080)), hz - 0.0145, hz - 0.0092),
    ) for t in em.rounded(p2, za, zb, em.FRAME, axis=2, r=0.001)] + km.rod(
        (hx0, hy0, hz - 0.015), (hx0, hy0, hz + 0.017), PIN_R, hf.STEEL)
    lz0, lz1 = lever_z()
    pins = []
    for sgn, z_out in ((1.0, lz1), (-1.0, -f1 - 0.0015)):
        z_a, z_b = min(sgn * (c0 - 0.001), z_out), max(sgn * (c0 - 0.001), z_out)
        pins += [(t[:, (1, 2, 0)] + (X_ABD, 0.0, 0.0), col) for t, col in em.drum(lay['pin'], z_a, z_b, em.BOLT)]
        bz0, bz1 = min(sgn * f0, sgn * f1), max(sgn * f0, sgn * f1)
        pins += _ann(lay['pin'] + FIT_M, lay['pin'] + BUSH_M, bz0 + FIT_M, bz1 - FIT_M, POLYMER, (X_ABD, 0.0))
    lever = em.rounded(_rect(X_ABD - 0.008, X_ABD + 0.008, -REACH_M - 0.006, 0.008), lz0, lz1, em.FRAME, axis=2, r=0.0018)
    return {'still': tuple(fork_tris + sock + stops), 'yoke': tuple(cheeks + bridge + stop_rib + horn + lever),
            'ring': tuple(pins)}


def parts():
    """{name: tris} at the shoulder in `shoulder_laid`'s frame (`roll = 0`): 'still', 'yoke', 'ring'."""
    from machine.body import mechatronics
    return {k: list(v) for k, v in _parts_cached(mechatronics.ROBOT).items()}


def lever_z():
    """(From, to) along +z (behind) of the bus span's lever on the rear clevis pin, m."""
    f1 = laid()['fork'][1]
    return f1 + LEVER_AIR_M, f1 + 0.0100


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
def span() -> dict[str, Any]:
    """Bus hose across Stage 1's rear clevis pin (`hung`), facing across `(X_ABD, 0)` at mid-travel."""
    lay, (l0, l1) = laid(), lever_z()
    x, near = l1 + tees.FITTING[0], lay['pin'] + HOSE_CLEAR_M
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
