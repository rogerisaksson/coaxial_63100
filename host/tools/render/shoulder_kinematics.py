"""Four-bar kinematics, torso frame transforms and axial stack layout for shoulder abduction."""
import functools
import math
from typing import Any

from tools.render import covered as cv, elbow_mount as em, knee_loads as kl, shoulder_laid as sl, sized

#: How far ahead of the spine the stock's chest drives' motors and gearboxes have their middles, m.
STOCK_M = 0.10901


def _set_back():
    """(how far behind the stock's place a build's chest drives stand - `[mounts] shoulder_roll` z_m -, m; whether their
    boards stand apart from them - `[boards] shoulder_roll`)."""
    from machine.body import drives, mechatronics
    return (round(STOCK_M - float(mechatronics.robot()['mounts']['shoulder_roll']['z_m']), 6),
            drives.board('left_shoulder_roll') is not None)


#: The abduction's four-bar, m and degrees: its travel, pivot and chest mount; crank, horn, rod and pin - as far back as the
#: drives BACK_M, their plane's own shape the same -; the air, plates, hub, clevis and bush; the stop, the lap and the reach;
#: the polymer's colour. APART a drive's board stands off its motor and the stack is the motor and the gearbox alone.
BACK_M, APART = _set_back()
KIND, TRAVEL, X_ABD, PEC_AT = 'shoulder', (-30.0, 95.0), 0.049, (0.0575, 0.218, 0.066 - BACK_M)
CRANK_R, Z_CRANK, HORN_R, Z_HORN, ROD_R, PIN_R = 0.056, 0.140 - BACK_M, 0.028, 0.136 - BACK_M, 0.004, 0.0055
AIR_M, CHEEK_T, FORK_T, HUB_R, WIDE_M, CLEVIS_PIN_R, BUSH_M = 0.0036, 0.0080, 0.0080, 0.0175, 0.034, 0.005, 0.001
STOP_M, LAP_M, REACH_M, POLYMER = 0.010, 0.010, 0.041, (226, 222, 206)
#: Where the four-bar is sought: the horn's lead on the middle of its swing, deg, and the pushrod's length, m, each from
#: and to; the most of the crank angle's cosine taken: past it the crank and the rod line up.
LEAD_LO, LEAD_HI, ROD_LO, ROD_HI, COS_MOST = 1.5, 3.2, 0.128, 0.134, 0.96
#: The motor band's ends in from the motor's back and the housing's face, m, together and apart; the crank's band's in
#: from the housing and the ring's end, m.
BAND_IN_M, BAND_BACK_M, BAND_FORE_M = 0.003, 0.0015, 0.001
CRANK_BACK_M, CRANK_FORE_M = 0.0015, 0.0005
#: The least walls of the guard's rim over the motor, of the motor's band and of the crank's, m.
GUARD_WALL_M, BAND_WALL_M, CRANK_WALL_M = 0.004, 0.005, 0.0045
#: The gimbal's bridge, from and to past the pitch coil's mouth, and the socket's root past the pivot, m.
BRIDGE_X0, BRIDGE_X1, ROOT_X = 0.008, 0.019, 0.0585


@functools.lru_cache(maxsize=8)
def _torso_frame_cached(robot):
    """Cached `(turn, arm, p_abd)` in `torso` for `robot`."""
    import numpy as np
    from machine.body import figure
    _ = robot
    seg = next(s for s in figure.SEGMENTS if s[0] == 'left_upper_arm')
    arm = np.array([float(v) for v in seg[3]])
    c, s = math.cos(math.radians(float(seg[4]))), math.sin(math.radians(float(seg[4])))
    turn = np.array([[-c, -s, 0.0], [-s, c, 0.0], [0.0, 0.0, -1.0]])
    return turn, arm, np.array([X_ABD, 0.0, 0.0]) @ turn + arm


def torso_frame():
    """(turn (3, 3) sketch->torso, arm (3,) pivot, p_abd (3,) Stage-1 pivot in torso)."""
    from machine.body import mechatronics
    return _torso_frame_cached(mechatronics.ROBOT)


def to_sketch(tris):
    """`tris` in `torso` mapped into `shoulder_laid`'s frame."""
    turn, arm, _p = torso_frame()
    return [((tri - arm) @ turn.T, col) for tri, col in tris]


def to_torso(tris, right=False):
    """`tris` in `shoulder_laid`'s mapped into `torso` (mirrored across x when `right`)."""
    turn, arm, _p = torso_frame()
    out = [(tri @ turn + arm, col) for tri, col in tris]
    return [((t * (-1.0, 1.0, 1.0))[::-1], col) for t, col in out] if right else out


def stack():
    """{'board', 'motor', 'gear': (radius, length)} of the pectoral drive, m: the shoulder's kind's motor and gearbox, the
    board its own kind's (`[drives.inverters]`)."""
    from machine.body import drives
    return {**sl.stack(), 'board': (float(drives.of('left_shoulder_roll')[1].board[1]), float(drives.tall('left_shoulder_roll')))}


def gap():
    """Inner z-offset of Stage 1's cheeks off the pitch axis, m."""
    lay = sl.laid()
    return lay['bore'] + sl.DRUM_M + sl.RIB_UP + AIR_M


@functools.lru_cache(maxsize=8)
def _linkage_cached(robot):
    """Solved 3D four-bar parameters between the pectoral crank and Stage 1's front horn (`torso`, m)."""
    import numpy as np
    _ = robot
    _turn, _arm, p_abd = torso_frame()
    cx0, cy0, _z0 = PEC_AT
    px, py = float(p_abd[0]), float(p_abd[1])
    phi = math.atan2(py - cy0, px - cx0)
    rolls = np.radians(np.linspace(TRAVEL[0], TRAVEL[1], 231))
    dz = Z_HORN - Z_CRANK
    best = None
    for off_deg in np.linspace(LEAD_LO, LEAD_HI, 18):
        beta0 = phi - 0.5 * math.pi - math.radians(0.5 * sum(TRAVEL)) + math.radians(off_deg)
        hx, hy = px + HORN_R * np.cos(beta0 + rolls), py + HORN_R * np.sin(beta0 + rolls)
        for length in np.linspace(ROD_LO, ROD_HI, 13):
            l_xy2 = length * length - dz * dz
            if l_xy2 <= 1e-4:
                continue
            ux, uy = hx - cx0, hy - cy0
            d = np.hypot(ux, uy)
            ca = (d * d + CRANK_R * CRANK_R - l_xy2) / (2.0 * d * CRANK_R)
            if float(np.abs(ca).max()) > COS_MOST:
                continue
            th = np.arctan2(uy, ux) - np.arccos(ca)
            if not (np.diff(th) > 1e-4).all():
                continue
            cx, cy = cx0 + CRANK_R * np.cos(th), cy0 + CRANK_R * np.sin(th)
            u_rod = np.c_[hx - cx, hy - cy, np.full_like(cx, dz)] / length
            ec = float(np.abs((u_rod * np.c_[-np.sin(th), np.cos(th), np.zeros_like(th)]).sum(axis=1)).min())
            eh = float(np.abs((u_rod * np.c_[-np.sin(beta0 + rolls), np.cos(beta0 + rolls),
                                             np.zeros_like(rolls)]).sum(axis=1)).min())
            sc = min(ec, eh)
            if best is None or sc > best[0]:
                best = (sc, float(length), float(beta0), ec, eh, float(th[0]), float(th[-1]))
    assert best is not None, 'no four-bar geometry reaches TRAVEL'
    sc, length, beta0, ec, eh, th0, th1 = best
    return {'length': length, 'beta0': beta0, 'dz': dz, 'eff': sc, 'eff_crank': ec, 'eff_horn': eh,
            'crank_span': (math.degrees(th0), math.degrees(th1))}


def linkage() -> dict[Any, Any]:
    """Solved 3D four-bar parameters between the pectoral crank and Stage 1's front horn (`torso`, m)."""
    from machine.body import mechatronics
    return dict(_linkage_cached(mechatronics.ROBOT))


def crank_at(roll=0.0):
    """(crank angle rad, crank pin (3,) in torso m, horn pin (3,) in torso m, unit rod vector (3,)) at `roll` deg."""
    import numpy as np
    lk = linkage()
    _turn, _arm, p_abd = torso_frame()
    cx0, cy0, _z0 = PEC_AT
    beta = lk['beta0'] + math.radians(roll)
    horn = np.array([float(p_abd[0]) + HORN_R * math.cos(beta), float(p_abd[1]) + HORN_R * math.sin(beta), Z_HORN])
    ux, uy = horn[0] - cx0, horn[1] - cy0
    d = math.hypot(ux, uy)
    l_xy2 = lk['length'] ** 2 - lk['dz'] ** 2
    ca = max(-1.0, min(1.0, (d * d + CRANK_R * CRANK_R - l_xy2) / (2.0 * d * CRANK_R)))
    th = math.atan2(uy, ux) - math.acos(ca)
    crank = np.array([cx0 + CRANK_R * math.cos(th), cy0 + CRANK_R * math.sin(th), Z_CRANK])
    rod = horn - crank
    return th, crank, horn, rod / float(np.linalg.norm(rod))


@functools.lru_cache(maxsize=8)
def _carried_cached(robot):
    """Cached `(ld, own, push, rod_f)` for `robot`."""
    from machine.body import drives, structural
    _ = robot
    ld = kl.loads('shoulder')
    own = structural.MARGIN * 1e3 * drives.peak('left_' + KIND)
    span_z = 2e3 * (gap() + 0.5 * CHEEK_T)          # known(both cheeks' arms off the axis, m to mm)
    twist, swing = ld['torsion'] / span_z, ld['swing'] / span_z
    push = math.hypot(twist, swing + 0.5 * ld['axial'])
    rod_f = own / (1e3 * CRANK_R * linkage()['eff_crank'])
    return ld, own, push, rod_f


def carried():
    """(Shoulder loads at margin, drive peak torque at margin N mm, clevis cheek push N, max pushrod force N)."""
    from machine.body import mechatronics
    return _carried_cached(mechatronics.ROBOT)


@functools.lru_cache(maxsize=8)
def _pectoral_cached(robot) -> dict[str, Any]:
    """Axial layout of the pectoral abduction stack in `torso` m along +z at `PEC_AT[:2]`: its board on its motor's back,
    or - APART - a cap there and the motor where it stood ('board' then the cap's own span)."""
    _ = robot
    st = stack()
    cx, cy, z0 = PEC_AT
    b0, b1 = z0, z0 + st['board'][1]
    m0, m1 = b1 + cv.WALL_M + 0.001, b1 + cv.WALL_M + 0.001 + st['motor'][1]
    slim = APART or st['board'][0] <= st['motor'][0]        # a cap, or a cup no wider than the motor's rim
    if APART:
        b0 = b1 = m0 - sl.CAP_AIR_M
    h0, h1 = m1, m1 + em.OUTPUT_SHARE * st['gear'][1]
    r0, r1 = h1, m1 + st['gear'][1]
    own = carried()[1]
    band_w = 1e-3 * sized.band(own, 1e3 * st['motor'][0], 1e3 * (h1 - m0 - BAND_IN_M))
    crank_z0, crank_z1 = r0 + CRANK_BACK_M, r1 - CRANK_FORE_M
    crank_w = 1e-3 * sized.band(own, 1e3 * st['gear'][0], 1e3 * (crank_z1 - crank_z0))
    face = b0 - cv.WALL_M - (0.0 if APART else em.ROTOR_AIR)
    rim = st['motor'][0] + max(band_w, GUARD_WALL_M)
    guard = (face, m0 + 0.001, rim) if slim else cv.span(face, m0, st['board'][0], rim)
    return {'xy': (cx, cy), 'board': (b0, b1), 'motor': (m0, m1), 'house': (h0, h1), 'ring': (r0, r1),
            'band': (m0 + BAND_BACK_M, h1 - BAND_FORE_M, st['motor'][0] + max(band_w, BAND_WALL_M)),
            'crank': (crank_z0, crank_z1, st['gear'][0] + max(crank_w, CRANK_WALL_M)), 'guard': guard}


def pectoral() -> dict[str, Any]:
    """Axial layout of the pectoral abduction stack in `torso` m along +z at `PEC_AT[:2]`."""
    from machine.body import mechatronics
    return dict(_pectoral_cached(mechatronics.ROBOT))


@functools.lru_cache(maxsize=8)
def _laid_cached(robot) -> dict[str, Any]:
    """Stage-1 clevis & gimbal layout in `shoulder_laid`'s sketch frame (`X_ABD` pivot), m."""
    _ = robot
    g, lay_s = gap(), sl.laid()
    cheek = (g, g + CHEEK_T)
    fork = (cheek[1] + AIR_M, cheek[1] + AIR_M + FORK_T)
    bridge_x = (sl.FOOT_X + lay_s['coil'][1] + sl.MOUTH_M + BRIDGE_X0,
                sl.FOOT_X + lay_s['coil'][1] + sl.MOUTH_M + BRIDGE_X1)
    root_x = X_ABD + ROOT_X
    horn_z = float(torso_frame()[1][2]) - Z_HORN
    return {'x_abd': X_ABD, 'gap': g, 'cheek': cheek, 'fork': fork, 'pin': CLEVIS_PIN_R,
            'bridge': bridge_x, 'root': root_x, 'horn_z': horn_z, 'top': lay_s['top'], 'down': lay_s['down']}


def laid() -> dict[str, Any]:
    """Stage-1 clevis & gimbal layout in `shoulder_laid`'s sketch frame (`X_ABD` pivot), m."""
    from machine.body import mechatronics
    return dict(_laid_cached(mechatronics.ROBOT))
