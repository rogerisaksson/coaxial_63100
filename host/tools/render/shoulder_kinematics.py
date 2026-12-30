"""Four-bar kinematics, torso frame transforms and axial stack layout for shoulder abduction."""
import functools
import math
from typing import Any

from machine.body import linkage as _linkage
from tools.render import covered as cv, elbow_mount as em, knee_loads as kl, shoulder_laid as sl, sized

#: The abduction's four-bar as the build tells it (`[linkage.planar] shoulder_roll`), m and degrees: its drive's axis on the chest, its
#: crank's pin's radius and its horn's, the plane its rod runs in ahead of the spine, its travel; and the pivot aside of the arm's.
ROLL = 'shoulder_roll'
AXIS, _PIVOT, CRANK_R, _CRANK_RAD, HORN_R, _HORN_RAD, Z_ROD, TRAVEL = _linkage.PLANAR[ROLL]
KIND, X_ABD = 'shoulder', 0.049
#: A rod's and a pin's radius; half a rod's eye along its pin, the liner's of it; an eye's radius; how far a pin's end stands past the eye; the
#: air; the plates, the hub, the clevis and its bush; the stop, its lap and the bus's reach, m; the polymer's colour.
ROD_R, PIN_R, EYE_M, EYE_R, PIN_PAST_M = 0.004, 0.0055, (0.0045, 0.0055), 0.0091, 0.0013
AIR_M, CHEEK_T, FORK_T, HUB_R, WIDE_M, CLEVIS_PIN_R, BUSH_M = 0.0036, 0.0080, 0.0080, 0.0175, 0.034, 0.005, 0.001
STOP_M, LAP_M, REACH_M, POLYMER = 0.010, 0.010, 0.037, (226, 222, 206)
#: The crank's band's ends in from the housing and from the ring's end; the least wall of it and of the motor's cap's rim; how far that rim
#: stands past the board, open under the cup, and laps the motor, m.
CRANK_BACK_M, CRANK_FORE_M, CRANK_WALL_M, GUARD_WALL_M, RIM_PAST_M, RIM_LAP_M = 0.0015, 0.0005, 0.0045, 0.004, 0.0005, 0.001
#: The gimbal's bridge, from and to past the pitch coil's mouth, and the socket's root past the pivot, m.
BRIDGE_X0, BRIDGE_X1, ROOT_X = 0.008, 0.019, 0.0585
#: How many places over the travel the four-bar's levers are told at.
PLACES = 126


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
    """{'board', 'motor', 'gear': (radius, length)} of the pectoral drive as the model stacks it (`skeleton.cans`), m."""
    from machine.body import drives, skeleton
    joint = 'left_' + ROLL
    cans = [(float(r), 2.0 * float(half)) for name, _rides, _at, _axis, r, half in skeleton.cans() if name == joint]
    return {**dict(zip([part for part, *_ in drives.along(joint)], cans)),
            'board': (float(drives.of(joint)[1].board[1]), float(drives.tall(joint)))}


def gap():
    """Inner z-offset of Stage 1's cheeks off the pitch axis, m."""
    lay = sl.laid()
    return lay['bore'] + sl.DRUM_M + sl.RIB_UP + AIR_M


def crank_at(roll=0.0):
    """(crank angle rad, crank pin (3,) in torso m, horn pin (3,) in torso m, unit rod vector (3,)) at `roll` deg, the model's own
    four-bar (`linkage.planar`)."""
    import numpy as np
    pin, ball, th = _linkage.planar(ROLL, roll)
    crank, horn = (np.array([*at, Z_ROD]) for at in (pin, ball))
    return th, crank, horn, (horn - crank) / float(np.linalg.norm(horn - crank))


@functools.lru_cache(maxsize=8)
def _linkage_cached(robot):
    """The four-bar's length and its levers over its travel (`torso`, m)."""
    import numpy as np
    _ = robot
    ec, eh, spun = [], [], []
    (px, py), (cx, cy) = _PIVOT[:2], AXIS
    for roll in np.linspace(TRAVEL[0], TRAVEL[1], PLACES):
        th, crank, horn, way = crank_at(float(roll))
        ec.append(abs(-way[0] * (crank[1] - cy) + way[1] * (crank[0] - cx)) / CRANK_R)
        eh.append(abs(-way[0] * (horn[1] - py) + way[1] * (horn[0] - px)) / HORN_R)
        spun.append(math.degrees(th))
    return {'length': float(np.linalg.norm(crank_at()[2] - crank_at()[1])), 'eff_crank': float(min(ec)), 'eff_horn': float(min(eh)),
            'eff': float(min(ec + eh)), 'crank_span': (spun[0], spun[-1])}


def linkage() -> dict[Any, Any]:
    """The four-bar's rod's length, m, its least levers - at the crank, at the horn, either, a share of the pin's radius -, and what its
    crank turns through, deg."""
    from machine.body import mechatronics
    return dict(_linkage_cached(mechatronics.ROBOT))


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
    """Axial layout of the pectoral abduction stack in `torso` m about AXIS, each part (from, to) ahead of the spine: its gearbox's end the
    way its mount faces (`[mounts] shoulder_roll`), its board on its motor's back in a rim no wider than the motor's own."""
    from machine.body import drives
    _ = robot
    st, way, mid = stack(), drives.toward('left_' + ROLL, 'z'), float(drives.JOINTS[ROLL][1][2])
    motor, gear, own = st['motor'][1], st['gear'][1], carried()[1]
    house, back = motor + em.OUTPUT_SHARE * gear, -(cv.WALL_M + 0.001)

    def along(a, b):
        """(From, to) ahead of the spine of what lies from `a` to `b` toward the gearbox's end off the motor's back."""
        return tuple(sorted(mid + way * (v - 0.5 * (motor + gear)) for v in (a, b)))
    crank = along(house + CRANK_BACK_M, motor + gear - CRANK_FORE_M)
    wall = 1e-3 * sized.band(own, 1e3 * st['gear'][0], 1e3 * (crank[1] - crank[0]))
    return {'xy': AXIS, 'way': way, 'board': along(back - st['board'][1], back), 'motor': along(0.0, motor), 'house': along(motor, house),
            'ring': along(house, motor + gear), 'crank': (*crank, st['gear'][0] + max(wall, CRANK_WALL_M)),
            'rim': (*along(back - st['board'][1] - RIM_PAST_M, RIM_LAP_M), st['motor'][0] + GUARD_WALL_M)}


def pectoral() -> dict[str, Any]:
    """Axial layout of the pectoral abduction stack in `torso` m along z about AXIS."""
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
    return {'x_abd': X_ABD, 'gap': g, 'cheek': cheek, 'fork': fork, 'pin': CLEVIS_PIN_R,
            'bridge': bridge_x, 'root': root_x, 'top': lay_s['top'], 'down': lay_s['down']}


def laid() -> dict[str, Any]:
    """Stage-1 clevis & gimbal layout in `shoulder_laid`'s sketch frame (`X_ABD` pivot), m."""
    from machine.body import mechatronics
    return dict(_laid_cached(mechatronics.ROBOT))
