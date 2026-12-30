"""The upper body's printed pieces: arms, shoulders, neck and bay, as their sketches draw them.

    rows = upper_printed.rows()       # (name, 'upper', (part,), the way it grows off its bed, how many), as `prints.PIECES`
    parts = upper_printed.drawn()     # {part: [(tri, colour)]}, each in its own sketch's frame

`prints` lays them on their beds with the legs' and the trunk's; a piece takes its inks there (`prints.INKS`).
"""
import functools
import math

from machine.body import drives
from tools.render import covered as cv
from tools.render import elbow_mount as em
from tools.render import knee_loads as kl

X, Y, Z, IN, DOWN = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)
#: (name, way, count) of each printed piece of the arms, the shoulders, the neck and the torso's bay: a tube's foot or head, and the shim
#: its flange stands on, each a print. The shoulders' boards' bay's where the build bays them (`drives.board`), none where they ride
#: their own motors.
_ALL = (
    ('elbow stator band', IN, 2), ('elbow stator saddle', DOWN, 2), ('elbow rotor clamp', IN, 2),
    ('elbow cover', X, 2), ('elbow lid', X, 2), ('elbow foot', Y, 2), ('elbow shim', Y, 2), ('forearm head', DOWN, 2),
    ('forearm shim', Y, 2), ('arm head', DOWN, 2), ('arm shim', Y, 2),
    ('crossbar foot', X, 2), ('shoulder block', IN, 2), ('shoulder housing', X, 2), ('arm saddle', X, 2),
    ('shoulder guard', X, 2), ('shoulder lid', X, 2), ('clevis socket', Y, 2), ('gimbal bridge', X, 2),
    ('chest plate', (0.0, 0.0, -1.0), 1), ('pectoral cover', Z, 2), ('pectoral crank', Z, 2),
    ('torso block', X, 1), ('neck band', X, 1), ('spine foot', DOWN, 1), ('spine shim', Y, 1), ('bay puck', Z, 1),
    ('bay clamp', Y, 1), ('bay guard', Z, 1), ('bay lid', Z, 1), ('shoulder bay guard', X, 2),
    ('shoulder bay lid', X, 2), ('chest bay guard', X, 2), ('chest bay lid', X, 2),
    ('neck cheek', X, 1), ('neck crown', Y, 1), ('neck shoe', X, 1))
#: The shoulders' boards' bay's pieces and the chest's only where the build bays them.
PIECES = tuple(row for row in _ALL if not (
    row[0].startswith('shoulder bay') and drives.board('left_shoulder') is None
    or row[0].startswith('chest bay') and drives.board('left_shoulder_roll') is None))


def rows():
    """[(name, sketch, its parts there, the way it grows off its bed, how many)]: PIECES as `prints.PIECES` tells a leg's."""
    return tuple(('upper ' + name, 'upper', (name,), way, count) for name, way, count in PIECES)


@functools.lru_cache(maxsize=None)
def drawn():
    """{part: tris}: the upper body's printed parts as their sketches draw them."""
    import numpy as np
    from tools.render import boards, clamped as cl, neck_laid as nl, neck_mount as nm
    from tools.render import chest_plate as cp, elbow_hosed as eh, shoulder_mount as sm, shoulder_rolled as sr, sized
    (_sp, (_g0, g1, ring), arm_in, arm_out, _can, motor, _brd, (narrow, reach), _split, (back, x1, band), cover,
     (_face, end, outside), over, (first, _rot), swing) = em.laid()
    fit, top, low = eh.fitted(), over + em.ARM_SADDLE_M, over + em.ROTOR_AIR
    turn = cv.turned(fit[4])
    stator_b, stator_s = em.stator(motor, back, x1, band, end, outside, over, top=top, rotor=_rot, narrow=narrow, reach=reach, swing=swing)
    wall_r, waist_r = 1e-3 * sized.band(swing, 1e3 * ring, 1e3 * (g1 - first)), 1e-3 * sized.neck(1e3 * (reach + g1), 'elbow')
    rotor_c = em.clamp_band(ring, ring + wall_r, first, g1, em.SLIT)
    for a, b, r_in in [(first, g1, ring + wall_r - 0.001), (-reach, first, low)]:
        rotor_c += em.rounded(cl.filleted(cl.necked((0.0, 0.0), r_in, -(low + em.ROTOR_M), (-narrow, narrow), waist_r)),
                               a, b, em.FRAME, axis=0, r=em.SOFT_M)
    # a tube's flange stands on a shim, let into its saddle as the sketch lays it
    elbow, bottom = kl.loads('elbow'), low + em.ROTOR_M
    shims = [em.rounded(em.oval(em.flanged(tube, elbow)[2]), a, b, em.PLATE, r=em.SOFT_M)
             for tube, a, b in ((arm_in, top - em.SHIM_IN_M, top + em.ARM_SEAT_M), (arm_out, -(bottom - em.SHIM_IN_M), -(bottom + em.ARM_SEAT_M)))]
    lay_r, st_r, pec = sr.laid(), sr.stack(), sr.pectoral()
    s_still, s_turn = sm.still(), sm.turning()
    sock, bridge = sr.clevis_parts(lay_r)
    ring_p, r_bp = st_r['gear'][0], st_r['board'][0]
    p_drv = sr.pectoral_drive()
    rot_z = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
    cx, cy = pec['xy']
    z0_c, z1_c, out_c = pec['crank']
    th, c_pin, _h_pin, _u_rod = sr.crank_at(0.0)
    c_band = [((t @ rot_z) + (cx, cy, 0.0), col)
              for t, col in cl.turned([(z0_c, ring_p + sr.BAND_FIT_M, out_c), (z1_c, ring_p + sr.BAND_FIT_M, out_c)], th + 0.5 * math.pi)]
    c_arm = sr.crank_arm(cx, cy, c_pin, th, z0_c, z1_c, out_c)
    lay_n, n_still, n_nod = nl.laid(), nm.still(), nm.nodding()
    return {'elbow stator band': stator_b, 'elbow stator saddle': stator_s, 'elbow rotor clamp': rotor_c,
            'elbow cover': cv.cover(*cover, outlet=fit[4], window=boards.window(turn)),
            'elbow lid': cv.lid(cover[0], cover[2], cover[3], fit[3], fit[4]),
            'elbow foot': em.limb_seat(top + em.ARM_SEAT_M, 1.0, arm_in, 0.0, 'torx', False, kl.loads('elbow'),
                                   flange_m=em.ARM_FLANGE_M, spigot_share=em.ARM_SPIGOT_SHARE)[1],
            'forearm head': em.limb_seat(-(low + em.ROTOR_M + em.ARM_SEAT_M), -1.0, arm_out, 0.0, 'torx', False,
                                     kl.loads('elbow'), flange_m=em.ARM_FLANGE_M, spigot_share=em.ARM_SPIGOT_SHARE)[1],
            'elbow shim': shims[0], 'forearm shim': shims[1], 'arm head': s_turn['arm seat'], 'arm shim': s_turn['arm seat'],
            'crossbar foot': s_still['crossbar foot'], 'shoulder block': s_still['block'],
            'shoulder housing': s_turn['housing'], 'arm saddle': s_turn['arm saddle'],
            'shoulder guard': s_turn['guard'], 'shoulder lid': s_turn['lid'],
            'clevis socket': sock, 'gimbal bridge': bridge, 'chest plate': cp.plate(),
            'pectoral cover': [((t @ rot_z), col) for t, col in p_drv['guard']],
            'pectoral crank': c_band + c_arm,
            'torso block': nm.crossbar_block(lay_n), 'neck band': nm.neck_clamp(lay_n),
            'spine foot': n_still['spine'], 'spine shim': n_still['spine'], 'bay puck': n_still['bay'], 'bay clamp': n_still['bay clamp'],
            'bay guard': n_still['bay guard'], 'bay lid': n_still['bay lid'],
            'shoulder bay guard': [(t, cv.BLACK) for t, _c in cl.turned(
                [(0.0, r_bp + nm.BOARD_FIT_M, r_bp + cv.WALL_M + nm.BOARD_FIT_M),
                 (st_r['board'][1], r_bp + nm.BOARD_FIT_M, r_bp + cv.WALL_M + nm.BOARD_FIT_M)], None)],
            'shoulder bay lid': em.drum(r_bp + cv.WALL_M + nm.BOARD_FIT_M, 0.0, cv.WALL_M, cv.BLACK),
            'chest bay guard': [(t, cv.BLACK) for t, _c in cl.turned(
                [(0.0, r_bp + nm.BOARD_FIT_M, r_bp + cv.WALL_M + nm.BOARD_FIT_M),
                 (st_r['board'][1], r_bp + nm.BOARD_FIT_M, r_bp + cv.WALL_M + nm.BOARD_FIT_M)], None)]
            + em.drum(r_bp + cv.WALL_M + nm.BOARD_FIT_M, -cv.WALL_M, 0.0, cv.BLACK),
            'chest bay lid': em.drum(r_bp + cv.WALL_M + nm.BOARD_FIT_M, 0.0, cv.WALL_M, cv.BLACK),
            'neck cheek': n_nod['cheek'], 'neck crown': n_nod['crown'], 'neck shoe': n_nod['shoe']}
