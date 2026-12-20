"""Decimated CAD mechatronics for every coaxial humanoid drive, clamp and leaf linkage."""
import contextlib
import functools
import hashlib
import os
import threading
from typing import Any

from coaxial.graphics import clothed, drums, head_coax, mecha_links
from coaxial.graphics.lit import HARD, PAINTED
from coaxial.graphics.livery import GEAR, SERVO, TUBE, VOID
from coaxial.graphics.mecha_worn import Z0, guards_and_seats, hands_and_shoes
from coaxial.graphics.shapes import turn_about
from machine.body import figure
from machine.body.figure import CARRY_DEG, FOREARM, HIP_DROP, HIP_HALF, SHANK, THIGH, UPPER_ARM

#: The cell a mechanism's corners are joined in, m.
_GRID_M = 0.0068
_NECK_DROP = frozenset(('neck drive', 'neck ring', 'neck plate', 'cheek', 'shoe', 'neck hose',
                        'floor pipe', 'neck leads', 'crown', 'head drive', 'head ring', 'carrier'))
_NECK_LIM = frozenset(('block', 'pipes', 'head hose'))

#: A normal's components times this, rounded: one crease's two sides told apart.
_CREASE = 1.1
#: ... the cells the small moving links' and the foot's corners are joined in, m; how near the middle the clevis is kept, m.
_FINE_M, _FOOT_M, _CLEVIS_M = 0.0040, 0.0045, 0.0415


def sig():
    """Return content digest over coaxial CAD mount modules and this adapter."""
    rdir = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'tools', 'render')
    h = hashlib.sha256()
    pf = ('clamped', 'covered', 'elbow_', 'foot', 'hip_', 'knee_', 'leaves', 'leg_clamped', 'neck_',
          'robot_worn', 'shoulder_', 'trunk_clamped', 'trunk_laid', 'trunk_rods')
    own = [os.path.abspath(__file__), mecha_links.__file__]
    for path in own + [os.path.join(rdir, n) for n in sorted(os.listdir(rdir))
                                               if n.endswith('.py') and n.startswith(pf)]:
        if os.path.isfile(path):
            h.update(os.path.basename(path).encode('utf-8'))
            with open(path, 'rb') as f:
                h.update(f.read())
    return h.hexdigest()[:16]


def _cluster(tris, grid_m=_GRID_M, force_ink=None):
    """Apply coaxial livery and weld `(tri, rgb)` triangles while preserving sharp creases."""
    from coaxial.model.blocks import numpy as np
    from tools.render import robot_worn as rw
    if not tris:
        return np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 2)), np.zeros(0, np.uint32)
    painted = rw.apply_livery(tris)
    tri_arr = np.array([t for t, _c in painted], float)
    fn = np.cross(tri_arr[:, 1] - tri_arr[:, 0], tri_arr[:, 2] - tri_arr[:, 0])
    fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
    nb = np.repeat(np.rint(fn * _CREASE).astype(np.int64), 3, axis=0)
    raw = tri_arr.reshape(-1, 3)
    cols = np.repeat(np.array([c for _t, c in painted], np.int64), 3, axis=0)
    uniq, inv = np.unique(np.c_[np.rint(raw / grid_m).astype(np.int64), cols, nb], axis=0, return_inverse=True)
    corners = np.zeros((len(uniq), 3), float)
    np.add.at(corners, inv, raw)
    corners /= np.maximum(np.bincount(inv, minlength=len(uniq))[:, None], 1)
    idx = inv.reshape(-1, 3)
    idx = idx[(idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 2] != idx[:, 0])]
    idx = idx[np.linalg.norm(np.cross(corners[idx[:, 1]] - corners[idx[:, 0]],
                                      corners[idx[:, 2]] - corners[idx[:, 0]]), axis=1) > 1e-10]
    used, tri = np.unique(idx, return_inverse=True)
    corners, rgb = corners[used], uniq[used, 3:6]
    if force_ink is not None:
        ink = np.full(len(corners), force_ink, np.uint32)
    else:
        # known(form: the CAD's paints, their bytes)
        pal = {(255, 48, 200): SERVO, (196, 36, 152): GEAR, (64, 66, 68): TUBE, (24, 24, 26): VOID}
        ink = np.array([pal.get((int(r), int(g), int(b)), PAINTED | HARD | (int(r) << 16) | (int(g) << 8) | int(b))
                        for r, g, b in rgb], np.uint32)
    return corners, tri.reshape(-1, 3), np.zeros((len(corners), 2), float), ink


def _mirror(mesh):
    """Mirror `(corners, triangles, uv, materials)` across the sagittal midline `x = 0`."""
    c, t, u, m = mesh
    return c * (-1.0, 1.0, 1.0), t[:, (0, 2, 1)].copy(), u.copy(), m.copy()


def _rod_local(tris, a, b, x_ref=(1.0, 0.0, 0.0)):
    """Express `tris` in the orthonormal rod frame anchored at `a` with `+y` toward `b`."""
    from coaxial.model.blocks import numpy as np
    a_v, b_v, xr = np.asarray(a, float), np.asarray(b, float), np.asarray(x_ref, float)
    u = (b_v - a_v) / max(float(np.linalg.norm(b_v - a_v)), 1e-9)
    x = xr - float(xr @ u) * u
    x /= max(float(np.linalg.norm(x)), 1e-9)
    rot = np.column_stack([x, u, np.cross(x, u)])
    return [((t - a_v) @ rot, col) for t, col in tris]


def _elbow_frame():
    """Return `(turn_p, shift_p)` mapping `elbow_mount` coordinates to `left_upper_arm` elbow frame."""
    from coaxial.model.blocks import numpy as np
    from machine.body import drives, skeleton
    names = [p for p, *_ in drives.along('left_elbow')]
    xs = [(float(c[2][0]), c[5]) for c in skeleton.cans() if c[0] == 'left_elbow']
    way = 1.0 if xs[names.index('gear')][0] > sum(x for x, _h in xs) / len(xs) else -1.0
    mid = 0.5 * (min(way * x - h for x, h in xs) + max(way * x + h for x, h in xs))
    return np.diag([way, 1.0, -1.0]), np.array([mid, 0.0, 0.0])


def _all(named, but=(), only=None):
    """Every (triangles, colour) of `named` {name: [..]}, the names of `but` left out, or of those in `only` alone."""
    return [t for name, tris in named.items() if (name not in but if only is None else name in only) for t in tris]


@functools.cache                # a limb drawn once a process: it is handed on by its name (LIMBS)
def _trunk_links():
    """The trunk's links: the pelvis's and the cross's, its two drives, the chest's, its left crank and rod."""
    from tools.render import trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    links = tc.links()
    pair_l, pair_r = ([(t, c) for t, c in links['chest']['pair still'] if (float(t[:, 0].mean()) >= 0.0) == left]
                      for left in (True, False))
    mid = mecha_links.linked()['spine'][1] - (0.0, tl.raised(), 0.0)     # the left crank about its pin's circle
    cranks: Any = tl.cranked(0.0, 0.0)
    rod_l = _rod_local([t for (r, _p), v in tr.rods(0.0, 0.0).items() if r == 'left rod' for t in v],
                       cranks[0][2], cranks[0][1])
    return {
        'trunk_pelvis': _cluster(_all(links['pelvis'])),
        'trunk_cross': _cluster(_all(links['cross'])),
        'drive_spine': _cluster(pair_l, force_ink=SERVO),
        'drive_spine_roll': _cluster(pair_r, force_ink=SERVO),
        'trunk_chest': _cluster(_all(links['chest'], ('pair still',))),
        'crank_spine': _cluster([(t - mid, c) for t, c in _all(links['left crank'])], _FINE_M),
        'rod_spine': _cluster(rod_l, _FINE_M),
    }


@functools.cache                # a limb drawn once a process: it is handed on by its name (LIMBS)
def _neck_links():
    """The neck's and the head's links: its drives, the dorsal bay trimmed and bare, what nods and what turns."""
    import numpy as np
    from tools.render import neck_hosed as nh, neck_mount as nm, robot_worn as rw, trunk_clamped as tc
    seg_at = {s[0]: np.asarray(s[3], float) for s in figure.SEGMENTS}
    still, hosed = nm.still(low=tc.seat()), nh.posed()
    whole = dict(nm.posed(low=tc.seat()), **hosed)
    bay = {n: ts for n, ts in whole.items() if not n.endswith(' shoulder') and n not in _NECK_DROP}
    trim = [(t, c) for n, ts in bay.items() for t, c in ts if n not in _NECK_LIM or float(t[:, 1].max()) < rw.NECK_Y[0]]
    bare = _all({n: ts for n, ts in still.items() if not n.endswith(' shoulder')}, ('neck drive',)) + _all(
        hosed, only=('bay leads', 'shoulder bay', 'shoulder bay guard', 'shoulder bay lid', 'pipes'))
    nod, turn = nm.nodding(), nm.turning()
    n_off, h_off = seg_at['neck'], seg_at['neck'] + seg_at['head']
    return {
        'drive_neck': _cluster(still['neck drive'], force_ink=SERVO),
        'torso_bay_trim': _cluster(trim),
        'torso_bay_bare': _cluster(bare),
        'neck_nod': _cluster([(t - n_off, c) for t, c in _all(nod, ('head drive',))], _FINE_M),
        'drive_head': _cluster([(t - n_off, c) for t, c in nod['head drive']], _FINE_M, force_ink=SERVO),
        'head_turn': _cluster([(t - h_off, c) for t, c in _all(turn)], _FINE_M),
    }


@functools.cache                # a limb drawn once a process: it is handed on by its name (LIMBS)
def _chest_links():
    """The left pectoral with the clevis it holds, and the abduction's yoke."""
    import numpy as np
    from tools.render import robot_built as rb, shoulder_mount as sm, shoulder_rolled as sr
    seg_at = {s[0]: np.asarray(s[3], float) for s in figure.SEGMENTS}
    posed_, turn_ua, ua_off = sm.posed(0.0, 0.0), turn_about('z', 6.0), seg_at['left_upper_arm']
    clevis = rb.clip_x_min([((t * (-1.0, 1.0, -1.0)) @ turn_ua.T + ua_off, c)
                            for k in ('crossbar', 'clevis', 'span') for t, c in posed_[k]], _CLEVIS_M)
    yoke = [(t * (-1.0, 1.0, -1.0), c) for k in ('yoke', 'arbor', 'crossbar foot', 'studs', 'hub plate',
                                                 'output ring', 'block', 'coil', 'bus') for t, c in posed_[k]]
    return {'pectoral_l': _cluster(sr.chest(0.0, False)['pectoral'] + clevis), 'stage_ua_l': _cluster(yoke)}


def _forearm_tube(arm_out, at_x, face_s):
    """The left forearm's tube, from the elbow's rotor at (`at_x`, `face_s`) down to the wrist, and its sleeve there."""
    import numpy as np
    from tools.render import elbow_mount as em, mounting as m
    r_carry = turn_about('z', CARRY_DEG)
    p_top, p_bot = r_carry.T @ np.array([at_x, face_s, 0.0]), np.array([0.0, -FOREARM + 0.004, 0.0])  # known(form: the wrist's end, m)
    u_fa = (p_top - p_bot) / np.linalg.norm(p_top - p_bot)
    x_fa = np.cross(u_fa, (0.0, 0.0, 1.0))
    x_fa /= np.linalg.norm(x_fa)
    rot_fa = np.column_stack([x_fa, u_fa, np.cross(x_fa, u_fa)])
    tube = [(t @ rot_fa.T + p_bot, c) for t, c in m.prism(
        m.circle(arm_out, 32), 0.0, float(np.linalg.norm(p_top - p_bot)), em.CARBON)]
    return tube + m.prism(m.circle(arm_out + 0.0022, 32), -FOREARM + 0.002, -FOREARM + 0.014, em.CARBON)  # known(form: the sleeve, m)


@functools.cache                # a limb drawn once a process: it is handed on by its name (LIMBS)
def _arm_links():
    """The left arm's links: the shoulder's drive and what turns with it, the coaxial elbow's drive, stator and rotor, the
    forearm."""
    import numpy as np
    from tools.render import elbow_mount as em, mounting as m, shoulder_mount as sm, shoulder_rolled as sr
    sm_turn, (turn_p, shift_p) = sm.turning(), _elbow_frame()
    _still_parts, _gear, arm_in, arm_out = em.stack()
    over = em.laid()[12]
    face_t = over + em.ARM_SADDLE_M + em.ARM_SEAT_M
    face_s = -(over + em.ROTOR_AIR + em.ROTOR_M + em.ARM_SEAT_M) - em.ARM_FLANGE_M
    at_x = float(shift_p[0] * turn_p[0, 0])
    ua_tube = m.prism(m.circle(arm_in, 32, (at_x, 0.0)), face_t + em.ARM_FLANGE_M - UPPER_ARM,
                       -sr.laid()['down'] - em.ARM_FLANGE_M, em.CARBON)
    det_p = int(np.linalg.det(turn_p))

    def placed(tris):
        return [(((t + shift_p) @ turn_p)[::det_p], c) for t, c in tris]
    whole, cab, still, turning = em.bodies(flex=0.0, hosed=False)
    still_at, electric = placed(still), (em.SERVO, em.GEAR, em.BOARD)
    return {
        'drive_shoulder_l': _cluster([(t * (-1.0, 1.0, -1.0), c) for t, c in sm_turn['drive']], force_ink=SERVO),
        'shoulder_l': _cluster([(t * (-1.0, 1.0, -1.0), c) for t, c in _all(sm_turn, ('drive',))] + ua_tube),
        'drive_elbow_l': _cluster([tc for tc in still_at if tc[1] in electric], force_ink=SERVO),
        'elbow_stator_l': _cluster([tc for tc in still_at if tc[1] not in electric] + placed(cab)),
        'elbow_rotor_l': _cluster(placed(whole[len(still):len(whole) - len(turning)] + turning)),
        'forearm_l': _cluster(_forearm_tube(arm_out, at_x, face_s)),
    }


@functools.cache                # a limb drawn once a process: it is handed on by its name (LIMBS)
def _hip_links():
    """The left hip's links: its three drives and what each turns, the thigh."""
    from tools.render import hip_clamped as hc
    links = hc.links()
    return {
        'drive_hip_yaw_l': _cluster(links['pelvis']['yaw still'], force_ink=SERVO),
        'hip_pelvis_l': _cluster(_all(links['pelvis'], ('yaw still',))),
        'drive_hip_roll_l': _cluster(links['yaw']['roll still'], force_ink=SERVO),
        'hip_yaw_l': _cluster(_all(links['yaw'], ('roll still',))),
        'drive_hip_l': _cluster(links['roll']['pitch still'], force_ink=SERVO),
        'hip_roll_l': _cluster(_all(links['roll'], ('pitch still',))),
        'thigh_l': _cluster(_all(links['thigh'])),     # its hoses hung: `hoses`
    }


def _heel_bar():
    """The heel's bar where the leg's sketch lays none: a horn either side of the rods' balls, a shaft through."""
    from machine.body import skeleton
    from tools.render import clamped as cl, elbow_mount as em, foot as ft_mod, knee_mount as km, leaves, leg_clamped as lc
    (_bx, yh, zh), far = skeleton.rod('left_', next(iter(leaves.KINDS)))[4], lc.ARM_X - lc.AIR
    horn = leaves.hull(leaves.ring((yh, zh), lc.HORN_M) + [(-SHANK + s * lc.BOSS_M, z) for s in (1.0, -1.0)
                                                           for z in (-skeleton.CROSS[2], ft_mod.PILLAR_M - skeleton.CROSS[2])])
    return (em.rounded(cl.filleted(horn), -lc.HORN_X, lc.HORN_X, lc.STEEL, axis=0, r=0.001, steps=1)
            + km.rod((-far, yh, zh), (far, yh, zh), leaves.SHAFT_M, lc.STEEL))


@functools.cache                # a limb drawn once a process: it is handed on by its name (LIMBS)
def _leg_links():
    """The left leg's links under the hip: the twin-calf knee's drives and stator, the shank, its levers and leaves, the keel
    foot bare."""
    from machine.body import skeleton
    from tools.render import knee_clamped as kc, knee_loads as kl, leaves, leg_clamped as lc
    (_kp, _cab, still, turning), shank = kc.bodies(flex=0.0, ahead=kl.stated()), lc.shank()
    footed = ('foot', 'plate', 'soles', 'heel bar', 'bands', 'lugs')
    fixed = _all({n: ts for n, ts in shank.items() if not n.startswith('leaf ')}, footed)
    levers = {kind: [(t - mecha_links.linked()['left_' + kind][1], c) for part in lc.lever(kind)[:2] for t, c in part]
              for kind in leaves.KINDS}                      # each crank's band and lug about its pin's circle
    sole = [tc for k in footed[:3] for tc in shank[k]] + list(shank.get('heel bar', ()) or _heel_bar())
    leaf_a, leaf_r = (_rod_local(shank['leaf ' + kind], skeleton.rod('left_', kind)[4], skeleton.rod('left_', kind)[2])
                      for kind in ('ankle', 'ankle_roll'))
    return {
        'drive_knee_l': _cluster(still['knee drive'], force_ink=SERVO),
        'knee_stator_l': _cluster(_all(still, ('knee drive',))),
        'drive_ankle_l': _cluster(turning['pitch drive'], force_ink=SERVO),
        'drive_ankle_roll_l': _cluster(turning['roll drive'], force_ink=SERVO),
        'shank_l': _cluster(_all(turning, ('pitch drive', 'roll drive')) + fixed),
        'lever_ankle_l': _cluster(levers['ankle'], _FINE_M),
        'lever_ankle_roll_l': _cluster(levers['ankle_roll'], _FINE_M),
        'leaf_ankle_l': _cluster(leaf_a, _FINE_M),
        'leaf_ankle_roll_l': _cluster(leaf_r, _FINE_M),
        'foot_bare_l': _cluster([(t + (0.0, SHANK, 0.0), c) for t, c in sole], _FOOT_M),
    }


#: The links by the limb they are drawn with, in the order the whole lays them: none asks anything of another.
LIMBS = {'trunk': _trunk_links, 'neck': _neck_links, 'chest': _chest_links, 'arm': _arm_links, 'hip': _hip_links,
         'leg': _leg_links}


def whole_at():
    """Where the links are kept, all of them, for these sources."""
    return os.path.join(head_coax.CACHE_DIR, head_coax.MECHA_NPZ % sig())


def limb_at(name):
    """Where the links of the limb `name` stand till the whole is laid: what a process drew for another (`laid`)."""
    return os.path.join(head_coax.CACHE_DIR, head_coax.MECHA_NPZ % ('%s_%s' % (sig(), name)))


def _read(path):
    """`{key: (corners, triangles, uv, materials)}` of the links kept at `path`."""
    from coaxial.model.blocks import numpy as np
    with np.load(path, allow_pickle=False) as data:
        return {k[:-2]: (data[k], data[k[:-2] + '_t'], data[k[:-2] + '_u'], data[k[:-2] + '_m'])
                for k in data.files if k.endswith('_c')}


def _written(path, got):
    """The links `got` kept at `path`, whole or not at all."""
    from coaxial.model.blocks import numpy as np
    os.makedirs(head_coax.CACHE_DIR, exist_ok=True)
    arrays: dict[str, Any] = {k + suf: arr for k, vals in got.items() for suf, arr in zip(('_c', '_t', '_u', '_m'), vals)}
    tmp = head_coax.WRITTEN_NPZ % (path, os.getpid(), threading.get_ident())
    try:
        np.savez(tmp, **arrays)
        try:
            os.replace(tmp, path)
        except PermissionError:
            if not os.path.isfile(path):
                raise
    finally:
        with contextlib.suppress(OSError):
            if os.path.exists(tmp):
                os.remove(tmp)


def _limb(name, draw):
    """The links of the limb `name`: as a process drew them for this one, else drawn by `draw` here."""
    at = limb_at(name)
    return _read(at) if os.path.isfile(at) else draw()


def laid(name):
    """The links of the limb `name` drawn and kept for the process that lays the whole: once a process."""
    _written(limb_at(name), LIMBS[name]())


@functools.lru_cache(maxsize=1)
def meshes():
    """Return `{key: (corners, triangles, uv, materials)}` for all Robot 2.0 CAD links, cached on disk: each limb's read
    where a process drew it (`laid`), drawn here where none did."""
    path = whole_at()
    if os.path.isfile(path):
        return _read(path)
    got = {**_limb('trunk', _trunk_links), **_limb('neck', _neck_links), **_limb('chest', _chest_links),
           **_limb('arm', _arm_links), **_limb('hip', _hip_links), **_limb('leg', _leg_links)}
    _written(path, got)
    for at in map(limb_at, LIMBS):                  # another process may read one this moment: its own to take away
        with contextlib.suppress(OSError):
            os.remove(at)
    return got


#: The cranks' and the rods' frames as the robot moves (`mecha_links`): each linkage closed on its pins.
posed = mecha_links.posed


def _trunk_parts(m, bare, empty):
    """The trunk's and the neck's parts of the meshes `m`: the pelvis's end, the cross, the chest and its drives, the cranks
    and rods posed, the dorsal bay - `bare` whole, else trimmed, the neck's drive not drawn."""
    from tools.render import trunk_laid as tl
    j_tr, off_tr = tuple(float(v) for v in tl.joint()[0]), (0.0, tl.raised(), 0.0)
    return [
        ('coax_trunk_pelvis', 'pelvis', (), j_tr, 0.0, m['trunk_pelvis']),
        ('coax_trunk_cross', 'spine', (), off_tr, 0.0, m['trunk_cross']),
        ('drive_spine', 'torso', (), off_tr, 0.0, m['drive_spine']),
        ('drive_spine_roll', 'torso', (), off_tr, 0.0, m['drive_spine_roll']),
        ('coax_trunk_chest', 'torso', (), off_tr, 0.0, m['trunk_chest']),
        ('coaxcrank_spine', '*', (), Z0, 0.0, m['crank_spine']),
        ('coaxcrank_spine_roll', '*', (), Z0, 0.0, _mirror(m['crank_spine'])),
        ('coaxrod_spine', '*', (), Z0, 0.0, m['rod_spine']),
        ('coaxrod_spine_roll', '*', (), Z0, 0.0, _mirror(m['rod_spine'])),
        ('coax_torso_bay', 'torso', (), Z0, 0.0, m['torso_bay_bare'] if bare else m['torso_bay_trim']),
        ('drive_neck', 'torso', (), Z0, 0.0, m['drive_neck'] if bare else empty),
    ]


def _side_parts(m, side, sgn):
    """A `side`'s parts of the meshes `m`, the right's the left's mirrored: the shoulder, the arm, the hip and the leg."""
    def pick(key):
        return m[key] if sgn > 0.0 else _mirror(m[key])
    ua_seg = next(s for s in figure.SEGMENTS if s[0] == side + '_upper_arm')
    hip_at, el_at, kn_at = (HIP_HALF * sgn, -HIP_DROP, 0.0), (0.0, -UPPER_ARM, 0.0), (0.0, -THIGH, 0.0)
    ua, fa, hy, hr, th, sh = (side + s for s in ('_upper_arm', '_forearm', '_hip_yaw', '_hip_roll', '_thigh', '_shank'))
    out: list[Any] = [
        ('stage_' + ua, 'torso', (), ua_seg[3], ua_seg[4], pick('stage_ua_l')),
        ('coax_' + side + '_elbow', ua, ((side + '_elbow', 'x', -1),), el_at, 0.0, pick('elbow_rotor_l'))]
    return out + [(nm % side, par, (), off, 0.0, pick(key)) for nm, par, off, key in (
        ('coax_%s_pectoral', 'torso', Z0, 'pectoral_l'), ('drive_%s_shoulder', ua, Z0, 'drive_shoulder_l'),
        ('coax_%s_shoulder', ua, Z0, 'shoulder_l'), ('drive_%s_elbow', ua, el_at, 'drive_elbow_l'),
        ('coax_%s_elbow_stator', ua, el_at, 'elbow_stator_l'), ('coax_%s_forearm', fa, Z0, 'forearm_l'),
        ('drive_%s_hip_yaw', 'pelvis', hip_at, 'drive_hip_yaw_l'), ('coax_%s_hip_pelvis', 'pelvis', hip_at, 'hip_pelvis_l'),
        ('drive_%s_hip_roll', hy, Z0, 'drive_hip_roll_l'), ('coax_%s_hip_yaw', hy, Z0, 'hip_yaw_l'),
        ('drive_%s_hip', hr, Z0, 'drive_hip_l'), ('coax_%s_hip_roll', hr, Z0, 'hip_roll_l'),
        ('coax_%s_thigh', th, Z0, 'thigh_l'), ('drive_%s_knee', th, kn_at, 'drive_knee_l'),
        ('coax_%s_knee_stator', th, kn_at, 'knee_stator_l'), ('drive_%s_ankle', sh, Z0, 'drive_ankle_l'),
        ('drive_%s_ankle_roll', sh, Z0, 'drive_ankle_roll_l'), ('coax_%s_shank', sh, Z0, 'shank_l'),
        ('coaxrod_%s_ankle', '*', Z0, 'leaf_ankle_l'), ('coaxrod_%s_ankle_roll', '*', Z0, 'leaf_ankle_roll_l'),
        ('coaxcrank_%s_ankle', '*', Z0, 'lever_ankle_l'),
        ('coaxcrank_%s_ankle_roll', '*', Z0, 'lever_ankle_roll_l'),
    )]


def parts(bare=False, dressed=False, liked: Any = None):
    """Return `[(name, parent, joints, offset, rest, mesh)]` of the full Robot 2.0 build."""
    from coaxial.model.blocks import numpy as np
    m = meshes()
    empty: Any = (np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 2)), np.zeros(0, np.uint32))
    seg_meshes: dict[str, Any] = {s[0]: empty for s in figure.SEGMENTS}
    if bare:
        seg_meshes['head'] = head_coax.bare_mesh()
        seg_meshes['left_foot'] = m['foot_bare_l']
        seg_meshes['right_foot'] = _mirror(m['foot_bare_l'])
    out: list[Any] = [(s[0], s[1], s[2], s[3], s[4], seg_meshes[s[0]]) for s in figure.SEGMENTS]
    out += [(n, p, j, at, 0.0, empty) for n, p, j, at, _ms in drums.stages()]
    out += _trunk_parts(m, bare, empty)
    if bare:
        out += [('coax_neck_nod', 'neck', (), Z0, 0.0, m['neck_nod']),
                ('drive_head', 'neck', (), Z0, 0.0, m['drive_head']),
                ('coax_head_turn', 'head', (), Z0, 0.0, m['head_turn'])]
    else:
        at = {s: np.array(p) for s, (p, _t) in figure.frames({}, Z0, figure.IDENT).items()}
        out += head_coax.terminal_parts(at['torso'], at['neck'], at['head'], dressed=bool(dressed and liked))
    out += _side_parts(m, 'left', 1.0) + _side_parts(m, 'right', -1.0) + hands_and_shoes(bare, liked)
    if not bare:
        out += guards_and_seats(out, liked)
    if dressed and liked and not bare:
        return clothed.dressed(out, liked, pose_fn=posed)
    return out
