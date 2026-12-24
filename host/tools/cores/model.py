"""The robot's figure's physics as static arrays: a link a degree of freedom, from the compiled figure.

    python tools/cores/model.py --write     # wbc/inc/wbc_model.h, wbc/src/wbc_model.c
    rows = model.links()                    # what the C holds, a dict a link

Link 0 is the robot's pelvis, floating; each hinge after it a link in MuJoCo's order: its parent link,
its frame at rest in the parent's (R, p), its screw in its own frame (w, v), the mass it
carries (nothing for the first joint of a body with two), its centre and its inertia about it,
the rotor's armature, its stops, its spring and damper, whether a drive turns it, a stop holds it
or nothing does, the drive's clamp, peak and kt, the drive it shares its rods with. The soles'
points, the knees, the trunk, the robot's mass and the master insert's buffers (`wbc.Body`'s) go with them. The robot's chain is the
body form of the product of exponentials, T = T_parent X exp([S] q); the firmware runs it (`wbc/`), MuJoCo stays the reference
(tests/test_wbc_core.py).
"""
from contextlib import suppress
import hashlib
import importlib
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.cores import ROBOT_VAR

if __name__ == '__main__' and '--write' in sys.argv:
    os.environ.pop(ROBOT_VAR, None)

import numpy as np

from tools import REPO

WBC = os.path.join(REPO, 'wbc')
HEADER = os.path.join(WBC, 'inc', 'wbc_model.h')
SOURCE = os.path.join(WBC, 'src', 'wbc_model.c')
#: Another build's render in the build directory: its robot, its text's digest.
RENDERED = 'wbc_model_%s_%s.c'
NOTICE = 'its figure as static arrays: written by host/tools/cores/model.py, not by hand.'

#: A link's kind, as the C reads it.
FREE, DRIVEN, HELD = 0, 1, 2
LOOP_KEYS = (
    ('MU', 'mu'), ('MARGIN_M', 'margin_m'), ('SLACK', 'slack'),
    ('HEIGHT_BAND', 'height_band_m_s2'), ('LIMIT_S', 'limit_s'), ('STOP_RAD', 'stop_rad'),
    ('CONTACT_K', 'contact_1_s'), ('HELD_K', 'held_1_s'), ('CLAMP_SHARE', 'clamp_share'),
    ('NEAR', 'near'), ('TURN_KP', 'turn_1_s2'), ('TURN_KD', 'turn_1_s'),
    ('POSTURE_KP', 'posture_1_s2'), ('POSTURE_KD', 'posture_1_s'),
    ('SWING_KP', 'swing_1_s2'), ('SWING_KD', 'swing_1_s'), ('MOMENTUM_K', 'momentum_1_s'),
    ('TURN_W', 'turn_w'), ('MOMENTUM_W', 'momentum_w'), ('POSTURE_W', 'posture_w'),
    ('TORQUE_W', 'torque_w'), ('FORCE_W', 'force_w'), ('HEIGHT_W', 'height_w'),
    ('FOLD_W', 'fold_w'),
    ('EDGE_M', 'edge_m'), ('YAW_M', 'yaw_m'), ('DAMP', 'damp'),
    ('W_COM', 'w_com'), ('W_TURN', 'w_turn'), ('W_SWING', 'w_swing'),
    ('W_KNEE', 'w_knee'), ('W_POSTURE', 'w_posture'), ('W_HEIGHT', 'w_height'),
    ('W_MOMENT', 'w_moment'), ('W_FOLD', 'w_fold'), ('W_STOP', 'w_stop'),
    ('W_PART', 'w_part'), ('W_AIR', 'w_air'), ('W_PIN', 'w_pin'), ('W_KEEP', 'w_keep'),
    ('W_STILL', 'w_still'),
)


def rotation(quat):
    """The 3x3 of a MuJoCo quaternion (w, x, y, z)."""
    w, x, y, z = (float(c) for c in quat)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def inertia(m, body):
    """A body's inertia about its centre in its own frame's axes: xx, xy, xz, yy, yz, zz - R diag(I) R' summed over
    the principal axes in their order, the same bits under any BLAS's kernels (numpy's 3x3 products took them)."""
    r, d = rotation(m.body_iquat[body]), [float(v) for v in m.body_inertia[body]]
    return np.array([(r[i, 0] * d[0] * r[j, 0] + r[i, 1] * d[1] * r[j, 1]) + r[i, 2] * d[2] * r[j, 2]
                     for i, j in zip(*np.triu_indices(3))])


def _under(m, body, root):
    """Whether `body` is `root` or hangs of it."""
    while body and body != root:
        body = int(m.body_parentid[body])
    return body == root


def _link(m, j, final, kind):
    """What joint `j`'s link is of itself, its place in the chain aside: the inertia its body's where `final`, its last."""
    body, dof = int(m.jnt_bodyid[j]), int(m.jnt_dofadr[j])
    return {'name': m.joint(j).name, 'body': body, 'frame': final,
            'armature': float(m.dof_armature[dof]),
            'stop': _stop(m, j),
            'passive': (float(m.jnt_stiffness[j]), float(m.dof_damping[dof]),
                        float(m.qpos_spring[m.jnt_qposadr[j]])),
            'about': inertia(m, body) if final else np.zeros(6),
            'mass': float(m.body_mass[body]) if final else 0.0,
            'com': np.array(m.body_ipos[body], float) if final else np.zeros(3),
            'kind': kind, 'clamp': 0.0, 'peak': 0.0, 'kt': 0.0, 'pair': 0}


def _hinged(m, j, parent, first):
    """Joint `j`'s link in the chain: its `parent`, its frame in the parent's - its body's where it is the body's `first`
    joint -, its screw."""
    body = int(m.jnt_bodyid[j])
    a, c = np.array(m.jnt_axis[j], float), np.array(m.jnt_pos[j], float)
    return {'parent': parent, 'R': rotation(m.body_quat[body]) if first else np.eye(3),
            'p': np.array(m.body_pos[body], float) if first else np.zeros(3), 'S': np.concatenate([a, np.cross(c, a)])}


def links(b=None):
    """The links, link 0 the pelvis: {name, parent, R, p, S, about, mass, com, armature, stop,
    passive (k, d, rest), kind, clamp, peak, kt, pair, body, frame} - `frame` where the link's
    frame is its MuJoCo body's (its last joint); `pair` the link it shares its rods with plus
    one, negative on the second of the two, 0 alone."""
    mujoco = importlib.import_module('mujoco')
    if b is None:
        from machine.stack import wbc
        b = wbc.Body()
    m = b.m
    pelvis = m.body('pelvis').id
    act, held = [int(d) for d in b.act], [int(d) for d in b.held]
    rows, last = [], {}
    for body in (body for body in range(m.nbody) if _under(m, body, pelvis)):
        first = int(m.body_jntadr[body])
        joints = range(first, first + int(m.body_jntnum[body]))
        for k, j in enumerate(joints):
            final, dof = k == len(joints) - 1, int(m.jnt_dofadr[j])
            row = _link(m, j, final, DRIVEN if dof in act else HELD if dof in held else FREE)
            if dof in act:
                i = act.index(dof)
                row.update(clamp=float(b.clamp[i]), peak=float(b.wep[i]), kt=float(b.kt[i]))
            if body == pelvis:
                assert m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE and final
                row.update(parent=-1, R=np.eye(3), p=np.zeros(3), S=np.zeros(6))
            else:
                assert m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE
                assert dof == 5 + len(rows)
                row.update(_hinged(m, j, last[int(m.body_parentid[body])] if k == 0 else len(rows) - 1, k == 0))
            rows.append(row)
            last[body] = len(rows) - 1
    for p, r in b.pairs:
        one, two = act[p] - 5, act[r] - 5
        rows[one]['pair'], rows[two]['pair'] = two + 1, -(one + 1)
    return rows


def _stop(m, j):
    """A joint's stops, rad: the model's (`drives.TRAVEL`), else none."""
    return tuple(float(x) for x in m.jnt_range[j]) if m.jnt_limited[j] else None


def _nums(xs, per=6, indent='   '):
    xs = [repr(float(x)) for x in xs]
    lines = [', '.join(xs[i:i + per]) for i in range(0, len(xs), per)]
    return (',\n' + indent).join(lines)


def _ints(name, xs):
    return 'const int %s = {%s};' % (name, ', '.join(str(int(x)) for x in xs))


def _flat(name, rows, cell):
    return 'const double %s[WBC_LINKS] = {\n   %s};' % (name, _nums([cell(r) for r in rows]))


def _table(name, width, rows, cells):
    body = ',\n'.join('  /* %s */\n  {%s}' % (r['name'], _nums(cells(r))) for r in rows)
    return 'const double %s[WBC_LINKS][%d] = {\n%s\n};\n' % (name, width, body)


def standing(b):
    """(base, q) of the robot's stand on the floor: the pelvis's frame (R by rows, then p) and the
    hinges' rad, as test_wbc_core's standing state."""
    from machine.body import figure
    from machine.world import physics
    from machine.stack import wbc
    world = physics.World()
    world.reset(figure.stand(), turn=figure.rested(1.0, 0.0))
    s = wbc.sense(b, world.data.qpos, world.data.qvel)
    low = min(float(f['pts'][:, 1].min()) for f in s['feet'])
    world.reset(figure.stand(), where=(0.0, 1.0 - low, 0.0), turn=figure.rested(1.0, 0.0))
    wbc.sense(b, world.data.qpos, world.data.qvel)
    qpos = b.d.qpos
    w, x, y, z = qpos[3:7]
    r = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
         2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
         2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]
    return r + list(qpos[:3]), list(qpos[7:7 + b.n - 6])


#: What the header declares of the source: each array and constant, and what it is.
DECLARED = (
    'extern const int    wbc_parent[WBC_LINKS];   /**< a link\'s parent; -1, the world, under the pelvis */',
    'extern const double wbc_x[WBC_LINKS][12];    /**< its frame at rest in the parent\'s: R by rows, then p */',
    'extern const double wbc_s[WBC_LINKS][6];     /**< its screw in its own frame, (w, v) */',
    'extern const double wbc_mass[WBC_LINKS];     /**< the mass it carries, kg */',
    'extern const double wbc_com[WBC_LINKS][3];   /**< its centre, in its frame */',
    'extern const double wbc_about[WBC_LINKS][6]; /**< its inertia about it, its frame\'s axes: xx, xy, xz, yy, yz, zz */',
    'extern const double wbc_armature[WBC_LINKS]; /**< the rotor\'s through the box, kg m^2 */',
    'extern const double wbc_stop[WBC_LINKS][2];  /**< its stops, rad; lo > hi: none */',
    'extern const double wbc_passive[WBC_LINKS][3]; /**< its spring N m/rad, damper N m s/rad, rest rad */',
    'extern const int    wbc_kind[WBC_LINKS];     /**< free, driven or held */',
    'extern const double wbc_clamp[WBC_LINKS];    /**< its drive\'s clamp, N m; 0 undriven */',
    'extern const double wbc_peak[WBC_LINKS];     /**< its drive\'s peak at its board\'s amps, N m */',
    'extern const double wbc_kt[WBC_LINKS];       /**< its drive\'s N m an ampere at the joint */',
    'extern const int    wbc_pair[WBC_LINKS];     /**< the link sharing its rods + 1, negative on the second; 0 alone */',
    'extern const int    wbc_driven[WBC_DRIVEN];  /**< the drives\' links, in the drives\' order */',
    'extern const int    wbc_held[WBC_HELD];      /**< the held joints\' links */',
    'extern const int    wbc_sole[2];             /**< the feet\'s links, left and right */',
    'extern const int    wbc_knee[2];             /**< the knees\' links */',
    'extern const int    wbc_buffer_link[WBC_BUFFERS]; /**< the master insert\'s buffers: each one\'s link */',
    'extern const double wbc_buffer_stop[WBC_BUFFERS][2]; /**< its stop rad and side, 1 a low end */',
    'extern const double wbc_buffer[4];           /**< their width rad, stiffness 1/s^2, damping 1/s, reach s */',
    'extern const double wbc_loop[WBC_LOOP];      /**< [gait.loop] gains, bounds and weights */',
    'extern const int    wbc_trunk;               /**< the trunk\'s link */',
    'extern const double wbc_sole_at[3];          /**< a sole\'s middle, in its foot\'s frame */',
    'extern const double wbc_sole_corner[4][3];   /**< its corners */',
    'extern const double wbc_total_mass;          /**< kg */',
    'extern const double wbc_gravity[3];          /**< m/s^2, world frame */',
    'extern const double wbc_stand_base[12];     /**< the robot\'s stand: the pelvis\'s frame, R by rows, then p */',
    'extern const double wbc_stand_q[WBC_N - 6]; /**< and the hinges\' angles, rad */',
    'extern const char *const wbc_name[WBC_LINKS]; /**< the joint\'s name */',)


def _header(rows, driven, held, b):
    """wbc_model.h's text: the model's sizes, its kinds, its loop's places and what the source holds."""
    return '\n'.join([
        '/** wbc_model.h - %s */' % NOTICE,
        '#ifndef WBC_MODEL_H', '#define WBC_MODEL_H', '',
        '/** Links, link 0 the floating pelvis; the robot\'s degrees of freedom, 6 of them the pelvis\'s:',
        '    link k > 0 is u[5 + k]; the drives and the held joints, as links. */',
        '#define WBC_LINKS %d' % len(rows),
        '#define WBC_N %d' % (5 + len(rows)),
        '#define WBC_DRIVEN %d' % len(driven),
        '#define WBC_HELD %d' % len(held),
        '#define WBC_BUFFERS %d' % len(b.buffers[0]),
        '#define WBC_LOOP %d' % len(LOOP_KEYS), '',
        '/** The world\'s gravity, m/s^2, down its y: -wbc_gravity[1] where a constant is asked. */',
        '#define WBC_GRAVITY %r' % float(-b.m.opt.gravity[1]), '',
        '/** A link\'s kind (wbc_kind). */',
        '#define WBC_FREE %d' % FREE, '#define WBC_IS_DRIVEN %d' % DRIVEN,
        '#define WBC_IS_HELD %d' % HELD, '',
        '/** Whole-body loop table indices (wbc_loop). */',
        *['#define WBC_LOOP_%s %d' % (c_name, i) for i, (c_name, _) in enumerate(LOOP_KEYS)], '',
        *DECLARED, '',
        '#endif', ''])


def _each(name, rows, cells):
    """The table `name` of `rows`, a line a row of its numbers (`cells` of it)."""
    return 'const double %s = {\n  %s};' % (name, ',\n  '.join('{%s}' % _nums(cells(r)) for r in rows))


def render(rows, b, stand=None):
    """(header, source) for `rows`, the robot's `wbc.Body`'s."""
    from machine.body import gait
    stand = stand or standing(b)
    loop_g = gait.table('loop')
    names = [r['name'] for r in rows]
    driven = [names.index(wbc_name) for wbc_name in _driven(b)]
    held = [k for k, r in enumerate(rows) if r['kind'] == HELD]
    buffers, buffer = b.buffers
    header = _header(rows, driven, held, b)
    source = '\n'.join([
        '/** wbc_model.c - %s */' % NOTICE,
        '#include "wbc_model.h"', '',
        'const double wbc_gravity[3] = {%s};' % _nums(b.m.opt.gravity),
        'const double wbc_stand_base[12] = {%s};' % _nums(stand[0]),
        'const double wbc_stand_q[WBC_N - 6] = {\n  %s};' % _nums(stand[1]),
        'const double wbc_total_mass = %r;' % float(b.mass), '',
        _ints('wbc_parent[WBC_LINKS]', [r['parent'] for r in rows]),
        _ints('wbc_kind[WBC_LINKS]', [r['kind'] for r in rows]),
        _ints('wbc_pair[WBC_LINKS]', [r['pair'] for r in rows]),
        _ints('wbc_driven[WBC_DRIVEN]', driven),
        _ints('wbc_held[WBC_HELD]', held),
        _ints('wbc_sole[2]', [names.index(s) for s in _soles(b, names)]),
        _ints('wbc_knee[2]', [names.index(s) for s in ('left_knee', 'right_knee')]),
        _ints('wbc_buffer_link[WBC_BUFFERS]', [driven[i] for i, _s, _d in buffers]),
        _each('wbc_buffer_stop[WBC_BUFFERS][2]', buffers, lambda buffer: buffer[1:]),
        'const double wbc_buffer[4] = {%s};' % _nums(buffer),
        'const double wbc_loop[WBC_LOOP] = {\n   %s};' % _nums([loop_g[k] for _, k in LOOP_KEYS]),
        'const int wbc_trunk = %d;' % names.index(_last_joint(b, 'torso')), '',
        'const double wbc_sole_at[3] = {%s};' % _nums(b.sole),
        _each('wbc_sole_corner[4][3]', b.corners, list), '',
        'const char *const wbc_name[WBC_LINKS] = {\n  %s};' % (',\n  '.join('"%s"' % s for s in names)),
        '', _flat('wbc_mass', rows, lambda r: r['mass']),
        _flat('wbc_armature', rows, lambda r: r['armature']),
        _flat('wbc_clamp', rows, lambda r: r['clamp']),
        _flat('wbc_peak', rows, lambda r: r['peak']),
        _flat('wbc_kt', rows, lambda r: r['kt']), '',
        _each('wbc_stop[WBC_LINKS][2]', rows, lambda r: r['stop'] or (1.0, -1.0)), '',
        _each('wbc_passive[WBC_LINKS][3]', rows, lambda r: r['passive']), '',
        _each('wbc_com[WBC_LINKS][3]', rows, lambda r: r['com']), '',
        _table('wbc_x', 12, rows, lambda r: list(r['R'].ravel()) + list(r['p'])),
        _table('wbc_s', 6, rows, lambda r: r['S']),
        _table('wbc_about', 6, rows, lambda r: r['about'])])
    return header, source


def _driven(b):
    """The drives' joint names in `b.act`'s order."""
    from machine.body import drives
    from machine.body.figure import JOINTS
    return [j for j in JOINTS if drives.passive(j) is None]


def _last_joint(b, body):
    """The name of `body`'s last joint: the one whose link frame is the body's."""
    m = b.m
    i = m.body(body).id
    return m.joint(int(m.body_jntadr[i]) + int(m.body_jntnum[i]) - 1).name


def _soles(b, names):
    return [_last_joint(b, side + '_foot') for side in ('left', 'right')]


def write(b=None):
    """The header and the source written; the rows they hold."""
    from machine.stack import wbc
    b = b or wbc.Body()
    rows = links(b)
    boot = render(rows, b, ([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                            [0.0] * (b.n - 6)))
    with open(HEADER, encoding='utf-8', newline='') as f:
        same_h = f.read() == boot[0]
    if not same_h:
        for path, text in zip((HEADER, SOURCE), boot):
            with open(path, 'w', encoding='utf-8', newline='\n') as f:
                f.write(text)
    for path, text in zip((HEADER, SOURCE), render(rows, b)):
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text)
    return rows


#: The builds' models laid in this process, a build's None while its render lays the robot's stand (`standing`'s
#: world).
_LAID = {}


def compiled():
    """wbc_model.c as this process's build compiles it: the committed one for the robot's own build
    (`mechatronics.STOCK`, tests/test_wbc_core.py holds it the robot's render), another build's render laid in the
    build directory. The render's world (`standing`) is the committed one's: the robot's stand there is MuJoCo's, no
    drive of it. Every build shares wbc_model.h: a build laying another one, of other sizes, is refused."""
    from machine.body import mechatronics
    robot = mechatronics.ROBOT
    if robot == mechatronics.STOCK or (robot in _LAID and _LAID[robot] is None):
        return SOURCE
    if robot in _LAID:
        return _LAID[robot]
    from machine.stack import wbc
    from tools.cores.build import OUT, claimed, unmarked
    _LAID[robot] = None
    try:
        b = wbc.Body()
        header, source = render(links(b), b)
    finally:
        _LAID.pop(robot)
    with open(HEADER, encoding='utf-8', newline='') as f:
        if f.read() != header:
            raise RuntimeError('%s lays another wbc_model.h than wbc/inc holds' % robot)
    digest = hashlib.sha1(source.encode('utf-8')).hexdigest()[:12]
    path = os.path.join(OUT, RENDERED % (robot, digest))
    if not os.path.isfile(path) and claimed(path):
        try:
            tmp = '%s.%d' % (path, os.getpid())
            with open(tmp, 'w', encoding='utf-8', newline='\n') as f:
                f.write(source)
            with suppress(OSError):
                os.replace(tmp, path)
            if os.path.isfile(tmp):
                with suppress(OSError):
                    os.remove(tmp)
        finally:
            unmarked(path + '.building')
    _LAID[robot] = path
    return path


def built(paths):
    """`paths`, a C build's sources, wbc_model.c among them as this process's build compiles it (`compiled`)."""
    model = os.path.normcase(SOURCE)
    return [compiled() if os.path.normcase(p) == model else p for p in paths]


def named(base, sources):
    """A core's name for `sources` (`built`): `base` where their wbc_model.c is the committed one, else `base` and
    the build's id. Another build's process lays its model on a world that loads the core first, on the committed
    model (`compiled`): named for that build, those same bytes were built again for each build - test_mirrors' seven
    builds, cold on the one core a relay's job holds, took 316 s for seven copies of one core beside their own, 174 s
    with the committed model's core shared."""
    from machine.body import mechatronics
    model = os.path.normcase(SOURCE)
    return base if any(os.path.normcase(p) == model for p in sources) else base + '_' + mechatronics.cache_id()


if __name__ == '__main__':
    if '--write' not in sys.argv[1:]:
        sys.exit(__doc__)
    print('%d links written' % len(write()))
