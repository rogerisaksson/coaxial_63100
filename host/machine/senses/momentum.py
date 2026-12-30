"""The robot's momentum observer laid in C once on its law's body: points, pushes, stops and capsules.

    obs = momentum.laid(body)       # `observer.laid`: the observer at rest, its outputs viewed

What `machine.senses.observer` splits the robot's external force over, laid in wbc_gmo.c's struct at the robot's
law's laying: each of its registry's points on its link with its pushes' edges, the robot's joints' stops,
the robot's capsules and the pairs of them MuJoCo collides, each manifold's shares; its forefeet compiled
from their numpy (`tools.cores.bodied`).
"""
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas
from machine.texts import kernel
from machine.body.figure import JOINTS
from machine.stack.wbc import G
from tools.cores.model import rotation

#: A box's type as MuJoCo has it (mjGEOM_BOX).
BOX = 6


def _boxed(o, body, driven):
    """`o`'s drives whose boxes turn their links through a spring in series (`gearbox.Boxes`: the ankle's leaf): the
    box's numbers in the drive's place (what it passes on, the robot's link turned by that alone) and its rotor off the
    observer's mass matrix - the servo's armature the link's own (`servos.SERVO`), the rest the box's. Read as rigid,
    the leaf's rotor (0.29 kg m^2 of 0.34) put 30-60 N m on the robot's ankles at a walk's every lift and landing,
    no sole could push it and the observer read 214 N on the robot's seat walking (306 on Linux's bits)."""
    from machine.body import drives, gearbox
    from machine.body.servos import SERVO
    boxes = gearbox.Boxes(np)
    o.mesh_rate = gearbox.MESH_RAD_S
    for i, k in enumerate(driven):
        if boxes.series[k] > 0.0:
            j = JOINTS[k]
            o.box_k[i], o.box_c[i], o.box_gap[i] = boxes.k[k], boxes.c[k], boxes.gap[k]
            o.box_mesh[i], o.box_shock[i] = boxes.mesh[k], boxes.shock[k]
            dof = int(body.m.jnt_dofadr[body.m.joint(j).id])
            o.rotor[dof] = float(body.m.dof_armature[dof]) - SERVO[drives.kind(j)][3]


def _link(seg):
    """A segment's link in the robot's chain (wbc_model.h): its last joint's, the pelvis the root."""
    from machine.body.figure import SEGMENTS
    joints = next(j for name, _p, j, *_r in SEGMENTS if name == seg)
    return joints[-1][0] if joints else 'root'


def robot_capsules(m, whole=False):
    """(the robot's capsules, each (segment, radius, its axis's ends in its frame), the pairs of them MuJoCo
    collides) of the robot's model `m`'s colliding geoms: a sphere a capsule of no length, a box one along its
    longest side as thick as its thinnest, or, `whole`, as many beside each other as its breadth takes (`_abreast`), a
    guard's none - a guard meets the floor and the room alone (`mjcf.GUARDS`) -; a pair on two bodies not welded, not
    parent and child, not excluded, their bits meeting."""
    from machine.body.figure import SEGMENTS
    segs = {s[0] for s in SEGMENTS}
    filled = [(g, capsule) for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in segs and m.geom_type[g] in _AXES
              and '_guard' not in m.geom(g).name for capsule in _filled(m, g, whole)]
    excluded = {int(s) for s in m.exclude_signature}
    return [capsule for _g, capsule in filled], [
        (i, j) for i, (a, _a) in enumerate(filled) for j, (b, _b) in enumerate(filled) if i < j and _meet(m, a, b, excluded)]


def _filled(m, g, whole):
    """The capsules of the model `m`'s geom `g`, each (segment, radius, its axis's ends in its frame): one, or, `whole`, a
    box's as many as fill it (`_abreast`)."""
    R, size, name = rotation(m.geom_quat[g]), m.geom_size[g], m.body(m.geom_bodyid[g]).name
    r, k, half = _AXES[m.geom_type[g]](size)
    middles = m.geom_pos[g] + blas.mm(_abreast(size) if whole and m.geom_type[g] == BOX else np.zeros((1, 3)), R.T)
    return [(name, float(r), *(tuple(at + s * half * R[:, k]) for s in (-1, 1))) for at in middles]


def _abreast(s):
    """The places, off the middle of a box of half sides `s`, of the capsules as thick as its thinnest side that fill it:
    side by side across its middle side, none further from the next than its radius."""
    thin, broad = float(min(s)), int(np.argsort(s)[1])
    off = np.zeros((math.ceil((float(s[broad]) - thin) / thin) + 1, 3))
    off[:, broad] = np.linspace(-1.0, 1.0, len(off)) * (float(s[broad]) - thin) if len(off) > 1 else 0.0
    return off


def _meet(m, a, b, excluded):
    """Whether the geoms `a` and `b` of the model `m` may touch: of two bodies, neither welded to the other nor its child,
    their pair not `excluded`, their contact types met."""
    weld, ba, bb = m.body_weldid, m.geom_bodyid[a], m.geom_bodyid[b]
    up = lambda body: weld[m.body_parentid[weld[body]]]
    return (weld[ba] != weld[bb] and weld[ba] != up(bb) and weld[bb] != up(ba)
            and (min(ba, bb) << 16) + max(ba, bb) not in excluded
            and (m.geom_contype[a] & m.geom_conaffinity[b]) | (m.geom_contype[b] & m.geom_conaffinity[a]))


#: Each colliding geom's kind (mjtGeom): its capsule's (radius, axis, half its axis's length) of its sizes.
_AXES = {2: lambda s: (s[0], 2, 0.0), 3: lambda s: (s[0], 2, s[1]), 5: lambda s: (s[0], 2, s[1]),
         6: lambda s: (min(s), int(np.argmax(s)), max(s) - min(s))}


def laid(body):
    """The observer at rest on the robot's law's `body` (`wbc.Body`), in C (wbc_gmo.c): its points, shares,
    the robot's joints' stops, its capsules and its drives' friction laid, its sums empty; its
    outputs viewed (`r`, `f`, `normal`); the robot's forefeet compiled from their numpy
    (`tools.cores.bodied`)."""
    import ctypes
    from machine.senses import observer as ob
    from tools.cores import bodied, gmo, wbc as cores
    lib, names = cores.library(), cores.Core().names
    o = gmo.made(horizon=gmo.horizon())
    o.slip, o.eps = ob.SLIP_RAD_S, ob.FLOOR
    o.weight, o.upright, o.reach, o.still = body.mass * G, ob.UPRIGHT_COS, ob.REACH_M, ob.STILL_M_S
    o.alpha = kernel.said('configure-momentum-observer', 'observer-bandwidth-hz') * 2.0 * math.pi
    o.loss[:] = body.m.dof_frictionloss[:body.n].tolist()
    driven = [k for k, _j in enumerate(JOINTS) if body.driven[k]]
    o.driven_joint[:] = driven
    o.driven_at[:] = [5 + names.index(JOINTS[k]) for k in driven]
    _boxed(o, body, driven)
    cols = _pointed(o, ob, names)
    for h, name in enumerate(names[1:]):
        j = body.m.joint(name).id
        o.stopped[h] = int(body.m.jnt_limited[j])
        o.stop_lo[h], o.stop_hi[h] = (float(v) for v in body.m.jnt_range[j])
    _shaped(o, body, names)
    cores.held('wbc_gmo_t', lib.wbh_gmo_laid, gmo.LAID, ctypes.byref(o))     # once as laid: a pass never looks
    base, q, u, n = np.zeros(12), np.zeros(body.n - 6), np.zeros(body.n), len(ob.ROWS)
    return {'c': o, 'at': ctypes.byref(o), 'felt': lib.wbh_gmo_felt, 'step': lib.wbh_gmo_step,
            '_step': lib.wbh_gmo_step, 'ahead': lib.wbh_gmo_ahead, 'behind': lib.wbh_gmo_behind, '_ahead': False,
            'prepare': lib.wbh_gmo_prepare, **_viewed(o, ob, cols),
            'forefoot': bodied.on_args(ob.forefoot, 'forefoot', (0,)), 'base': base, 'q': q, 'u': u,
            'ins': tuple(cores.pointer(a) for a in (base, q, u)), 'soles': np.zeros(2),
            'latched': np.zeros(n), 'below': np.zeros(n), 'since': np.zeros(n), 'gate': np.zeros(n), 'gated_of': [None]}


def _pointed(o, ob, names):
    """The observer `ob`'s points and what each shares laid in `o`, by the links' `names`; each point's first push's
    column."""
    from tools.cores import gmo
    points, edges, manifolds = ob.POINTS, ob.EDGES, ob.MANIFOLDS
    cols = [sum(len(e) for e in edges[:p]) for p in range(len(points))]
    o.pushes = cols[-1] + len(edges[-1])
    if o.pushes > gmo.GMO_PUSH:
        raise ValueError('its points push %d ways, wbc_gmo.h at most %d' % (o.pushes, gmo.GMO_PUSH))
    for p, (shares, seg, point, _normal) in enumerate(points):
        o.link[p], o.edges[p], o.col[p] = names.index(_link(seg)), len(edges[p]), cols[p]
        o.world[p], o.soled[p] = int(shares[0][0] in ob.UPRIGHT), int(shares[0][0] == 'plantar-bilateral')
        o.local[p][:] = list(point)
        for e, along in enumerate(edges[p]):
            o.edge[p][e][:] = list(along)
    shared = [(p, manifolds.index(m), names.index(_link(frame)), axis)
              for p, (shares, *_r) in enumerate(points) for m, frame, axis in shares]
    for k, (p, m, link, axis) in enumerate(shared):
        o.share_point[k], o.share_manifold[k], o.share_link[k] = p, m, link
        o.share_axis[k][:] = np.asarray(axis, float).tolist()
    return cols


def _shaped(o, body, names):
    """The capsules of the robot's `body` laid in `o`, and which pairs of them may touch."""
    capsules, pairs = robot_capsules(body.m)
    o.capsules, o.pairs = len(capsules), len(pairs)
    for c, (seg, r, a, b) in enumerate(capsules):
        o.capsule_link[c], o.capsule_r[c] = names.index(_link(seg)), r
        o.capsule_a[c][:], o.capsule_b[c][:] = list(a), list(b)
    for k, pair in enumerate(pairs):
        o.pair[k][:] = list(pair)


def _viewed(o, ob, cols):
    """{name: array} the observer's outputs in `o` viewed, and which row, latch and foot each of its points is of."""
    points, manifolds, rows = ob.POINTS, ob.MANIFOLDS, ob.ROWS
    view = lambda field: np.ctypeslib.as_array(getattr(o, field))
    row = np.full(len(manifolds), -1)
    row[rows] = np.arange(len(rows))
    row = row[[manifolds.index(sh[0][0]) for sh, *_r in points]]
    col = lambda seg: cols[next(p for p, (_sh, at, _p, _n) in enumerate(points) if at == seg)]
    return {'r': view('r'), 'f': view('f'), 'normal': view('force'), 'points': view('at'), 'cols': np.array(cols),
            'pushes': o.pushes, 'gated': view('gated'), 'slide': view('slide'),
            'latch_of': np.array([[any(m == manifolds[k] for m, *_r in sh) for k in rows] for sh, *_r in points], float),
            'soled': np.array([sh[0][0] == 'plantar-bilateral' for sh, *_r in points]),
            'skin': np.array([seg not in ob.SOLED for _sh, seg, *_r in points]) & (row >= 0), 'row': row,
            'feet': [(col(side + '_foot'), col(side + '_toes')) for side in ('left', 'right')]}
