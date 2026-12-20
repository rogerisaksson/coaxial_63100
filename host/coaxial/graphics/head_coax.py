"""Compact decimated mechanical head and face meshes for the coaxial humanoid build."""
import contextlib
import functools
import hashlib
import os
import threading
from typing import Any

CACHE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))), '.cache', 'compiled')
#: The bare head's mesh and the mechanisms', by the digest of what they are built of.
BARE_NPZ, MECHA_NPZ = 'head_coax_bare_%s.npz', 'mecha_coax_%s.npz'
#: A mesh while it is written, beside its place: by its process and its thread.
WRITTEN_NPZ = '%s.%d.%d.npz'


def _sig():
    """Return content digest over the head CAD generator modules and this adapter."""
    render_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                              'tools', 'render')
    h = hashlib.sha256()
    paths = [os.path.abspath(__file__)] + [
        os.path.join(render_dir, name) for name in sorted(os.listdir(render_dir))
        if name.startswith('face_') and name.endswith(('.py', '.json'))]
    for path in paths:
        if os.path.isfile(path):
            h.update(os.path.basename(path).encode('utf-8'))
            with open(path, 'rb') as handle:
                h.update(handle.read())
    return h.hexdigest()[:16]


@functools.lru_cache(maxsize=1)
def bare_mesh():
    """Return welded bare gimbal/servo head mesh `(c, t, u, m)` in `head` frame, cached on disk."""
    from coaxial.model.blocks import numpy as np
    path = os.path.join(CACHE_DIR, BARE_NPZ % _sig())
    if os.path.isfile(path):
        with np.load(path, allow_pickle=False) as data:
            return data['c'], data['t'], data['u'], data['m']
    from tools.render import face_built as fb, face_terminal as fterm
    bare = fb.head_parts(**fb.PRESETS['neutral'], plates=False)
    got = fterm.weld_part_mesh(bare, (0.0, 0.0, 0.0), voxel_m=0.0032)
    os.makedirs(CACHE_DIR, exist_ok=True)
    arrays: dict[str, Any] = {'c': got[0], 't': got[1], 'u': got[2], 'm': got[3]}
    tmp = WRITTEN_NPZ % (path, os.getpid(), threading.get_ident())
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
    return got


def terminal_parts(torso_at, neck_at, head_at, dressed=False):
    """Return calibrated 4-view studio head, neck and collar parts, omitting collar when dressed."""
    from tools.render import face_terminal
    got = face_terminal.terminal_parts(torso_at, neck_at, head_at)
    return [p for p in got if not (dressed and p[0] == 'mecha_collar')]


def _rest_anchors():
    """Return `(torso_at, neck_at, head_at)` for the neutral rest frame used by `mecha_coax.parts`."""
    from coaxial.model.blocks import numpy as np
    from machine.body import figure
    at = {s: np.array(p) for s, (p, _t) in figure.frames({}, (0.0, 0.0, 0.0), figure.IDENT).items()}
    return at['torso'], at['neck'], at['head']


_MECHA_PREFIXES = ('clamped', 'covered', 'elbow_', 'foot', 'hip_', 'knee_', 'leaves', 'leg_clamped',
                   'neck_', 'robot_worn', 'shoulder_', 'trunk_clamped', 'trunk_laid', 'trunk_rods')


#: The links' own sources, and what of the environment a mesh is built by.
MECHA_PYS, BUILT_BY = ('mecha_coax.py', 'mecha_worn.py'), ('COAXIAL_ROBOT', 'FACE_TUNE_JSON', 'FACE_CONTOURS_JSON')


def fast_mesh_stamp():
    """Fast stat-only digest over head/mecha CAD sources + env knobs (zero scipy/mechatronics imports)."""
    host_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    render_dir = os.path.join(host_dir, 'tools', 'render')
    h = hashlib.sha256()
    for env_k in BUILT_BY:
        h.update(('%s=%s|' % (env_k, os.environ.get(env_k) or '')).encode('utf-8'))
    own = os.path.abspath(__file__)
    paths = [own] + [os.path.join(os.path.dirname(own), name) for name in MECHA_PYS]
    if os.path.isdir(render_dir):
        for name in sorted(os.listdir(render_dir)):
            if (name.startswith('face_') and name.endswith(('.py', '.json'))) or (
                    name.endswith('.py') and name.startswith(_MECHA_PREFIXES)):
                paths.append(os.path.join(render_dir, name))
    for path in paths:
        try:
            st = os.stat(path)
            h.update(('%s:%d:%d\n' % (os.path.basename(path), st.st_size, st.st_mtime_ns)).encode('utf-8'))
        except OSError:
            pass
    return h.hexdigest()[:16]


def _write_mesh_stamp(stamp: str, paths: tuple):
    os.makedirs(CACHE_DIR, exist_ok=True)
    target = os.path.join(CACHE_DIR, 'robot_meshes_v1.stamp')
    tmp = '%s.%d.%d' % (target, os.getpid(), threading.get_ident())
    try:
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(stamp + '\n' + '\n'.join(paths) + '\n')
        os.replace(tmp, target)
    except OSError:
        with contextlib.suppress(OSError):
            if os.path.exists(tmp):
                os.remove(tmp)


def robot_meshes_current() -> bool:
    """Whether cached coaxial head, face-partition, and mechatronics `.npz` meshes are already on disk."""
    stamp_path = os.path.join(CACHE_DIR, 'robot_meshes_v1.stamp')
    cur_stamp = fast_mesh_stamp()
    if os.path.isfile(stamp_path):
        try:
            with open(stamp_path, encoding='utf-8') as f:
                lines = [ln.strip() for ln in f if ln.strip()]
            if len(lines) >= 2 and lines[0] == cur_stamp and all(os.path.isfile(p) for p in lines[1:]):
                return True
        except OSError:
            pass
    from coaxial.graphics import mecha_coax
    from coaxial.model.blocks import numpy as np
    from machine.body import mechatronics
    from tools.render import face_terminal
    if mechatronics.ROBOT == mechatronics.BASE:
        return True
    torso_at, neck_at, _head_at = _rest_anchors()
    sh_c = tuple(np.round(np.asarray(neck_at, float) - np.asarray(torso_at, float), 6))
    paths = (
        face_terminal.term_cache_path('term', sh_c),
        os.path.join(CACHE_DIR, BARE_NPZ % _sig()),
        os.path.join(CACHE_DIR, MECHA_NPZ % mecha_coax.sig()),
    )
    ok = all(os.path.isfile(p) for p in paths)
    if ok:
        _write_mesh_stamp(cur_stamp, paths)
    return ok


#: How far along the warming is told to be as the links, the head's shell and the bare head start, shares of it.
AT_LINKS, AT_SHELL, AT_BARE = 0.15, 0.40, 0.85


def warm_robot_meshes(on_step=None):
    """Build and cache coaxial mechatronics, face partition, and head `.npz` meshes off the UX loop."""
    from coaxial.graphics import mecha_coax
    from machine.body import mechatronics
    if mechatronics.ROBOT == mechatronics.BASE:
        return
    if on_step is not None:
        on_step(AT_LINKS, 'MECHA LINK MESHES')
    mecha_coax.meshes()
    if on_step is not None:
        on_step(AT_SHELL, 'FACE PARTITION & HEAD SHELL')
    torso_at, neck_at, head_at = _rest_anchors()
    terminal_parts(torso_at, neck_at, head_at)
    if on_step is not None:
        on_step(AT_BARE, 'BARE GIMBAL HEAD MESH')
    bare_mesh()
    robot_meshes_current()


def apply(base_meshes, extra):
    """Return `(meshes, extra)` with legacy head/neck meshes and hair slots cleared for calibrated CAD."""
    from coaxial.model.blocks import numpy as np
    empty = (np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 2)), np.zeros(0, np.uint32))
    kept = [p for p in extra if p[0] not in ('hair', 'hair_fall') and p[1] != 'head']
    return dict(base_meshes, head=empty, neck=empty), kept
