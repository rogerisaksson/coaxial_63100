"""Compact decimated mechanical head and face meshes for the coaxial humanoid build."""
import contextlib
import functools
import hashlib
import os
import threading
from typing import Any

_CACHE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))), '.cache', 'compiled')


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
    path = os.path.join(_CACHE_DIR, 'head_coax_bare_%s.npz' % _sig())
    if os.path.isfile(path):
        with np.load(path, allow_pickle=False) as data:
            return data['c'], data['t'], data['u'], data['m']
    from tools.render import face_audit as fa, face_built as fb
    bare = fb.head_parts(**fb.PRESETS['neutral'], plates=False)
    got = fa._weld_part_mesh(bare, (0.0, 0.0, 0.0), voxel_m=0.0032)
    os.makedirs(_CACHE_DIR, exist_ok=True)
    arrays: dict[str, Any] = {'c': got[0], 't': got[1], 'u': got[2], 'm': got[3]}
    tmp = '%s.%d.%d.npz' % (path, os.getpid(), threading.get_ident())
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
    from tools.render import face_audit
    got = face_audit.terminal_parts(torso_at, neck_at, head_at)
    return [p for p in got if not (dressed and p[0] == 'mecha_collar')]


def _rest_anchors():
    """Return `(torso_at, neck_at, head_at)` for the neutral rest frame used by `mecha_coax.parts`."""
    from coaxial.model.blocks import numpy as np
    from machine.body import figure
    at = {s: np.array(p) for s, (p, _t) in figure.frames({}, (0.0, 0.0, 0.0), figure.IDENT).items()}
    return at['torso'], at['neck'], at['head']


def robot_meshes_current() -> bool:
    """Whether cached coaxial head, face-partition, and mechatronics `.npz` meshes are already on disk."""
    from coaxial.graphics import mecha_coax
    from coaxial.model.blocks import numpy as np
    from machine.body import mechatronics
    from tools.render import face_audit
    if mechatronics.ROBOT == mechatronics.BASE:
        return True
    torso_at, neck_at, _head_at = _rest_anchors()
    sh_c = tuple(np.round(np.asarray(neck_at, float) - np.asarray(torso_at, float), 6))
    paths = (
        face_audit._term_cache_path('term', sh_c),
        os.path.join(_CACHE_DIR, 'head_coax_bare_%s.npz' % _sig()),
        os.path.join(_CACHE_DIR, 'mecha_coax_%s.npz' % mecha_coax._sig()),
    )
    return all(os.path.isfile(p) for p in paths)


def warm_robot_meshes(on_step=None):
    """Build and cache coaxial mechatronics, face partition, and head `.npz` meshes off the UX loop."""
    from coaxial.graphics import mecha_coax
    from machine.body import mechatronics
    if mechatronics.ROBOT == mechatronics.BASE:
        return
    if on_step is not None:
        on_step(0.15, 'MECHA LINK MESHES')
    mecha_coax.meshes()
    if on_step is not None:
        on_step(0.40, 'FACE PARTITION & HEAD SHELL')
    torso_at, neck_at, head_at = _rest_anchors()
    terminal_parts(torso_at, neck_at, head_at)
    if on_step is not None:
        on_step(0.85, 'BARE GIMBAL HEAD MESH')
    bare_mesh()


def apply(base_meshes, extra):
    """Return `(meshes, extra)` with legacy head/neck meshes and hair slots cleared for calibrated CAD."""
    from coaxial.model.blocks import numpy as np
    empty = (np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 2)), np.zeros(0, np.uint32))
    kept = [p for p in extra if p[0] not in ('hair', 'hair_fall') and p[1] != 'head']
    return dict(base_meshes, head=empty, neck=empty), kept
