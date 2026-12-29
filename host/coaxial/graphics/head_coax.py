"""Compact decimated mechanical head and face meshes for the coaxial humanoid build."""
import contextlib
import functools
import glob
import hashlib
import json
import os
import threading
from typing import Any

from machine.body import stamped

CACHE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))), '.cache', 'compiled')
#: The bare head's mesh and the mechanisms', by the digest of what they are built of.
BARE_NPZ, MECHA_NPZ = 'head_coax_bare_%s.npz', 'mecha_coax_%s.npz'
#: A mesh while it is written, beside its place: by its process and its thread.
WRITTEN_NPZ = '%s.%d.%d.npz'
#: Each build's list of the files its links were last drawn from (`mecha_kept.SOURCES_JSON`).
LISTS = 'mecha_coax_*_sources.json'


#: The neck's armour flexes as the head's own drawing of it does (`face_built.neck_armor_local`): its four vertebrae and the throat's
#: ribbed hoses, round the head's leads' hose, take the nod up from the neck's foot on and the head's turn over it. Rigid on the neck its
#: lowest vertebra swung out 37 mm behind the trunk in a deep nod. (`drape.BLENDS`' columns.)
BENDS = (('mecha_neck', 'torso', 0.025, -0.036), ('mecha_neck', 'head', 0.025, 0.052))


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


#: What of the environment a mesh is built by.
BUILT_BY = ('COAXIAL_ROBOT', 'FACE_TUNE_JSON', 'FACE_CONTOURS_JSON')


def fast_mesh_stamp():
    """Fast stat digest over head CAD sources, every file the links were last drawn from (each build's list,
    `mecha_kept`) and env knobs (zero scipy/mechatronics imports): a file's bytes too while its stat cannot vouch for
    them (`stamped.signed`)."""
    host_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    render_dir = os.path.join(host_dir, 'tools', 'render')
    h = hashlib.sha256()
    for env_k in BUILT_BY:
        h.update(('%s=%s|' % (env_k, os.environ.get(env_k) or '')).encode('utf-8'))
    paths = [os.path.abspath(__file__)]
    if os.path.isdir(render_dir):
        paths += [os.path.join(render_dir, name) for name in sorted(os.listdir(render_dir))
                  if name.startswith('face_') and name.endswith(('.py', '.json'))]
    lists = sorted(glob.glob(os.path.join(CACHE_DIR, LISTS))) if os.path.isdir(CACHE_DIR) else []
    for at in lists:
        try:
            with open(at, encoding='utf-8') as f:
                paths += [os.path.join(host_dir, *str(rel).split('/')) for rel in json.load(f)]
        except (OSError, ValueError):
            paths.append(at)
    for path in paths:
        try:
            signed = stamped.signed(path, CACHE_DIR)
            h.update(('%s:%s\n' % (os.path.basename(path), ':'.join(map(str, signed)))).encode('utf-8'))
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


def _stamp_current(path, stamp):
    """Whether the file at `path` tells `stamp`, and each file it names is there."""
    try:
        with open(path, encoding='utf-8') as f:
            lines = [ln.strip() for ln in f if ln.strip()]
    except OSError:
        return False
    return len(lines) >= 2 and lines[0] == stamp and all(os.path.isfile(p) for p in lines[1:])


def robot_meshes_current() -> bool:
    """Whether cached coaxial head, face-partition, and mechatronics `.npz` meshes are already on disk."""
    stamp_path = os.path.join(CACHE_DIR, 'robot_meshes_v1.stamp')
    cur_stamp = fast_mesh_stamp()
    if _stamp_current(stamp_path, cur_stamp):
        return True
    from coaxial.graphics import mecha_kept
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
        mecha_kept.whole_at(),
    )
    ok = all(os.path.isfile(p) for p in paths)
    if ok:
        _write_mesh_stamp(cur_stamp, paths)
    return ok


#: The drawings' pieces, the longest first, and the share of the whole each is: the head 50 s of an ARM server's
#: processor, the neck and the trunk 25, the leg 14, the hip, the chest and the arm the rest.
PIECES = {'head': 0.38, 'neck': 0.19, 'trunk': 0.19, 'leg': 0.10, 'hip': 0.05, 'chest': 0.05, 'arm': 0.04}
#: What a process of its own runs for a piece: the head's two meshes, a limb's links.
HEAD_CODE, LIMB_CODE = ('from coaxial.graphics import head_coax; head_coax.keep_head()',
                        'from tools.render import sourced; sourced.begin(); '
                        'from coaxial.graphics import mecha_coax; mecha_coax.laid(%r)')


def keep_head():
    """The head's, the neck's and the collar's meshes and the bare head's drawn and kept, one after the other: both
    stand on the face's partition, the longest of their time."""
    terminal_parts(*_rest_anchors())
    bare_mesh()


def _wanting(limbs=True, head=True):
    """{piece: the code that draws it} of PIECES, in their order, of those not kept yet."""
    from coaxial.graphics import mecha_coax, mecha_kept
    from tools.render import face_terminal
    torso_at, neck_at, _head_at = _rest_anchors()               # the body laid here, once, before any piece asks for it
    sh_c = tuple((neck_at - torso_at).round(6))
    stands = {'head': not head or all(os.path.isfile(p) for p in (
        face_terminal.term_cache_path('term', sh_c), os.path.join(CACHE_DIR, BARE_NPZ % _sig())))}
    whole = not limbs or os.path.isfile(mecha_kept.whole_at())
    stands.update({name: whole or os.path.isfile(mecha_kept.limb_at(name)) for name in mecha_coax.LIMBS})
    return {name: HEAD_CODE if name == 'head' else LIMB_CODE % name for name in PIECES if not stands[name]}


def warm_robot_meshes(on_step=None, head=True):
    """Build and cache coaxial mechatronics, face partition, and head `.npz` meshes off the UX loop: the pieces not kept
    yet side by side in processes of their own (`abreast`), the links alone where not `head`."""
    from coaxial.graphics import abreast, mecha_coax
    from machine.body import mechatronics
    if mechatronics.ROBOT == mechatronics.BASE:
        return
    say, codes = on_step or (lambda _share, _what: None), _wanting(head=head)
    left = dict.fromkeys(codes)
    if codes:
        say(1.0 - sum(PIECES[name] for name in left), 'DRAWING ' + ', '.join(left).upper())

    def drawn(name):
        """A piece ended: what is left of them told."""
        del left[name]
        say(1.0 - sum(PIECES[k] for k in left), 'DRAWING ' + ', '.join(left).upper() if left else 'ALL DRAWN')
    abreast.run(codes, drawn)
    mecha_coax.meshes()
    if head:
        robot_meshes_current()


def apply(base_meshes, extra):
    """Return `(meshes, extra)` with legacy head/neck meshes and hair slots cleared for calibrated CAD."""
    from coaxial.model.blocks import numpy as np
    empty = (np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 2)), np.zeros(0, np.uint32))
    kept = [p for p in extra if p[0] not in ('hair', 'hair_fall') and p[1] != 'head']
    return dict(base_meshes, head=empty, neck=empty), kept
