"""On-disk stamped cache for heavy assembled `gynoid.Body` meshes (`built=True` or `like` set)."""
import contextlib
import glob
import hashlib
import os
import pickle
import sys
import threading

from coaxial.graphics import head_coax
from machine.body import mechatronics, stamped

#: Maximum stamped `gynoid_body_*.pkl` snapshots retained beside the compiled mesh cache.
KEPT_BODIES = 8
#: A body's snapshot, by its stamp.
BODY_PKL = 'gynoid_body_%s.pkl'
#: `Body` instance attributes persisted for bit-exact hydration without re-running OBJ/guard/normal passes.
BODY_FIELDS = (
    'built', 'see', 'parts', 'corners', 'index', 'uv', 'materials', 'spans', 'normals',
    'soles', 'drums', 'patches', 'dense', 'dense_spans', 'dense_near', 'bends', '_rest_pivots', 'sewn',
)
#: Graphics modules whose source changes invalidate a cached `gynoid.Body` snapshot.
_STAMP_MODS = (
    'gynoid.py', 'gynoid_cache.py', 'gynoid_form.py', 'likeness.py', 'likeness_fit.py', 'form.py',
    'plated.py', 'clothed.py', 'drape.py', 'seat.py', 'guards.py', 'guard_slab.py', 'thin_plate.py', 'back_plates.py',
    'drums.py', 'panels.py', 'sneaker.py', 'under.py',
    'mechanism.py', 'mechanism_bones.py', 'wavefront.py', 'garment.py', 'swung.py', 'cloth_shells.py', 'cloth_cut.py',
    'cloth_jeans.py', 'cloth_tee.py', 'cloth_world.py', 'cloth_skin.py', 'cloth_drawn.py', 'cloth_tucked.py', 'cloth_worn.py',
)
#: What the robot's page undresses it to, a body each: (whether it is dressed, what is seen of it).
LAYERS: dict[str, tuple[bool, str | None]] = {
    'dressed': (True, None), 'shell': (False, None), 'mechanism': (False, 'mechanism'), 'actuators': (False, 'actuators')}
#: What a process of its own runs to lay one of LAYERS and keep it.
KEEP_CODE = 'from coaxial.graphics import gynoid, gynoid_cache; gynoid.body(*gynoid_cache.page_body(%r))'
_TORN = (OSError, EOFError, pickle.UnpicklingError, AttributeError, ImportError, TypeError, ValueError, KeyError)


def _body_stamp(key: tuple) -> str:
    """Fast stat digest over `key`, head/mecha mesh stamp, graphics sources, and likeness OBJs: a file's bytes
    too while its stat cannot vouch for them (`stamped.signed`)."""
    from coaxial.model.blocks import numpy as np
    gfx_dir = os.path.dirname(os.path.abspath(__file__))
    h = hashlib.sha256()
    h.update(('%r|%s|%s|%s|' % (key, head_coax.fast_mesh_stamp(), sys.version_info[:2], np.__version__)).encode('utf-8'))
    paths = [os.path.join(gfx_dir, name) for name in _STAMP_MODS]
    like = key[3]
    if isinstance(like, str) and os.path.isfile(like):
        paths.append(like)
        paths.extend(sorted(glob.glob(os.path.join(os.path.dirname(like), 'worn', '*.obj'))))
    for path in paths:
        try:
            signed = stamped.signed(path, head_coax.CACHE_DIR)
            h.update(('%s:%s\n' % (os.path.basename(path), ':'.join(map(str, signed)))).encode('utf-8'))
        except OSError:
            pass
    return h.hexdigest()[:20]


def _cache_path(stamp: str) -> str:
    return os.path.join(head_coax.CACHE_DIR, BODY_PKL % stamp)


def _prune():
    """Keep only the newest `KEPT_BODIES` body cache snapshots on disk."""
    try:
        entries = sorted(
            (os.path.join(head_coax.CACHE_DIR, n) for n in os.listdir(head_coax.CACHE_DIR)
             if n.startswith('gynoid_body_') and n.endswith('.pkl')),
            key=os.path.getmtime, reverse=True)
    except OSError:
        return
    for stale in entries[KEPT_BODIES:]:
        with contextlib.suppress(OSError):
            os.remove(stale)


def asked(dressed, see, like, own_head, built):
    """`gynoid.body`'s arguments for the robot `dressed` or not, or for what is seen of it `see`."""
    return dressed, see, None if see else like, not dressed and not see, own_head, built


def page_body(layer):
    """`gynoid.body`'s arguments for the `layer` of LAYERS as the robot's page draws it."""
    from coaxial.graphics import likeness
    return asked(*LAYERS[layer], likeness.FOUND, True, True)


def _missing():
    """The LAYERS that are not on disk as their sources stand."""
    return [layer for layer in LAYERS if not os.path.isfile(_cache_path(_body_stamp((mechatronics.ROBOT, *page_body(layer)))))]


def whole():
    """Whether every body the robot's page undresses it to is on disk as its sources stand."""
    return not _missing()


def warm(on_step):
    """The page's bodies that are not on disk laid and kept side by side, `on_step` told (share, what) as each ends."""
    from coaxial.graphics import abreast
    left = _missing()
    told = len(left)

    def laid(layer):
        left.remove(layer)
        on_step(1.0 - len(left) / told, 'LAYING ' + ', '.join(left) if left else 'ALL LAID')
    abreast.run({layer: KEEP_CODE % layer for layer in left}, laid)


def load_body(body_cls, key: tuple):
    """Hydrate a cached `gynoid.Body` matching `key` and source stamp, or return None on miss/torn file."""
    stamp = _body_stamp(key)
    path = _cache_path(stamp)
    if not os.path.isfile(path):
        return None
    try:
        with open(path, 'rb') as f:
            payload = pickle.load(f)
        if not isinstance(payload, dict) or payload.get('stamp') != stamp:
            return None
        fields = payload['fields']
        obj = body_cls.__new__(body_cls)
        for name in BODY_FIELDS:
            setattr(obj, name, fields[name])
        return obj
    except _TORN:
        return None


def save_body(body_obj, key: tuple) -> bool:
    """Persist `body_obj` atomically under its content stamp, returning True on success."""
    stamp = _body_stamp(key)
    path = _cache_path(stamp)
    fields = {name: getattr(body_obj, name) for name in BODY_FIELDS}
    tmp = '%s.%d.%d.tmp' % (path, os.getpid(), threading.get_ident())
    try:
        os.makedirs(head_coax.CACHE_DIR, exist_ok=True)
        with open(tmp, 'wb') as f:
            pickle.dump({'stamp': stamp, 'fields': fields}, f, protocol=pickle.HIGHEST_PROTOCOL)
        try:
            os.replace(tmp, path)
        except PermissionError:
            if not os.path.isfile(path):
                return False
        _prune()
        return True
    except (OSError, TypeError, AttributeError, pickle.PicklingError):
        return False
    finally:
        with contextlib.suppress(OSError):
            if os.path.exists(tmp):
                os.remove(tmp)
