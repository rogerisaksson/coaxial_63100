"""Background-cached miniature 3D Braille renders of the repo's real models for the topology panel.

Renders scaled-down rotating views of the board PCB (`wireframe`), aircraft (`quadcopter`,
`helicopter`, `ornithopter`, `aerobat`), floor-free humanoid (`gynoid`), and 3D atlas layer tree
on one serialized daemon thread so the front-page menu never stalls and leaves zero GC cycles.
"""
from collections.abc import Sequence
import math
import threading
from typing import Any

from rich.text import Text

from machine.aircraft import CRAFTS

#: A turn's angles as they are baked, stage by stage, each of the last's reused: one is a picture at once, 15 turn, 90 roll (4 deg a step, 6 s a turn).
N_COARSE: int = 15
N_FRAMES: int = 90
STAGES: tuple[int, ...] = (1, 5, N_COARSE, 45, N_FRAMES)
SPIN_PERIOD_S: float = 6.0
SPIN_HZ: float = N_FRAMES / SPIN_PERIOD_S
_MAX_CACHE: int = 24
_CRAFT_KINDS: frozenset[str] = frozenset(CRAFTS)

_LOCK = threading.Lock()
_WAKE = threading.Condition(_LOCK)
_STOP = threading.Event()
CACHE: dict[tuple[str, int, int], tuple[tuple[Text, ...], ...]] = {}
_PENDING: set[tuple[str, int, int]] = set()
_QUEUE: list[tuple[str, int, int]] = []
_WORKER: list[threading.Thread | None] = [None]
_ROBOT_POSE: list[Any] = [None]

#: Braille bit mask per sub-pixel `(dx in 0..1, dy in 0..3)` matching Unicode U+2800 layout.
_DOT_BIT: tuple[tuple[int, int, int, int], tuple[int, int, int, int]] = (
    (0x01, 0x02, 0x04, 0x40),
    (0x08, 0x10, 0x20, 0x80),
)

#: 3D trunk-to-crown coordinates `(x, y, z)` and parent links for the miniature SYSTEM ATLAS tree.
_ATLAS_NODES: tuple[tuple[float, float, float, int], ...] = (
    (0.0, -0.82, 0.0, -1),
    (0.0, -0.22, 0.0, 0),
    (-0.62, 0.25, 0.32, 1),
    (0.62, 0.25, 0.28, 1),
    (0.02, 0.30, -0.58, 1),
    (-0.92, 0.78, 0.52, 2),
    (-0.34, 0.80, 0.14, 2),
    (0.92, 0.78, 0.44, 3),
    (0.36, 0.82, 0.10, 3),
    (-0.28, 0.80, -0.82, 4),
    (0.32, 0.80, -0.80, 4),
)


#: The board's face tilted to the viewer, deg, and its vertical lift so components sit centred in the box.
BOARD_TILT_DEG, BOARD_LIFT = 34.0, 0.56
#: The atlas tree seen from this far above, deg; its size, a share of the picture's shorter side; the viewer's distance
#: to its middle and the nearest a node is taken to stand, in the tree's own lengths.
ATLAS_PITCH_DEG, ATLAS_FILL, ATLAS_EYE, ATLAS_NEAREST = 18.0, 0.38, 3.2, 1.2
#: The robot's reach with this margin round it.
ROBOT_MARGIN = 1.12
#: A craft's rotors as drawn: a propeller's speed and a flapping wing's, rad/s; its motor's can and its board, C.
ROTOR_RADPS, WING_RADPS, MOTOR_C, DRIVE_C = 50.0, 8.0, 48.0, 40.0
#: The ornithopter's wings' middle and how far about it they beat, rad, two beats a turn of the table.
FLAP_MIDDLE, FLAP_SWAY = 0.25, 0.30


def kind_of(page_name: str, total: int) -> str:
    """3D model key for `page_name` and node count `total`."""
    if page_name == 'humanoid':
        return 'humanoid'
    if page_name in _CRAFT_KINDS:
        return page_name
    if total == 0:
        return 'atlas'
    return 'board'


def _pad_text(line: Text, width: int) -> Text:
    """Force `line` to exact `width` visible cells with no-wrap metadata."""
    line.no_wrap = True
    line.overflow = 'ellipsis'
    got = len(line.plain)
    if got > width:
        line.truncate(width, overflow='crop')
    elif got < width:
        line.append(' ' * (width - got))
    return line


def _normalize_ansi(raw_lines: Sequence[str], width: int, height: int) -> tuple[Text, ...]:
    """Convert ANSI Braille rows once into an immutable `height x width` tuple of `Text` lines."""
    out: list[Text] = []
    for raw in raw_lines[:height]:
        out.append(_pad_text(Text.from_ansi(raw, no_wrap=True, overflow='ellipsis'), width))
    while len(out) < height:
        out.append(Text(' ' * width, no_wrap=True, overflow='ellipsis'))
    return tuple(out)


def _board_quat(yaw_deg: float) -> tuple[float, float, float, float]:
    """Quaternion tilting the Coaxial 63100 PCB toward the viewer while turning by `yaw_deg`."""
    hx = math.radians(BOARD_TILT_DEG) * 0.5
    hz = math.radians(yaw_deg) * 0.5
    sx, cx = math.sin(hx), math.cos(hx)
    sz, cz = math.sin(hz), math.cos(hz)
    # qx * qz: spin in board frame, then tilt face toward camera.
    return (sx * cz, -sx * sz, cx * sz, cx * cz)


def _render_atlas(width: int, height: int, yaw_deg: float) -> tuple[Text, ...]:
    """Lightweight 3D-projected rotating Braille tree matching SYSTEM ATLAS."""
    pw, ph = max(2, width * 2), max(4, height * 4)
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cp, sp = math.cos(math.radians(ATLAS_PITCH_DEG)), math.sin(math.radians(ATLAS_PITCH_DEG))
    scale = min(pw * ATLAS_FILL, ph * ATLAS_FILL)
    ox, oy = pw * 0.5, ph * 0.5

    pts: list[tuple[int, int]] = []
    for x, y, z, _par in _ATLAS_NODES:
        rx = x * cy - z * sy
        rz = x * sy + z * cy
        ry = y * cp - rz * sp
        rz2 = y * sp + rz * cp
        persp = ATLAS_EYE / max(ATLAS_NEAREST, ATLAS_EYE - rz2)
        px = int(round(ox + rx * persp * scale))
        py = int(round(oy - ry * persp * scale))
        pts.append((px, py))

    grid = [[0] * width for _ in range(height)]
    kind_grid = [[0] * width for _ in range(height)]

    def plot(px: int, py: int, role: int) -> None:
        if not (0 <= px < pw and 0 <= py < ph):
            return
        cx_i, cy_i = px >> 1, py >> 2
        grid[cy_i][cx_i] |= _DOT_BIT[px & 1][py & 3]
        if role > kind_grid[cy_i][cx_i]:
            kind_grid[cy_i][cx_i] = role

    for idx, (_x, _y, _z, par) in enumerate(_ATLAS_NODES):
        if par < 0:
            continue
        x0, y0 = pts[par]
        x1, y1 = pts[idx]
        steps = max(1, abs(x1 - x0), abs(y1 - y0))
        for s in range(steps + 1):
            t = s / steps
            plot(int(round(x0 + (x1 - x0) * t)), int(round(y0 + (y1 - y0) * t)), 1)
    for idx, (px, py) in enumerate(pts):
        role = 3 if idx == 0 else (2 if idx <= 4 else 1)
        for dx in (0, 1):
            for dy in (0, 1):
                plot(px + dx, py + dy, role)

    palette = ('', 'frame.hud', 'name', 'node.emu')
    out: list[Text] = []
    for r in range(height):
        row = Text(no_wrap=True, overflow='ellipsis')
        for c in range(width):
            bits = grid[r][c]
            if bits:
                row.append(chr(0x2800 | bits), style=palette[kind_grid[r][c]])
            else:
                row.append(' ')
        out.append(row)
    return tuple(out)


def _robot_posed() -> tuple[Any, Any, Any, Any, float]:
    """Cache the analytical floor-free standing humanoid mesh once for fast miniature splats."""
    cached = _ROBOT_POSE[0]
    if cached is not None:
        return cached
    import numpy as np
    from coaxial.graphics import gynoid
    from machine.body import figure

    who = gynoid.body(dressed=False, see=None, like=None, plates=True, own_head=False, built=False)
    pos, nrm = who.pose(figure.stand(), root=figure.rest())
    ctr = 0.5 * (pos.min(axis=0) + pos.max(axis=0))
    pos_c = (pos - ctr).astype(np.float32)
    reach = float(np.linalg.norm(pos_c, axis=1).max())
    packed = (pos_c, nrm.astype(np.float32), who.materials.astype(np.uint32),
              who.uv.astype(np.float32), reach)
    _ROBOT_POSE[0] = packed
    return packed


def _render_humanoid(width: int, height: int, yaw_deg: float) -> tuple[Text, ...]:
    """Floor-free miniature 3D truecolor Braille render of the standing humanoid robot."""
    import numpy as np
    from coaxial.graphics import engine, lit, shapes

    pos_c, nrm, mat, uv, reach = _robot_posed()
    m = shapes.view(yaw_deg, 8.0)
    fine = engine.fine(engine.camera(width, height, reach * ROBOT_MARGIN, distance=3.0, zoom=0.88))
    depth, rgba = lit.splat((pos_c, nrm, mat, uv), m, fine, np.zeros(3, dtype=np.float32))
    raw = lit.braille(depth, rgba, np.zeros_like(depth), width, height, colour=True, world=False)
    return _normalize_ansi(list(raw), width, height)


def _render_frame(kind: str, width: int, height: int, yaw_deg: float) -> tuple[Text, ...]:
    """Render one miniature 3D Braille frame for `kind` at `yaw_deg` with 360-deg margin."""
    if kind == 'atlas':
        return _render_atlas(width, height, yaw_deg)
    if kind == 'humanoid':
        return _render_humanoid(width, height, yaw_deg)
    if kind == 'board':
        from coaxial.graphics import wireframe
        art = wireframe.render(_board_quat(yaw_deg), width, height, zoom=0.90,
                               colour=True, horizon=False, tip=0.0, lift=BOARD_LIFT)
        return _normalize_ansi(art.splitlines(), width, height)
    from machine.body import figure
    pose0: dict[str, Any] = {'turn': figure.IDENT, 'at': (0.0, 0.0, 0.0)}
    if kind == 'quad':
        from coaxial.graphics import quadcopter
        raw = quadcopter.render(pose0, [(0.0, ROTOR_RADPS, MOTOR_C, DRIVE_C)] * 4, width, height,
                                yaw=yaw_deg, pitch=30.0, reach=0.68, world=False, colour=True)
        return _normalize_ansi(list(raw), width, height)
    if kind == 'helicopter':
        from coaxial.graphics import heli700
        raw = heli700.render(pose0, [(0.0, ROTOR_RADPS, MOTOR_C, DRIVE_C)], width, height,
                             yaw=yaw_deg, pitch=20.0, reach=1.28, world=False, colour=True)
        return _normalize_ansi(list(raw), width, height)
    if kind == 'heliquad':
        from coaxial.graphics import heliquad
        raw = heliquad.render(pose0, [(0.0, ROTOR_RADPS, MOTOR_C, DRIVE_C)] * 4, width, height,
                              yaw=yaw_deg, pitch=26.0, reach=1.12, world=False, colour=True, see=heliquad.SMALL)
        return _normalize_ansi(list(raw), width, height)
    if kind == 'ornithopter':
        from coaxial.graphics import ornithopter
        flap = FLAP_MIDDLE + FLAP_SWAY * math.sin(math.radians(yaw_deg * 2.0))
        raw = ornithopter.render(pose0, [(flap, WING_RADPS, MOTOR_C, DRIVE_C)] * 2, width, height,
                                 yaw=yaw_deg, pitch=24.0, reach=0.74, world=False, colour=True)
        return _normalize_ansi(list(raw), width, height)
    from coaxial.graphics import aerobat
    pose_aero: dict[str, Any] = {'turn': figure.IDENT, 'at': (0.0, 0.0, 0.0), 'controls': (0.0, 0.0, 0.0, 0.0)}
    raw = aerobat.render(pose_aero, [(0.0, ROTOR_RADPS, MOTOR_C, DRIVE_C)] * 2, width, height,
                         yaw=yaw_deg, pitch=24.0, reach=0.96, world=False, colour=True)
    return _normalize_ansi(list(raw), width, height)


def _bake(key: tuple[str, int, int], steps: int = N_FRAMES,
          seed: tuple[tuple[Text, ...], ...] | None = None,
          stop_check: bool = True) -> tuple[tuple[Text, ...], ...] | None:
    """Pre-bake `steps` evenly spaced yaw angles for `key`, reusing `seed` coarse angles where aligned."""
    kind, width, height = key
    step = 360.0 / steps
    stride = (steps // len(seed)) if (seed and steps % len(seed) == 0) else 0
    frames: list[tuple[Text, ...]] = []
    for i in range(steps):
        if stop_check and (_STOP.is_set() or (steps > N_COARSE and any(asked not in CACHE for asked in _QUEUE))):
            return None                                  # a page that has no picture yet goes before this one's finer turn
        if stride and i % stride == 0 and seed is not None:
            frames.append(seed[i // stride])
        else:
            frames.append(_render_frame(kind, width, height, 24.0 + i * step))
    return tuple(frames)


def _store(key: tuple[str, int, int], baked: tuple[tuple[Text, ...], ...]) -> None:
    with _LOCK:
        if len(CACHE) >= _MAX_CACHE and key not in CACHE:
            CACHE.pop(next(iter(CACHE)), None)
        CACHE[key] = baked


def _staged(key: tuple[str, int, int]) -> bool:
    """`key` baked one of its STAGES on: whether there are more yet."""
    had = CACHE.get(key)
    steps = next((n for n in STAGES if had is None or n > len(had)), None)
    if steps is None:
        return False
    baked = _bake(key, steps=steps, seed=had, stop_check=True)
    if baked is not None:
        _store(key, baked)
    return steps < N_FRAMES or baked is None


def _worker_loop() -> None:
    """The one baker: a stage of the page asked for last, then of the next in line, so that none waits for another's whole turn."""
    while True:
        with _WAKE:
            while not _QUEUE and not _STOP.is_set():
                _WAKE.wait(timeout=0.5)
            if _STOP.is_set():
                _PENDING.clear()
                _QUEUE.clear()
                return
            key = _QUEUE.pop(0)
        more = False
        try:
            more = _staged(key)
        except (OSError, RuntimeError, ValueError):
            pass
        finally:
            with _LOCK:
                if more and not _STOP.is_set():
                    _QUEUE.append(key)
                else:
                    _PENDING.discard(key)


def _ensure_worker() -> None:
    thr = _WORKER[0]
    if thr is None or not thr.is_alive():
        thr = threading.Thread(target=_worker_loop, name='menu-thumbs', daemon=True)
        _WORKER[0] = thr
        thr.start()


def frame(kind: str, width: int, height: int, now: float = 0.0,
          request_warm: bool = True) -> tuple[Text, ...] | None:
    """Cached miniature 3D Braille rows for `(kind, width, height)` at `now`, or None while warming."""
    key = (kind, max(8, int(width)), max(4, int(height)))
    cached = CACHE.get(key)
    if cached is not None:
        phase = (now / SPIN_PERIOD_S) % 1.0
        return cached[int(phase * len(cached)) % len(cached)]
    if not request_warm or _STOP.is_set():
        return None
    with _WAKE:
        if key not in CACHE and key not in _PENDING:
            _PENDING.add(key)
            _QUEUE.insert(0, key)
            _ensure_worker()
            _WAKE.notify()
    return None


def warm_sync(kind: str, width: int, height: int, steps: int = N_COARSE) -> tuple[Text, ...]:
    """Synchronously bake `(kind, width, height)` into the cache and return frame 0."""
    key = (kind, max(8, int(width)), max(4, int(height)))
    cached = CACHE.get(key)
    if cached is None or len(cached) < steps:
        baked = _bake(key, steps=steps, seed=cached, stop_check=False)
        assert baked is not None
        _store(key, baked)
        cached = baked
    return cached[0]


def reset_stop() -> None:
    """Allow background thumbnail baking when opening the front-page menu."""
    _STOP.clear()


def stop(timeout: float = 0.15) -> None:
    """Stop any running thumbnail baker thread cleanly when leaving the front-page menu."""
    _STOP.set()
    with _WAKE:
        _QUEUE.clear()
        _PENDING.clear()
        _WAKE.notify_all()
    thr = _WORKER[0]
    if thr is not None and thr.is_alive():
        thr.join(timeout=timeout)
