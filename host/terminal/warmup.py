"""Centered Braille progress screen shown before the menu while 3D and host C11 cores compile."""
from contextlib import contextmanager
import math
import os
import subprocess
import sys
import threading
import time

from rich import box
from rich.align import Align
from rich.console import Group
from rich.panel import Panel
from rich.live import Live
from rich.text import Text

from coaxial.draw.cross_section import BRAILLE, BRAILLE_BITS, DOTS_X, LED_PITCH
from terminal.compiling import SPIN, SPIN_HZ
from terminal.ui.chrome import Chrome, Crt
from terminal.ui.console import Keys
from terminal.ui.laid import Laid
from terminal.ui.screen import FPS_CAP, paced
from terminal.ui.stage import band_of, curtain, stage
from terminal.ui.taskbar import footer

#: Asymptotic creep parameters, reap timeout, and dot rows lit in the upper and lower Braille bar rows.
CREEP_TAU_S, CREEP_CAP, PROC_REAP_S = 1.8, 0.92, 2.0
WARMUP_ROWS = ((1, 2, 3), (0, 1, 2))
_PROCS: list = []
_PROCS_GEN: list = [0]
_PROCS_LOCK = threading.Lock()
#: The bar's most cells; on a page this wide it takes a third, on a narrower one all but a margin; the page's width
#: where none is told.
BAR_MOST, BAR_THIRD_COLS, BAR_MARGIN, PIPED_COLS = 46, 72, 14, 120
#: The boot capsule's bar: where its creep stops until a step is told, what it creeps by at each tick, the tick, s, how
#: far past a told step it may creep and how far in all.
BOOT_CEILING, BOOT_CREEP, BOOT_TICK_S, BOOT_AHEAD, BOOT_MOST = 0.90, 0.015, 0.04, 0.08, 0.95
#: How long the whole bar stands before the page takes over, s.
WHOLE_S = 0.06
#: What a task just begun shows, the robot's meshes' and the raster core's; the most one not done shows, and all of them.
MESHES_BEGUN, RASTER_BEGUN, TASK_MOST, TASKS_MOST = 0.05, 0.15, 0.95, 0.99


def close_proc(proc):
    """Terminate process tree if running, close stdout pipe, and reap `proc` within `PROC_REAP_S`."""
    if proc.poll() is None:
        from tools.dev import focus
        focus.kill_tree(proc.pid)
        try:
            proc.kill()
        except OSError:
            pass
    if proc.stdout is not None:
        try:
            proc.stdout.close()
        except OSError:
            pass
    try:
        proc.wait(timeout=PROC_REAP_S)
    except (OSError, subprocess.TimeoutExpired):
        pass


def _warm_group(group):
    """Return a warmup runner compiling every cold C11 core in `group` sequentially within its slot."""
    def _run(step):
        cold = [(mod, lbl) for mod, lbl in group if not mod.current()]
        for k, (mod, lbl) in enumerate(cold):
            step((k + 0.1) / max(1, len(cold)), lbl)
            mod.ensure()
    return _run


def _warm_robot_meshes(step):
    """Build cold coaxial robot head/face/mecha `.npz` caches in a child process so the UI stays 30 FPS."""
    from tools import REPO
    host = os.path.join(REPO, 'host')
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in (host, os.environ.get('PYTHONPATH')) if p))
    code = ('from coaxial.graphics import head_coax; '
            'head_coax.warm_robot_meshes(lambda s, d: print(f"{s:.2f}|{d}", flush=True))')
    step(MESHES_BEGUN, 'MECHA & FACE PARTITION')
    with _PROCS_LOCK:
        gen = _PROCS_GEN[0]
    proc = subprocess.Popen(
        [sys.executable, '-X', 'utf8', '-c', code], cwd=host, env=env,
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, encoding='utf-8', errors='replace')
    with _PROCS_LOCK:
        if _PROCS_GEN[0] != gen:
            aborted = True
        else:
            aborted = False
            _PROCS.append(proc)
    if aborted:
        close_proc(proc)
        return
    try:
        for raw in proc.stdout or ():
            share_s, sep, detail = raw.strip().partition('|')
            if sep:
                try:
                    step(float(share_s), detail)
                except ValueError:
                    pass
        try:
            proc.wait(timeout=PROC_REAP_S)
        except subprocess.TimeoutExpired:
            pass
    finally:
        close_proc(proc)
        with _PROCS_LOCK:
            if proc in _PROCS:
                _PROCS.remove(proc)


def _stop_procs():
    """Terminate any running warmup child processes when the user exits the warmup curtain early."""
    with _PROCS_LOCK:
        _PROCS_GEN[0] += 1
        procs = list(_PROCS)
    for proc in procs:
        close_proc(proc)


def braille_bar(share: float, cells: int) -> Text:
    """Two-row segmented Braille progress bar `cells` wide for `share` in `[0, 1]`."""
    cells = max(8, int(cells))
    wide = cells * DOTS_X
    clamped = max(0.0, min(1.0, float(share)))
    filled = int(clamped * wide + 0.5)
    tip_col = (min(filled, wide - 1) // DOTS_X) if 0 < filled < wide else -1
    out = Text(no_wrap=True)
    for r_idx, ys in enumerate(WARMUP_ROWS):
        if r_idx:
            out.append('\n')
        for col in range(cells):
            x0 = col * DOTS_X
            bits = 0
            if x0 < filled:
                for dx in range(DOTS_X):
                    x = x0 + dx
                    if x < filled and (clamped >= 1.0 or x == filled - 1
                                       or x % LED_PITCH != LED_PITCH - 1):
                        for y in ys:
                            bits |= BRAILLE_BITS[dx][y]
                if col == tip_col and not bits:
                    for y in ys:
                        bits |= BRAILLE_BITS[0][y]
                style = 'name' if col == tip_col else 'value'
            else:
                for y in ys:
                    bits |= BRAILLE_BITS[0][y]
                style = 'frame.hud'
            out.append(chr(BRAILLE + bits), style=style)
    return out


def remaining_text(share: float) -> str:
    """Percentage left to compile as uppercase text, `100% REMAINING` down to `0% REMAINING`."""
    clamped = max(0.0, min(1.0, float(share)))
    return '%d%% REMAINING' % max(0, min(100, int(round(100.0 * (1.0 - clamped)))))


_TEARDOWN_PREFIXES = ('STOPPING', 'UNLINKING', 'CLOSING')


def _is_teardown(label: str) -> bool:
    """Whether `label` describes a bus/Renode shutdown rather than startup."""
    return str(label).upper().startswith(_TEARDOWN_PREFIXES)


def boot_panel(label: str, share: float, elapsed_s: float, now: float, width: int = 58, phase: str | None = None):
    """Centered MU/TH/UR Braille progress capsule for `stage.boot` page transitions."""
    from terminal.ui import phosphor
    cells = max(24, min(BAR_MOST, width // 3 if width >= BAR_THIRD_COLS else width - BAR_MARGIN))
    spin = SPIN[int(now * SPIN_HZ) % len(SPIN)]
    mins, secs = divmod(max(0, int(elapsed_s)), 60)
    pct = max(0, min(100, int(round(max(0.0, min(1.0, share)) * 100.0))))
    right = '%3d%%  %d:%02d' % (pct, mins, secs)
    left_room = max(8, cells - len(right) - 3)
    tag = '[%s]' % str(label).upper()[:max(1, left_room - 2)]
    head = Text.assemble((spin, 'value'), ' ', (tag.ljust(left_room), 'name'), ' ', (right, 'label'))
    head.no_wrap = True
    body = Group(head, Text(''), braille_bar(share, cells))
    kind = phase or ('BUS TEARDOWN' if _is_teardown(label) else 'BUS INIT')
    card = Panel(body, title=Text(' %s :: %s ' % (phosphor.TICKER_ID, kind), style='label'),
                 title_align='left', box=box.HEAVY, border_style='frame.hud',
                 padding=(1, 2), width=cells + 6)
    return Align(card, align='center', vertical='middle')


@contextmanager
def run_boot(label: str, court):
    """Drive `boot_panel` inside a transient alternate-screen `Live` capsule with deterministic teardown."""
    began = time.monotonic()
    phase = 'BUS TEARDOWN' if _is_teardown(label) else 'BUS INIT'
    state = {'share': 0.0, 'label': label, 'ceiling': BOOT_CEILING, 'closed': False}
    lock = threading.Lock()
    paint_lock = threading.Lock()
    stop = threading.Event()

    def _frame(txt, sh, elapsed, now):
        return Crt(Chrome(boot_panel(txt, sh, elapsed, now, court.size.width, phase=phase),
                          'COAXIAL 63100', lock=True, tags=True, now=now))

    live_bar = Live(_frame(label, 0.0, 0.0, began),
                    console=court, screen=True, auto_refresh=False, transient=True)

    def _paint(allow_closed=False):
        with paint_lock:
            now = time.monotonic()
            with lock:
                if state['closed'] and not allow_closed:
                    return
                sh, txt = state['share'], state['label']
            live_bar.update(_frame(txt, sh, now - began, now), refresh=True)

    def creep():
        while not stop.is_set():
            with lock:
                if state['share'] < state['ceiling']:
                    state['share'] = min(state['ceiling'], state['share'] + BOOT_CREEP)
            _paint()
            stop.wait(BOOT_TICK_S)

    walker = threading.Thread(target=creep, daemon=True)
    dismissed = [False]

    def _stop_live():
        with lock:
            state['closed'] = True
        with paint_lock:
            if not dismissed[0]:
                dismissed[0] = True
                live_bar.stop()

    def finish():
        with lock:
            was = state['closed']
            state['closed'], state['share'] = True, 1.0
        stop.set()
        if not was:
            try:
                if walker.is_alive():
                    walker.join(timeout=0.5)
                _paint(allow_closed=True)
                time.sleep(WHOLE_S)
            finally:
                _stop_live()

    def step(share=None, text=None):
        if share is None:
            finish()
            return
        with lock:
            state['share'] = max(state['share'], min(1.0, float(share)))
            state['ceiling'] = min(BOOT_MOST, float(share) + BOOT_AHEAD)
            if text:
                state['label'] = text

    errored = False
    live_bar.start()
    try:
        walker.start()
        yield step
    except BaseException:
        errored = True
        raise
    finally:
        stop.set()
        try:
            if errored:
                if walker.is_alive():
                    walker.join(timeout=0.2)
            else:
                finish()
        finally:
            _stop_live()


def compose(port: str, share: float, label: str, detail: str, elapsed: float, size=None) -> Laid:
    """Full-screen layout centering the Braille progress panel inside the CRT Chrome HUD."""
    width = size.width if size else PIPED_COLS
    bar_cells = min(BAR_MOST, max(24, width // 3))
    pct = remaining_text(share)
    spin = SPIN[int(max(0.0, elapsed) * SPIN_HZ) % len(SPIN)]
    left_room = max(8, bar_cells - len(pct) - 3)
    head = Text.assemble((spin, 'value'), ' ', (label[:left_room].ljust(left_room), 'name'),
                         ' ', (pct, 'value'))
    head.no_wrap = True
    clk = '%d:%02d' % (int(elapsed) // 60, int(elapsed) % 60)
    det_room = max(8, bar_cells - len(clk) - 1)
    foot = Text.assemble((detail[:det_room].ljust(det_room), 'label'), ' ', (clk, 'label'))
    foot.no_wrap = True
    body = Group(head, Text(''), braille_bar(share, bar_cells), Text(''), foot)
    card = Panel(body, title=Text(' COMPILING 3D & HOST CORES ', style='name'),
                 title_align='left', box=box.HEAVY, border_style='frame.hud',
                 padding=(1, 2), width=bar_cells + 6)
    centred = Chrome(Align(card, align='center', vertical='middle'),
                     'COAXIAL 63100', lock=True, tags=True)
    bar = footer((('Q', 'EXIT'),))
    whole = Laid()
    whole.split_column(
        Laid(band_of('COAXIAL 63100', 'PORT: %s' % port, Text('WARMING CORES', style='bar.dim')),
               size=1),
        Laid(centred, name='body'),
        Laid(bar, size=bar.row_count),
    )
    return whole


_CRAFT_PAGES = frozenset(('quad', 'helicopter', 'ornithopter', 'aerobat'))


def cold_tasks(port: str, simulated: bool, state: dict, include_preload: bool = True,
               target=None) -> list:
    """Return `[(key, label, runner)]` for cold 3D/board/host C11 cores, robot meshes, and STL decimates."""
    from tools.cores import raster

    want_board = target not in _CRAFT_PAGES and target != 'humanoid'
    want_sim = target != 'humanoid'
    want_robot = target not in _CRAFT_PAGES
    want_mesh = include_preload and want_board
    tasks = []
    if want_board:
        from tools.target import current
        if not current.is_current():
            tasks.append(('images', 'STM32 FIRMWARE IMAGES',
                          lambda step: (step(0.1, 'NINJA DEBUG & RELEASE'),
                                        current.ensure(quiet=True))))
    if not raster.current():
        tasks.append(('raster', '3D ENGINE & BRAILLE C11',
                      lambda step: (step(RASTER_BEGUN, 'MESH, TRIANGLES & BRAILLE'),
                                    raster.ensure())))
    if want_board and not simulated and (target is None or str(port).startswith('native:')):
        from tools.cores import build, native
        if build.find_cc() is not None and not native.current():
            tasks.append(('board', 'STM32H753 BOARD & WORLD C11',
                          lambda step: (step(0.1, 'FIRMWARE & WORLD SIL'),
                                        native.ensure())))
    if want_sim:
        from tools.cores import aero, libm_quick, mppi, quick, stand
        sim_cores = ((stand, 'STAND-IN & THERMAL C11'),
                     (aero, 'FLIGHT AERO C11'),
                     (mppi, 'MPPI TRAJECTORY C11'),
                     (quick, 'FAST KERNEL GLUE C11'),
                     (libm_quick, 'DETERMINISTIC LIBM C11'))
        if any(not mod.current() for mod, _lbl in sim_cores):
            tasks.append(('sim_cores', 'FLIGHT, STAND-IN & GLUE C11', _warm_group(sim_cores)))
    if want_robot:
        from coaxial.graphics import head_coax
        from tools.cores import identify, prefetch, vision, way, wbc
        host_cores = ((wbc, 'HUMANOID WBC C11'),
                      (prefetch, 'L1/L2/L3 CACHE LOADER C11'),
                      (identify, 'SYSID & KINEMATICS C11'),
                      (vision, 'STEREO SGM & VOXELS C11'),
                      (way, 'WAYFINDER & GAPS C11'))
        if any(not mod.current() for mod, _lbl in host_cores):
            tasks.append(('cores', 'WBC, VISION & WAY C11', _warm_group(host_cores)))
        if not head_coax.robot_meshes_current():
            tasks.append(('robot_meshes', 'ROBOT 3D HEAD & MECHA MESHES', _warm_robot_meshes))
    if want_mesh:
        from coaxial.draw import orientation
        from coaxial.graphics import preload as pickled
        from terminal import loader
        if not pickled.whole(pickled.load(orientation.MODEL)):
            def _warm_mesh(step):
                seen = [0]

                def on_step(line: str):
                    seen[0] += 1
                    step(min(TASK_MOST, seen[0] / 10.0), line.upper())

                loader.preload(state, interactive=False, on_step=on_step)
            tasks.append(('mesh', '3D MODEL DECIMATES & SHADOWS', _warm_mesh))
    return tasks


def run_in_curtain(live, keys, page, port: str, tasks: list) -> bool:
    """Run `tasks` concurrently inside an active `curtain(page)`, returning `False` on quit."""
    if not tasks:
        return True
    from tools.cores import raster
    lock = threading.Lock()
    slots = [[0.0, False, label, 'COMPILING'] for _key, label, _fn in tasks]
    began = time.monotonic()

    def worker(idx: int, fn):
        def step(sub_share: float, detail: str = ''):
            with lock:
                slots[idx][0] = max(slots[idx][0], min(TASK_MOST, float(sub_share)))
                if detail:
                    slots[idx][3] = detail

        try:
            fn(step)
        finally:
            with lock:
                slots[idx][0] = 1.0
                slots[idx][1] = True

    with raster.deferred():
        for idx, (_key, _label, fn) in enumerate(tasks):
            threading.Thread(target=worker, args=(idx, fn), name='warmup-%d' % idx,
                             daemon=True).start()

        shown = 0.0
        all_done = False
        try:
            while True:
                now = time.monotonic()
                elapsed = now - began
                creep = CREEP_CAP * (1.0 - math.exp(-elapsed / CREEP_TAU_S))
                with lock:
                    snap = [list(s) for s in slots]
                done_n = sum(1 for s in snap if s[1])
                all_done = done_n == len(snap)
                eff = [1.0 if s[1] else max(s[0], creep) for s in snap]
                shown = 1.0 if all_done else max(shown, min(TASKS_MOST, sum(eff) / len(snap)))
                active = next((s for s in snap if not s[1]), snap[-1])
                step_no = len(snap) if all_done else min(len(snap), done_n + 1)
                detail = 'STEP %d OF %d  %s' % (step_no, len(snap),
                                                'READY' if all_done else active[3])
                live.update(compose(port, shown, active[2], detail, elapsed, page.size),
                            refresh=True)
                if all_done:
                    time.sleep(WHOLE_S)
                    return True
                leave, _moved, typed = paced(keys, max(0.0, (1.0 / FPS_CAP) - (time.monotonic() - now)))
                if leave == 'quit' or any(k in ('q', 'Q') for k in typed):
                    return False
        finally:
            if not all_done:
                _stop_procs()


def ensure(port: str, tasks: list) -> bool:
    """Open a temporary `curtain` to run `tasks` before a direct view; `False` if quit."""
    if not tasks:
        return True
    page = stage()
    if not page.is_terminal:
        for _key, _label, fn in tasks:
            fn(lambda *_a: None)
        return True
    with curtain(page) as live, Keys(True, quits=frozenset(), menus=frozenset()) as keys:
        return run_in_curtain(live, keys, page, port, tasks)
