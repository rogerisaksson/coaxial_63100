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
from machine.process import tether
from terminal.ui.laid import Laid
from terminal.ui.screen import FPS_CAP, paced
from terminal.ui.stage import band_of, curtain, stage
from terminal.ui.taskbar import footer

#: Asymptotic creep parameters, reap timeout, and dot rows lit in the upper and lower Braille bar rows.
CREEP_TAU_S, CREEP_CAP, PROC_REAP_S = 1.8, 0.92, 2.0
WARMUP_ROWS = ((1, 2, 3), (0, 1, 2))
_PROCS: list = []
#: The boot capsules on the screen, the innermost last: a question is drawn in it (`asking`).
_UP: list = []
_PROCS_GEN: list = [0]
_PROCS_LOCK = threading.Lock()
#: The bar's most cells; on a page this wide it takes a third, on a narrower one all but a margin; the page's width
#: where none is told.
BAR_MOST, BAR_THIRD_COLS, BAR_MARGIN, PIPED_COLS = 46, 72, 14, 120
#: The boot capsule's bar: where its creep stops until a step is told, what it creeps by at each tick, the tick, s, how
#: far past a told step it may creep and how far in all.
BOOT_CEILING, BOOT_CREEP, BOOT_TICK_S, BOOT_AHEAD, BOOT_MOST = 0.90, 0.015, 0.04, 0.08, 0.95
#: Where a boot's capsule stands: painted, closed to all but its last frame, off the screen.
UP, CLOSED, OFF = 'up', 'closed', 'off'
#: Minimum visible boot-capsule duration on an interactive terminal so fast links never flicker, s.
BOOT_MIN_S = 0.35
#: How long the whole 100% bar stands on an interactive terminal vs a non-TTY smoke run, s.
BOOT_HOLD_S, WHOLE_S = 0.14, 0.06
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
    tether.hold(proc)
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


def _lit_bits(x0, filled, whole, rows):
    """The dots lit of the cell whose first column is `x0` by a bar `filled` dots long, `rows` its dot rows: in segments
    LED_PITCH apart, its last column and the `whole` bar lit throughout."""
    return sum(BRAILLE_BITS[dx][y] for dx in range(DOTS_X) for y in rows
               if x0 + dx < filled and (whole or x0 + dx == filled - 1 or (x0 + dx) % LED_PITCH != LED_PITCH - 1))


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
        dim = sum(BRAILLE_BITS[0][y] for y in ys)
        for col in range(cells):
            bits, style = dim, 'frame.hud'
            if col * DOTS_X < filled:
                bits = _lit_bits(col * DOTS_X, filled, clamped >= 1.0, ys)
                bits, style = (bits or dim, 'name') if col == tip_col else (bits, 'value')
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


def framed(inner, now):
    """`inner` as a boot capsule frames it: the terminal's chrome around it, on the tube."""
    return Crt(Chrome(inner, 'COAXIAL 63100', lock=True, tags=True, now=now))


class _Capsule:

    """The boot's progress capsule on `court`: what is done of it, its label, creeping on towards a ceiling between the
    steps told, painted by a thread of its own till it is closed."""

    def __init__(self, label, court):
        self.court, self.began = court, time.monotonic()
        self.phase = 'BUS TEARDOWN' if _is_teardown(label) else 'BUS INIT'
        #: Where the capsule stands: UP, CLOSED to all but its last frame, OFF the screen.
        self.share, self.label, self.ceiling, self.stands = 0.0, label, BOOT_CEILING, UP
        self.card = None                     # a question held in the progress's place (`asks`)
        self.lock, self.painting, self.stop = threading.Lock(), threading.Lock(), threading.Event()
        self.live = Live(self._frame(label, 0.0, 0.0, self.began),
                         console=court, screen=True, auto_refresh=False, transient=True)
        self.walker = threading.Thread(target=self._creep, daemon=True)

    def _frame(self, txt, sh, elapsed, now):
        inner = self.card
        if inner is None:
            inner = boot_panel(txt, sh, elapsed, now, self.court.size.width, phase=self.phase)
        return framed(inner, now)

    def asks(self, card):
        """A question's `card` shown in the progress's place; None, the progress again."""
        with self.lock:
            self.card = card
        self._paint()

    def _paint(self, allow_closed=False):
        with self.painting:
            now = time.monotonic()
            with self.lock:
                if self.stands == OFF or (self.stands == CLOSED and not allow_closed):
                    return
                sh, txt = self.share, self.label
            self.live.update(self._frame(txt, sh, now - self.began, now), refresh=True)

    def _creep(self):
        while not self.stop.is_set():
            with self.lock:
                if self.share < self.ceiling:
                    self.share = min(self.ceiling, self.share + BOOT_CREEP)
            self._paint()
            self.stop.wait(BOOT_TICK_S)

    def dismiss(self):
        """The capsule off the screen, once."""
        with self.painting:
            with self.lock:
                was, self.stands = self.stands, OFF
            if was != OFF:
                self.live.stop()

    def finish(self):
        """The bar whole for a moment, then off the screen."""
        with self.lock:
            was = self.stands
            self.stands, self.share = (CLOSED if was == UP else was), 1.0
        self.stop.set()
        if was != UP:
            return
        try:
            if self.walker.is_alive():
                self.walker.join(timeout=0.5)
            self._paint(allow_closed=True)
            dwell = (max(BOOT_HOLD_S, BOOT_MIN_S - (time.monotonic() - self.began))
                     if sys.stdout.isatty() else WHOLE_S)
            time.sleep(dwell)
        finally:
            self.dismiss()

    def step(self, share=None, text=None):
        """A step told: the `share` done and what comes next; none, the end."""
        if share is None:
            self.finish()
            return
        with self.lock:
            self.share = max(self.share, min(1.0, float(share)))
            self.ceiling = min(BOOT_MOST, float(share) + BOOT_AHEAD)
            if text:
                self.label = text


@contextmanager
def run_boot(label: str, court):
    """Drive `boot_panel` inside a transient alternate-screen `Live` capsule with deterministic teardown."""
    capsule = _Capsule(label, court)
    errored = False
    capsule.live.start()
    _UP.append(capsule)
    try:
        capsule.walker.start()
        yield capsule.step
    except BaseException:
        errored = True
        raise
    finally:
        _UP.remove(capsule)
        capsule.stop.set()
        try:
            if errored:
                if capsule.walker.is_alive():
                    capsule.walker.join(timeout=0.2)
            else:
                capsule.finish()
        finally:
            capsule.dismiss()


@contextmanager
def asking(card, label='FIRMWARE', court=None):
    """A question's `card` on the screen until the block ends, in the boot capsule that is up - one of its own
    under `label` on `court` (the stage's where none is given) where none is: the capsule, whose `step` says
    what comes after the answer."""
    if not _UP:
        with run_boot(label, court or stage()):
            with asking(card, label) as capsule:
                yield capsule
        return
    capsule = _UP[-1]
    capsule.asks(card)
    try:
        yield capsule
    finally:
        capsule.asks(None)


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


def _board_tasks(port, simulated, target):
    """The tasks of a page that reads a board: its firmware's images, the native board's core."""
    from tools.target import current
    tasks = []
    if not current.is_current():
        tasks.append(('images', 'STM32 FIRMWARE IMAGES',
                      lambda step: (step(0.1, 'NINJA DEBUG & RELEASE'), current.ensure(quiet=True))))
    from tools.cores import raster
    if not raster.current():
        tasks.append(_raster_task(raster))
    if not simulated and (target is None or str(port).startswith('native:')):
        from tools.cores import build, native
        if build.find_cc() is not None and not native.current():
            tasks.append(('board', 'STM32H753 BOARD & WORLD C11',
                          lambda step: (step(0.1, 'FIRMWARE & WORLD SIL'), native.ensure())))
    return tasks


def _raster_task(raster):
    """The drawings' core's."""
    return ('raster', '3D ENGINE & BRAILLE C11',
            lambda step: (step(RASTER_BEGUN, 'MESH, TRIANGLES & BRAILLE'), raster.ensure()))


def _sim_tasks():
    """The stand-ins' and the flights' cores'."""
    from tools.cores import aero, libm_quick, mppi, quick, stand
    cores = ((stand, 'STAND-IN & THERMAL C11'),
             (aero, 'FLIGHT AERO C11'),
             (mppi, 'MPPI TRAJECTORY C11'),
             (quick, 'FAST KERNEL GLUE C11'),
             (libm_quick, 'DETERMINISTIC LIBM C11'))
    if all(mod.current() for mod, _lbl in cores):
        return []
    return [('sim_cores', 'FLIGHT, STAND-IN & GLUE C11', _warm_group(cores))]


def _robot_tasks():
    """The robot's cores' and the meshes' of its head and its mechanism."""
    from coaxial.graphics import head_coax
    from tools.cores import identify, prefetch, vision, way, wbc
    cores, tasks = ((wbc, 'HUMANOID WBC C11'),
                    (prefetch, 'L1/L2/L3 CACHE LOADER C11'),
                    (identify, 'SYSID & KINEMATICS C11'),
                    (vision, 'STEREO SGM & VOXELS C11'),
                    (way, 'WAYFINDER & GAPS C11')), []
    if any(not mod.current() for mod, _lbl in cores):
        tasks.append(('cores', 'WBC, VISION & WAY C11', _warm_group(cores)))
    if not head_coax.robot_meshes_current():
        tasks.append(('robot_meshes', 'ROBOT 3D HEAD & MECHA MESHES', _warm_robot_meshes))
    return tasks


def _mesh_tasks(state):
    """The board's mesh's decimates', read into the front page's `state`."""
    from coaxial.draw import orientation
    from coaxial.graphics import preload as pickled
    from terminal import loader
    if pickled.whole(pickled.load(orientation.MODEL)):
        return []

    def warm_mesh(step):
        seen = [0]

        def on_step(line: str):
            seen[0] += 1
            step(min(TASK_MOST, seen[0] / 10.0), line.upper())

        loader.preload(state, interactive=False, on_step=on_step)
    return [('mesh', '3D MODEL DECIMATES & SHADOWS', warm_mesh)]


def cold_tasks(port: str, simulated: bool, state: dict, include_preload: bool = True,
               target=None) -> list:
    """Return `[(key, label, runner)]` for cold 3D/board/host C11 cores, robot meshes, and STL decimates."""
    from tools.cores import raster

    robot, craft = target == 'humanoid', target in _CRAFT_PAGES
    tasks = []
    if not craft and not robot:
        tasks += _board_tasks(port, simulated, target)
    elif not raster.current():
        tasks.append(_raster_task(raster))
    if not robot:
        tasks += _sim_tasks()
    if not craft:
        tasks += _robot_tasks()
    if include_preload and not craft and not robot:
        tasks += _mesh_tasks(state)
    return tasks


def _worked(slots, lock, idx, fn):
    """One task run, its share and what it is at told in `slots`[idx] [share, done, label, detail]."""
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


def _progress(snap, creep, shown) -> tuple[float, str, str, bool]:
    """(the share to show, never under `shown`, the label and the detail of the first task not done, whether all are) of
    `snap` (the tasks' slots), one not begun taken as far as `creep`."""
    done_n = sum(1 for s in snap if s[1])
    if done_n == len(snap):
        return 1.0, snap[-1][2], 'STEP %d OF %d  %s' % (len(snap), len(snap), 'READY'), True
    share = sum(1.0 if s[1] else max(s[0], creep) for s in snap) / len(snap)
    active = next(s for s in snap if not s[1])
    return (max(shown, min(TASKS_MOST, share)), active[2],
            'STEP %d OF %d  %s' % (min(len(snap), done_n + 1), len(snap), active[3]), False)


def run_in_curtain(live, keys, page, port: str, tasks: list) -> bool:
    """Run `tasks` concurrently inside an active `curtain(page)`, returning `False` on quit."""
    if not tasks:
        return True
    from tools.cores import raster
    lock = threading.Lock()
    slots = [[0.0, False, label, 'COMPILING'] for _key, label, _fn in tasks]
    began = time.monotonic()
    with raster.deferred():
        for idx, (_key, _label, fn) in enumerate(tasks):
            threading.Thread(target=_worked, args=(slots, lock, idx, fn), name='warmup-%d' % idx,
                             daemon=True).start()
        shown, all_done = 0.0, False
        try:
            while True:
                now = time.monotonic()
                elapsed = now - began
                with lock:
                    snap = [list(s) for s in slots]
                shown, label, detail, all_done = _progress(
                    snap, CREEP_CAP * (1.0 - math.exp(-elapsed / CREEP_TAU_S)), shown)
                live.update(compose(port, shown, label, detail, elapsed, page.size), refresh=True)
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
