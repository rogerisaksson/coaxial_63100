"""What a cold start lays before the front page, a task each: the cores, the images, the meshes.

    todo = cold.tasks(port, simulated, state, target='quad')   # [(key, label, runner)]: what the page asked for is without
    cold.refused(runner, step)                                 # a task run: '', or why its product is not here
    cold.stop()                                                # the processes the meshes are made in ended

A core is a task of its own, so the curtain (`terminal.warmup`) has them compiled side by side, `build` holding the
compilers to the processors there are: in two rows, one after another, the last was laid 36 s after the first began. The
cores are setup's own list (`tools.dev.environment.CORES`), the board's apart.
"""
import functools
import importlib.util
import os
import subprocess
import sys
import threading

from machine.process import tether

#: The cores by what asks for them, each as the curtain names it: a drawing, a board's stand-in and a flight, the robot.
DRAWN = {'raster': '3D ENGINE & BRAILLE C11'}
FLOWN = {'stand': 'STAND-IN & THERMAL C11', 'aero': 'FLIGHT AERO C11', 'mppi': 'MPPI TRAJECTORY C11',
         'quick': 'FAST KERNEL GLUE C11', 'libm_quick': 'DETERMINISTIC LIBM C11', 'blas_quick': 'FIXED-ORDER PRODUCTS C11'}
WALKED = {'wbc': 'HUMANOID WBC C11', 'prefetch': 'L1/L2/L3 CACHE LOADER C11', 'identify': 'SYSID & KINEMATICS C11',
          'vision': 'STEREO SGM & VOXELS C11', 'way': 'WAYFINDER & GAPS C11'}
#: The pages of a machine that flies.
CRAFTS = frozenset(('quad', 'helicopter', 'ornithopter', 'aerobat'))
#: What a task shows as it begins, a core's and the robot's meshes', and the most one not done shows; the lines a mesh's
#: decimates are made in; how long a process that is ended is waited for, s.
BEGUN, MESHES_BEGUN, TASK_MOST, MESH_LINES, PROC_REAP_S = 0.1, 0.05, 0.95, 10.0, 2.0
#: Why a core is not here where its loader kept no word of it.
UNSAID = 'not built, and nothing said why'
_PROCS: list = []
_PROCS_GEN: list = [0]
_PROCS_LOCK = threading.Lock()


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


def stop():
    """The processes a task made its product in ended: the curtain left before it was done."""
    with _PROCS_LOCK:
        _PROCS_GEN[0] += 1
        procs = list(_PROCS)
    for proc in procs:
        close_proc(proc)


def refused(runner, step):
    """A task's `runner` run, `step(share, detail)` told: '' where its product is here now, else why it is not."""
    try:
        runner(step)
    except Exception as fault:          # whatever a task raises is its product's, and the page goes on without it
        return str(fault) or type(fault).__name__
    return ''


def _core(name):
    """The core `name`'s module."""
    return importlib.import_module('tools.cores.' + name)


def _laid(name, step):
    """The core `name` built and loaded; one that is not here after is raised with its loader's words (`found.WHY`)."""
    from tools.cores import found
    core = _core(name)
    step(BEGUN, '%s.C' % name.upper())
    core.ensure()
    if not core.current():
        raise RuntimeError(found.WHY.get(getattr(core, 'NAMED', name), UNSAID))


def _cores(named):
    """The tasks of the cores `named` ({name: label}) that are not here."""
    return [(name, label, functools.partial(_laid, name)) for name, label in named.items() if not _core(name).current()]


def _robot_meshes(step):
    """Build cold coaxial robot head/face/mecha `.npz` caches in a child process so the UI stays 30 FPS; the last word of
    one that fails raised."""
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
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace')
    tether.hold(proc)
    with _PROCS_LOCK:
        aborted = _PROCS_GEN[0] != gen
        if not aborted:
            _PROCS.append(proc)
    if aborted:
        close_proc(proc)
        return
    word = ''
    try:
        for raw in proc.stdout or ():
            word = raw.strip() or word
            share_s, _, detail = word.partition('|')
            try:
                step(float(share_s), detail)
            except ValueError:              # a word that is no step: a warning's, a traceback's
                pass
        try:
            proc.wait(timeout=PROC_REAP_S)
        except subprocess.TimeoutExpired:
            pass
    finally:
        close_proc(proc)
        with _PROCS_LOCK:
            left = proc in _PROCS
            if left:
                _PROCS.remove(proc)
    if left and proc.returncode:
        raise RuntimeError(word)


def _drawable():
    """Whether this Python has the kernel the robot's solids are cut with: none is made for an arm64 Windows, where the
    robot's page says so itself."""
    from tools.dev.suites_views import CAD
    return importlib.util.find_spec(CAD) is not None


def _images(step):
    """The firmware's images, built by its own ninja."""
    from tools.target import current
    step(BEGUN, 'NINJA DEBUG & RELEASE')
    current.ensure(quiet=True)


def _board(step):
    """The native board's libraries: the firmware and its world on this host."""
    from tools.cores import native
    step(BEGUN, 'FIRMWARE & WORLD SIL')
    native.ensure()


def _board_tasks(port, simulated, target):
    """The tasks of a page that reads a board: its firmware's images, the native board's core."""
    from tools.target import current
    todo = [] if current.is_current() else [('images', 'STM32 FIRMWARE IMAGES', _images)]
    if not simulated and (target is None or str(port).startswith('native:')):
        from tools.cores import build, native
        if build.find_cc() is not None and not native.current():
            todo.append(('board', 'STM32H753 BOARD & WORLD C11', _board))
    return todo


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
            step(min(TASK_MOST, seen[0] / MESH_LINES), line.upper())

        loader.preload(state, interactive=False, on_step=on_step)
    return [('mesh', '3D MODEL DECIMATES & SHADOWS', warm_mesh)]


def tasks(port, simulated, state, include_preload=True, target=None):
    """[(key, label, runner)] of what the page `target` - None the front page, which is all of them - is without: the
    board's images and core, the cores that are not here, the robot's meshes, the board's model into `state`."""
    from coaxial.graphics import head_coax
    robot, craft = target == 'humanoid', target in CRAFTS
    todo = _board_tasks(port, simulated, target) if not craft and not robot else []
    todo += _cores({**DRAWN, **({} if robot else FLOWN), **({} if craft else WALKED)})
    if not craft and _drawable() and not head_coax.robot_meshes_current():
        todo.append(('robot_meshes', 'ROBOT 3D HEAD & MECHA MESHES', _robot_meshes))
    if include_preload and not craft and not robot:
        todo += _mesh_tasks(state)
    return todo
