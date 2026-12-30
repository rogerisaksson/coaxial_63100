"""What a start finds behind its sources, a task each: cores, images, a page's machine, meshes.

    todo = cold.tasks(port, simulated, state, page=quad)       # [(key, label, runner)]: what the page asked for is without
    cold.refused(runner, step)                                 # a task run: '', or why its product is not here
    cold.stop()                                                # the processes the tasks began ended

A core is a task of its own, so the curtain (`terminal.warmup`) has them compiled side by side, `build` holding the
compilers to the processors there are: in two rows, one after another, the last was laid 36 s after the first began. The
cores are setup's own list (`tools.dev.environment.CORES`), the board's apart.
"""
import contextlib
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
         'sound': 'CRAFT SOUND C11', 'quick': 'FAST KERNEL GLUE C11', 'libm_quick': 'DETERMINISTIC LIBM C11',
         'blas_quick': 'FIXED-ORDER PRODUCTS C11'}
WALKED = {'wbc': 'HUMANOID WBC C11', 'prefetch': 'L1/L2/L3 CACHE LOADER C11', 'identify': 'SYSID & KINEMATICS C11',
          'vision': 'STEREO SGM & VOXELS C11', 'way': 'WAYFINDER & GAPS C11'}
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


@contextlib.contextmanager
def _ours(start):
    """The process `start` begins, a task's own while the task reads it: ended as the task leaves it, or by `stop` - one
    begun as the curtain was left with it."""
    with _PROCS_LOCK:
        gen = _PROCS_GEN[0]
    proc = start()
    tether.hold(proc)
    with _PROCS_LOCK:
        _PROCS.append(proc)
        late = _PROCS_GEN[0] != gen
    try:
        if late:
            close_proc(proc)
        yield proc
    finally:
        close_proc(proc)
        with _PROCS_LOCK:
            _PROCS.remove(proc)


def _robot_meshes(step):
    """Build cold coaxial robot head/face/mecha `.npz` caches in a child process so the UI stays 30 FPS; where they are not
    here after, its last word raised."""
    from coaxial.graphics import head_coax
    from tools import REPO
    host = os.path.join(REPO, 'host')
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in (host, os.environ.get('PYTHONPATH')) if p))
    code = ('from coaxial.graphics import head_coax; '
            'head_coax.warm_robot_meshes(lambda s, d: print(f"{s:.2f}|{d}", flush=True))')

    def drawing():
        """The process they are made in."""
        return subprocess.Popen([sys.executable, '-X', 'utf8', '-c', code], cwd=host, env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, encoding='utf-8', errors='replace')
    step(MESHES_BEGUN, 'MECHA & FACE PARTITION')
    word = ''
    with _ours(drawing) as proc:
        for raw in proc.stdout or ():
            word = raw.strip() or word
            share_s, _, detail = word.partition('|')
            with contextlib.suppress(ValueError):       # a word that is no step: a warning's, a traceback's
                step(float(share_s), detail)
        with contextlib.suppress(subprocess.TimeoutExpired):
            proc.wait(timeout=PROC_REAP_S)
    if not head_coax.robot_meshes_current():
        raise RuntimeError(word or UNSAID)


def _law(machine, step):
    """`machine`'s control system compiled for its sources in a process of its own (`tools.sim.warmed`), each step told; one
    behind them still is raised with the compile's last words."""
    from tools.sim import warmed
    with _ours(lambda: warmed.started([machine])) as run:
        said = warmed.told(run, lambda _machine, share, text: step(share, text))
    if warmed.behind([machine]):
        raise RuntimeError('; '.join(said.values()) or UNSAID)


def _laws(machine):
    """The task of the control system of `machine`, None none, where it is behind its sources: under the curtain, whose Q
    leaves; in its page's own strip the keys were read by nobody, for the robot's 27 to 100 s."""
    from tools.sim import warmed
    if machine is None or not warmed.behind([machine]):
        return []
    return [('law', '%s CONTROL SYSTEM' % machine.upper(), functools.partial(_law, machine))]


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
    from tools.cores import native_library
    step(BEGUN, 'FIRMWARE & WORLD SIL')
    native_library.ensure()


def _board_tasks(port, simulated, page):
    """The tasks of a `page` that reads a board, None the front page: its firmware's images, the native board's core."""
    from tools.target import current
    todo = [] if current.is_current() else [('images', 'STM32 FIRMWARE IMAGES', _images)]
    if simulated or not (page is None or str(port).startswith('native:')):
        return todo
    from tools.cores import build, native_library
    if build.find_cc() is not None and not native_library.current():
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


def tasks(port, simulated, state, include_preload=True, page=None):
    """[(key, label, runner)] of what `page` - its module, None the front page, which is all of them - is without: the
    board's images and core, the cores that are not here, the control system of the machine it lays (its COMPILED), the
    robot's meshes, the board's model into `state`. The front page has the machines' compiled behind it
    (`terminal.compiling`)."""
    from coaxial.graphics import head_coax
    from tools.sim import warmed
    machine = getattr(page, 'COMPILED', None)
    robot, craft = machine == warmed.ROBOT, machine not in (None, warmed.ROBOT)
    todo = _board_tasks(port, simulated, page) if machine is None else []
    todo += _cores({**DRAWN, **({} if robot else FLOWN), **({} if craft else WALKED)})
    todo += _laws(machine)
    if not craft and _drawable() and not head_coax.robot_meshes_current():
        todo.append(('robot_meshes', 'ROBOT 3D HEAD & MECHA MESHES', _robot_meshes))
    if include_preload and machine is None:
        todo += _mesh_tasks(state)
    return todo
