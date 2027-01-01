"""The loader: reads pages/, lists them on the front page, preloads, and runs the pick in-process."""
from coaxial.audio import aired
from coaxial.devices import owning
from coaxial.errors import RigError
from machine.rig import links
from terminal import code_loaded
from terminal.ui.screen import PORT
import argparse
import ctypes
import importlib
import inspect
import os
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))

#: What a view exits with for the front page (the start menu's 0): not 0 (that
#: is all), not 130 (Ctrl+C).
TO_MENU = 64
#: What a page leaves with where the firmware question's LATER handed the boards to a host from git: the loader
#: runs that host once the loader's own pages are let go (`owning.handed`, tools/target/hosts.py).
HANDED = 65
#: The front page answers with FIRST + the entry's index - a view with a page
#: picked off the start menu over the view too -; a second question's later options
#: take codes past the list.
FIRST = 101
#: The pages with a model of their own, that read no board's mesh.
OWN_MODEL = ('humanoid', 'quad', 'helicopter', 'heliquad', 'ornithopter', 'aerobat')
#: A megabyte and a gigabyte, bytes; Linux's page count of this process.
MIB, GIB, STATM = 2**20, 2**30, '/proc/self/statm'
#: Single-worker 3D GPU renderers `(module, function, laid)` pre-warmed on menu hover or direct CLI launch.
HOVER_AHEAD = {
    'imu': ('coaxial.draw.easel', 'render', False),
    'quad': ('coaxial.graphics.quadcopter', 'render', True),
    'heliquad': ('coaxial.graphics.heliquad', 'render', True),
    'helicopter': ('coaxial.graphics.heli700', 'render', True),
    'ornithopter': ('coaxial.graphics.ornithopter', 'render', True),
    'aerobat': ('coaxial.graphics.aerobat', 'render', True),
    'humanoid': ('coaxial.graphics.gynoid', 'render', True),
}


def answer(leaving):
    """A view's answer off where the view left (`bindings.act_on`): the front page,
    a page's code, or 0 - out of the terminal."""
    return TO_MENU if leaving == 'menu' else (leaving if isinstance(leaving, int) else 0)


def pages():
    """Every page under pages/, in ORDER: the modules themselves."""
    folder = os.path.join(HERE, 'pages')
    found = [importlib.import_module('terminal.pages.' + name[:-3])
             for name in sorted(os.listdir(folder))
             if name.endswith('.py') and not name.startswith('_')]
    return sorted(found, key=lambda page: page.ORDER)


def listing():
    """What the front page draws and answers with, off the pages: ENTRIES as
    (key, headline, what); SUB as {entry: (caption, ((key, name, what,
    code), ...))} for a page with items; OPEN as {name: (entry, pick)},
    the views the front page reopens on; and PICKS, {code: (page, name)}
    - what each answer means.
    """
    entries, sub, opens, picks = [], {}, {}, {}
    listed = pages()
    extra = FIRST + len(listed)
    for i, page in enumerate(listed):
        entries.append((page.KEY, page.HEADLINE, page.WHAT))
        items = getattr(page, 'ITEMS', None)
        if not items:
            picks[FIRST + i] = (page, page.NAME)
            continue
        caption, options = items
        rows = []
        for k, (key, headline, what, name) in enumerate(options):
            if k == 0:
                code = FIRST + i
            else:
                code, extra = extra, extra + 1
            rows.append((key, headline, what, code))
            picks[code] = (page, name)
            opens[name] = (i, k)
        sub[i] = (caption, tuple(rows))
    return tuple(entries), sub, opens, picks


def names():
    """Every name a page or an item answers to, for the command line."""
    return [name for _page, name in listing()[3].values()]


def by_name(name):
    """(page, name) for a page's or an item's name."""
    for page, pick in listing()[3].values():
        if pick == name:
            return page, pick
    raise KeyError(name)


def call(main, argv):
    """A view's `main` with `argv` as the view's command line - handed the list
    where `main` takes one, put in sys.argv where `main` reads that."""
    if inspect.signature(main).parameters:
        return main(argv)
    saved, sys.argv = sys.argv, [main.__module__ + '.py'] + list(argv)
    try:
        return main()
    finally:
        sys.argv = saved


def common(args, *, fusta=False):
    """The flags every view takes, off the loader's own: --port, --simulated,
    --frames, and optional --fusta. No page sets --hz: every view draws at FPS_CAP."""
    argv = ['--port', args.port]
    if fusta and getattr(args, 'fusta', None):
        argv += ['--fusta', args.fusta]
    if args.simulated:
        argv.append('--simulated')
    if args.frames:
        argv += ['--frames', str(args.frames)]
    return argv


def _resident_windows():
    """The process's resident set by Windows' own count."""
    class Counters(ctypes.Structure):
        _fields_ = [('cb', ctypes.c_ulong),
                    ('PageFaultCount', ctypes.c_ulong),
                    ('PeakWorkingSetSize', ctypes.c_size_t),
                    ('WorkingSetSize', ctypes.c_size_t),
                    ('QuotaPeakPagedPoolUsage', ctypes.c_size_t),
                    ('QuotaPagedPoolUsage', ctypes.c_size_t),
                    ('QuotaPeakNonPagedPoolUsage', ctypes.c_size_t),
                    ('QuotaNonPagedPoolUsage', ctypes.c_size_t),
                    ('PagefileUsage', ctypes.c_size_t),
                    ('PeakPagefileUsage', ctypes.c_size_t)]
    counters = Counters()
    counters.cb = ctypes.sizeof(Counters)
    # The pseudo-handle is -1 in a HANDLE's width; typed as ctypes'
    # default int the pseudo-handle goes out truncated and the call answers
    # ERROR_INVALID_HANDLE - measured, 6.
    kernel32 = ctypes.windll.kernel32
    kernel32.GetCurrentProcess.restype = ctypes.c_void_p
    info = ctypes.windll.psapi.GetProcessMemoryInfo
    info.argtypes = (ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong)
    told = info(kernel32.GetCurrentProcess(), ctypes.byref(counters), counters.cb)
    return '%.0f mb' % (counters.WorkingSetSize / MIB) if told else 'unmeasured'


def resident():
    """This process's resident set in words - what the preload holds."""
    try:
        if sys.platform == 'win32':
            return _resident_windows()
        with open(STATM, encoding='ascii') as statm:
            pages_ = int(statm.read().split()[1])
            return '%.0f mb' % (pages_ * os.sysconf('SC_PAGE_SIZE') / MIB)
    except (OSError, AttributeError, ValueError):
        pass
    return 'unmeasured'


def fresh():
    """A preload's state for the front page's readout to print."""
    return {'steps': [], 'status': 'idle'}


def _warm_raster():
    """Compile and load `raster.c` off the frame loop, showing progress on 3D pages if cold."""
    from terminal import compiling
    from tools.cores import raster
    if raster.current():
        return
    compiling.note('raster', '3D ENGINE & BRAILLE C11')
    try:
        raster.ensure()
    finally:
        compiling.done('raster')


def preload(state, model=None, interactive=False, on_step=None):
    """Everything a page will ask for, into this process's memory, once and
    off the frame loop: the model's decimates - the preload's pickle
    taken as the pickle stands when the pickle's stamp matches, else built and written for
    next time when the host has the room - the outline's loops, the
    pre-scan's primitives, the shadow casters.
    """
    from coaxial.draw import orientation
    from coaxial.graphics import creases, shading, stereotype, wireframe
    from coaxial.graphics import preload as pickled
    from terminal import compiling
    path = model or orientation.MODEL
    ram, disk = pickled.room()
    state.update(
        model='%s  %.1f mb' % (os.path.basename(path),
                               os.path.getsize(path) / MIB),
        memory='unknown' if ram is None else '%.1f gb free' % (ram / GIB),
        disk='unknown' if disk is None else '%.1f gb free' % (disk / GIB),
        status='loading')

    cold = interactive and not pickled.whole(pickled.load(path))
    if cold:
        compiling.note('mesh', 'STL DECIMATES & SHADOWS')

    def say(line):
        state['steps'] = state['steps'][-3:] + [line]
        if cold:
            compiling.note('mesh', line.upper())
        if on_step is not None:
            on_step(line)

    began = time.perf_counter()
    try:
        whole = pickled.whole(pickled.load(path))
        why = None if whole else pickled.refusal()
        if why is not None:
            say(why)
        elif not whole:
            say('written: %.1f mb' % (pickled.build(path, progress=say) / MIB))
        say('decimates: %d in memory' % len(wireframe.lods()))
        say('outline: %d loops' % len(creases.outline_source()[1]))
        say('primitives: %d' % len(stereotype.stereotypes()))
        shading.shadowmap((1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
        say('shadow casters')
        state['status'] = 'resident: %s, %.1f s' % (resident(),
                                                    time.perf_counter() - began)
    finally:
        if cold:
            compiling.done('mesh')


def front_page(args, opened, state, warmup_tasks=None, on_warmed=None):
    """The front page, here: the front page's choice as the code the front page answers with."""
    from terminal import menu
    argv = ['--port', args.port]
    if getattr(args, 'fusta', None):
        argv += ['--fusta', args.fusta]
    if args.simulated:
        argv.append('--simulated')
    if opened:
        argv += ['--open', opened]
    if args.frames:
        argv += ['--frames', str(args.frames)]
    return menu.main(argv, preload=state, warmup_tasks=warmup_tasks, on_warmed=on_warmed,
                     retier=lambda port: retiered(args, port),
                     refusta=lambda host: setattr(args, 'fusta', host), air=args.air)


def retiered(args, port):
    """The front page's L: the pages after the L on `port`, no longer the stand-in."""
    args.port, args.simulated = port, False
    spared(args)


def spared(args):
    """The Renodes the robot's page would lay, up ahead of the page (`tools.emu.warm`) while the pages' tier is
    EMU on a terminal - a page's emulators then lay their machines on Renodes that are up -, brought there on a
    separate thread; on another tier those waiting ended."""
    def lay():
        from terminal import tier
        from tools.emu import warm
        if args.simulated or args.frames or not sys.stdin.isatty() or tier.of(args.port) != 'EMU':
            warm.stop()
            return
        from terminal.boards import renodes_of
        from tools.emu.probes import renode_cores
        warm.start(renodes_of(renode_cores(sim_running=True))[2])

    threading.Thread(target=lay, name='renode-spares', daemon=True).start()


def page_ahead(page, name=None):
    """`(module, function)` pair for `page`'s `Ahead` renderer (eager `AHEAD` or hover-warmed), else None."""
    drawing = getattr(page, 'AHEAD', None)
    if drawing is not None:
        return drawing
    spec = HOVER_AHEAD.get(name or getattr(page, 'NAME', ''))
    return (spec[0], spec[1]) if spec is not None else None


def kept(args, listed, direct=False):
    """The drawings the pages in `listed` draw in processes of their own (their AHEAD), started
    for them now - by the time a page is picked the page's drawing is up; none for a smoke run."""
    from terminal.ui import ahead
    for page in listed:
        drawing = getattr(page, 'AHEAD', None)
        hovers = direct and drawing is None and not args.frames
        spec = HOVER_AHEAD.get(getattr(page, 'NAME', '')) if hovers else None
        if drawing is not None and not args.frames:
            ahead.keep(*drawing)
        elif spec is not None:
            ahead.keep(spec[0], spec[1], laid=spec[2])


def run_page(page, name, args):
    """One page in this process: the page's answer. The loader's edge: a page that fails on a terminal - whatever
    the page raised, or a code of the page's own that is neither out (0), the front page's nor a page's (a board
    not found: 1) - holds the page's lines and the front page comes back (`held`). A failure's code was read as
    out of the terminal: the page's fail line went with the terminal, a shell's prompt where the front page was."""
    try:
        if not getattr(args, 'frames', 0):
            from terminal.ui import phosphor
            phosphor.sync_lock(name.upper())
        code = page.run(args, name)
    except KeyboardInterrupt:
        return 0
    except Exception:
        from terminal.ui import reds
        reds.red(sys.stderr.write, traceback.format_exc())     # as print_exc writes the trace, kept as a red line
        return held(name, 'the traceback\'s last lines above say why')
    finally:
        # The page's emulators stopped with the page, said on a strip of the loader's own: every Renode the
        # page's own, none the front page's.
        from tools.emu import protocol_emulator
        count = protocol_emulator.running_count()
        if count:
            from terminal.ui.stage import boot
            with boot('STOPPING %d RENODE' % count) as step:
                protocol_emulator.release_all(told=step)
        from terminal.ui import renodes
        renodes.invalidate()
    if not code or code == TO_MENU or code in listing()[3] or getattr(args, 'frames', 0) or not sys.stdin.isatty():
        return code
    from terminal.ui import asked
    if owning.handing():
        return HANDED                        # later: a host from git runs the boards, once this one lets go
    if asked.left():
        return TO_MENU                       # the image question answered no: the front page, nothing failed
    return held(name, 'code %s, the lines above say why' % code)


def held(name, why):
    """The front page's answer (TO_MENU) once Enter is typed: page `name`'s failure and `why` said under the
    page's lines, a red line (`reds.red`) said again on the shell's screen once the tube is off."""
    from terminal.ui import asked, reds
    reds.red(print, '\n  %s failed - %s' % (name, why))
    asked.hold('  Enter for the front page ')
    return TO_MENU


def leave(args):
    """On the way out: the session opened once more and whatever a page
    left running stopped, so "nothing was left running" is measured."""
    from terminal.views import show_session
    argv = ['--leave', '--port', args.port]
    if args.simulated:
        argv.append('--simulated')
    call(show_session.main, argv)


def _asked(argv):
    """The command line's arguments."""
    parser = argparse.ArgumentParser(
        description='the terminal: the front page and the live views')
    parser.add_argument('name', nargs='?', choices=names(),
                        help='straight to this page or item')
    parser.add_argument('--port', default=None,
                        help='the boards; none named, the tier the front page keeps (L) - a smoke '
                             'and a run with no terminal on native://')
    parser.add_argument('--simulated', action='store_true',
                        help='no cable: every value invented, and said so')
    parser.add_argument('--fusta', default=None,
                        help='Soft RT FuSta Ethernet host[:port]; default kept from last run or localhost')
    parser.add_argument('--frames', type=int, default=0,
                        help='draw this many and exit - the smoke')
    parser.add_argument('--image', default=None, metavar='ANSWER',
                        help='the answer where a board runs another image than this checkout\'s build, stated '
                             'and not asked: yes loads the build, later runs the boards as they are with the host '
                             'that matches them, no leaves; baseline runs a supported one (baseline:NAME that one, '
                             'tools/target/baselines.py lists them)')
    parser.add_argument('--host', default=None, metavar='COMMIT',
                        help='this run on the host of COMMIT, laid from git beside the loads\' record where none '
                             'is laid yet (tools/target/hosts.py): the boards as that commit built them')
    args = parser.parse_args(argv)
    if args.image:
        try:
            owning.parsed(args.image)
        except RigError as exc:
            parser.error(str(exc))
        os.environ[owning.ANSWER_ENV] = args.image
    return args


def _settled(args, interactive):
    """The port and the FuSta's host the command line names none of: those kept where `interactive`, this host's else."""
    if args.port is None:
        from terminal import tier
        args.port = tier.kept()[1] if interactive and not args.simulated else PORT
    if args.fusta is None:
        from terminal import fusta_link
        args.fusta = fusta_link.current() if interactive else links.LOCALHOST
    if interactive:
        from machine.process import placed
        from terminal.ui import stalls
        placed.interactive()
        stalls.enable()


def _preloading(state, interactive):
    """The model read beside the page, told where `interactive`."""
    threading.Thread(target=preload, args=(state, None, interactive), daemon=True).start()


def _smoked(args, state):
    """The front page alone, so many frames drawn, and left."""
    _preloading(state, False)
    try:
        return front_page(args, None, state)
    finally:
        from terminal import stand
        stand.close()


def _picked(args, opened, state, tasks):
    """The front page's answer, the `tasks` of a cold start told on the page, the machines the pages run started beside."""
    def start_machines():
        kept(args, pages())
        if sys.stdin.isatty():
            from terminal import compiling
            compiling.start([getattr(p, 'COMPILED', None) for p in pages()])
        spared(args)

    if not tasks:
        start_machines()
    return front_page(args, opened, state, warmup_tasks=tasks or None, on_warmed=start_machines if tasks else None)


def _trim_spares(args, page, name):
    """Keep only as many unclaimed Renode spares as `page` will take in-process (`0` for out-of-process flights)."""
    from terminal import menu_nodes, tier
    from terminal.ui import renodes
    from tools.emu import warm
    if args.simulated or tier.of(args.port) != 'EMU' or getattr(page, 'FLIGHT', None) is not None:
        keep = 0
    else:
        keep = menu_nodes.boards_of(name)
    warm.trim(keep)
    renodes.invalidate()


def _visited(args, page, name, tubed):
    """The `page` run, what the page needs kept and the rest let go: the answer the page leaves with."""
    from terminal import stand
    from terminal.ui import ahead, phosphor, worlds
    stand.release_lit()
    ahead.let_go_except(page_ahead(page, name))
    worlds.let_go_except(name)
    _trim_spares(args, page, name)
    args.air.hushed(getattr(page, 'COMPILED', None) is not None)                             # where a machine is heard the room is not
    code = run_page(page, name, args)
    args.air.hushed(False)
    if code == TO_MENU:
        spared(args)
    if tubed and code == TO_MENU:
        phosphor.sync_lock('MAIN TERMINAL')
    return code


def _opened(args, state, view, interactive, tubed):
    """The page `view` the command line names - None the front page - kept, the model read unless the page has one (OWN_MODEL):
    (the tasks of a cold start left to the front page, whether the model is being read), None where the page's are
    stopped."""
    tasks = []
    if interactive and tubed:
        from terminal import cold
        tasks = cold.tasks(args.port, args.simulated, state, include_preload=args.name not in OWN_MODEL,
                           page=view[0] if view is not None else None)
    if not tasks:
        kept(args, [view[0]] if view is not None else pages(), direct=view is not None)
    preloading = any(k == 'mesh' for k, _l, _f in tasks)
    if args.name not in OWN_MODEL and not preloading:
        _preloading(state, interactive and not tasks)
        preloading = True
    if view is None or not tasks:
        return tasks, preloading
    from terminal import warmup
    if not warmup.ensure(args.port, tasks):
        return None
    tasks = []
    kept(args, [view[0]], direct=True)
    return tasks, preloading


def _run(args, state, interactive, tubed):
    """Pages one after another, the front page between them, till one leaves: that one's answer."""
    view, opened = by_name(args.name) if args.name else None, None
    begun = _opened(args, state, view, interactive, tubed)
    if begun is None:
        return 0
    tasks, preloading = begun
    while True:
        if view is None and not preloading:
            _preloading(state, interactive)
            preloading = True
        picked = _picked(args, opened, state, tasks) if view is None else FIRST
        if picked < FIRST:
            return picked
        page, name = listing()[3][picked] if view is None else view
        code, tasks = _visited(args, page, name, tubed), []
        opened = name if name in listing()[2] else None
        view = listing()[3].get(code)
        if view is None and code != TO_MENU:
            return code
        if view is None and interactive and code_loaded.moved():
            return code_loaded.AGAIN
        kept(args, pages())


def _left(args, tubed):
    """The tube off, what the pages' closings said failing on the tube's screen said again on the shell's
    (`reds.FAILED`), everything started beside the pages stopped."""
    args.air.close()
    if tubed:
        from terminal.ui import reds, stage, tube
        tube.off(stage.last_rows(stage.stage()))
        stage.LAST[0] = None
        reds.said_again()
    from terminal import compiling, stand
    from terminal.ui import ahead, worlds
    ahead.let_go()
    worlds.let_go()
    compiling.stop()
    from tools.emu import warm
    warm.stop()
    stand.close()
    leave(args)


def _handed_on(argv):
    """`argv` for a host from git: without the answer and the host this run was given."""
    words, skip = [], False
    for word in argv:
        if skip or word.split('=')[0] in ('--image', '--host'):
            skip = not skip and '=' not in word
            continue
        words.append(word)
    return words


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    args = _asked(argv)
    if args.host:
        from tools.target import hosts
        return hosts.run(args.host, _handed_on(argv), told=lambda words: print(words, file=sys.stderr))
    interactive = sys.stdin.isatty() and not args.frames
    _settled(args, interactive)
    state = fresh()
    tubed = sys.stdout.isatty() and not args.frames
    args.air = aired.begun(interactive and tubed)
    if interactive and not tubed:
        from tools.target import current
        current.ensure()
        threading.Thread(target=_warm_raster, name='warm-raster', daemon=True).start()
    if args.frames and not args.name:
        return _smoked(args, state)
    if tubed:
        from terminal.ui import tube
        tube.on()
    try:
        code = _run(args, state, interactive, tubed)
    finally:
        _left(args, tubed)
    if code == code_loaded.AGAIN:
        return code_loaded.again([word for word in argv if word != args.name])
    plan = owning.handed()
    if plan is None:
        return code
    from tools.target import hosts
    return hosts.run(plan.commit, _handed_on(argv), told=lambda words: print(words, file=sys.stderr))
