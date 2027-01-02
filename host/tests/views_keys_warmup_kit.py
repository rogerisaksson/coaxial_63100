"""A cold warm-up's cover: a task a core, the robot's meshes, a core refused (test_views_keys)."""

#: What a compiler says of a source it refuses.
REFUSAL = 'C:\\tree\\host\\tools\\cores\\raster.c: In function \'rs_moved\':\n' \
          'C:\\tree\\host\\tools\\cores\\raster.c:474:2: error: expected a declaration\n  474 | x'


def test_cold_warmup_covers_sim_cores_and_robot_meshes(report):
    """`warmup.cold_tasks` schedules cold flight/stand-in/WBC C11 cores and coaxial robot head/mecha caches
    before the menu opens, and `stand.warm` aborts cleanly without blocking on `_robot` when leaving."""
    import threading
    from coaxial.graphics import head_coax
    from terminal import cold, compiling, stand as term_stand
    from terminal.pages import heliquad, humanoid
    from tools.dev import environment
    from tools.sim import warmed

    ours = {name: cold._core(name) for name in environment.CORES}      # pyright: ignore[reportPrivateUsage]
    has_api = all(callable(getattr(m, 'current', None)) and callable(getattr(m, 'ensure', None)) for m in ours.values())
    report.check("the curtain's cores are setup's own list, the board's a task of its own",
                 sorted((*cold.DRAWN, *cold.FLOWN, *cold.WALKED, 'native_library')) == sorted(environment.CORES),
                 (cold.DRAWN, cold.FLOWN, cold.WALKED, environment.CORES))
    kept = head_coax.robot_meshes_current, cold._drawable, {name: m.current for name, m in ours.items()}      # pyright: ignore[reportPrivateUsage]
    behind = warmed.behind
    try:
        head_coax.robot_meshes_current, cold._drawable = (lambda: False), (lambda: True)      # pyright: ignore[reportPrivateUsage]
        warmed.behind = lambda machines=warmed.MACHINES: list(machines)
        for m in ours.values():
            m.current = lambda: False
        keys, quad_keys, robot_keys = ([k for k, _lbl, _fn in cold.tasks('native://', True, {}, include_preload=False, page=page)]
                                       for page in (None, heliquad, humanoid))
    finally:
        head_coax.robot_meshes_current, cold._drawable = kept[:2]      # pyright: ignore[reportPrivateUsage]
        warmed.behind = behind
        for name, m in ours.items():
            m.current = kept[2][name]

    # A craft queued behind the robot is not chosen before its C is here, and is compiled next for the asking.
    from terminal import menu, menu_roster
    quad_at = menu_roster.MACHINES.index('heliquad')
    with compiling.LOCK:
        compiling.STATE['robot'] = [0.4, 'STANDING: 8 OF 34 BUILT ON 6 CORES', 0.0]
        compiling.STATE['heliquad'] = [0.0, compiling.WAITING, 0.0]
    asked, sooner = [], compiling.sooner
    try:
        compiling.sooner = asked.append
        quad_pick = menu.chosen({'picked': 0, 'who': None}, quad_at)
    finally:
        compiling.sooner = sooner
        with compiling.LOCK:
            compiling.STATE.pop('robot', None)
            compiling.STATE.pop('heliquad', None)

    stop = threading.Event()
    stop.set()
    compiling.note('test_dummy', 'BUILDING')
    try:
        term_stand.warm(stop=stop)
    finally:
        compiling.done('test_dummy')
    flown, walked = {'raster', *cold.FLOWN}, {'raster', *cold.WALKED, 'robot_meshes'}
    report.check('a task a core, by what the page asked for is drawn and flown or walked with; the front page has them all, and '
                 'a queued craft asked for is compiled before the robot, and not chosen till then',
                 has_api and set(quad_keys) == flown | {'law'} and set(robot_keys) == walked | {'law'}
                 and set(keys) - {'images'} == flown | walked
                 and len(keys) == len(set(keys)) and quad_pick is None and asked == ['heliquad'],
                 f'has_api={has_api} keys={keys} quad_keys={quad_keys} robot_keys={robot_keys} quad_pick={quad_pick}')


def test_a_refused_core_is_named_till_it_is_read(report):
    """A core the compiler refuses (`warmup.run_in_curtain`): the others built all the same, the capsule names it with the
    compiler's words and stands till Enter is typed, and the shell's screen is told after. The bar said READY, the front
    page raised what was refused at its first frame, and the terminal was gone."""
    import contextlib
    import io
    from types import SimpleNamespace as SN
    from rich.console import Console
    from terminal import warmup
    from terminal.ui import reds, stage, window

    def refusing(_step):
        """A task whose compiler refuses its source."""
        raise RuntimeError(REFUSAL)

    def drawn(keys_typed):
        """(the curtain's answer, its frames as text, what the shell is told after) with a refused core among three and
        `keys_typed` typed once all have ended."""
        frames, typed, ended = [], list(keys_typed), []

        class Live:
            """The frames kept as text."""

            def update(self, renderable, *, refresh=False):
                con = Console(width=120, height=36, theme=stage.THEME, file=io.StringIO(), force_terminal=False)
                con.print(renderable)
                frames.append(con.file.getvalue())

        class Typing:
            """One of the keys at each read, from the first frame that says all have ended."""

            def poll(self):
                return None, 0.0

            def taken(self):
                if frames and 'NOT BUILT' in frames[-1] and 'STEP 3 OF 3' in frames[-1]:
                    ended.append(len(frames))
                    return [typed.pop(0)] if typed else []
                return []

        built, held = [], window.HELD[0]
        window.HELD[0], reds.FAILED[:] = True, []
        try:
            answer = warmup.run_in_curtain(Live(), Typing(), SN(size=SN(width=120, height=36)), 'native://', [
                ('raster', '3D ENGINE & BRAILLE C11', refusing), ('way', 'WAYFINDER & GAPS C11', lambda _step: built.append('way')),
                ('aero', 'FLIGHT AERO C11', lambda _step: built.append('aero'))])
        finally:
            window.HELD[0] = held
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            reds.said_again()
        return answer, frames, said.getvalue(), sorted(built), len(ended)

    answer, frames, said, built, reads = drawn('x\r')
    report.check('a refused core is named with the compiler\'s words, the others built, the curtain up till Enter',
                 answer is True and built == ['aero', 'way'] and reads >= 2 and 'NOT BUILT: 3D ENGINE & BRAILLE C11' in frames[-1]
                 and 'raster.c:474:2: error' in frames[-1] and 'READY' not in ''.join(frames) and 'GO ON WITHOUT' in frames[-1],
                 (answer, built, reads, frames[-1][-1500:]))
    report.check("and said again on the shell's screen", '3D ENGINE & BRAILLE C11 not built - raster.c:474:2: error' in said, said)
    report.check('Q leaves from there', drawn('q')[0] is False)


#: How long a task's process would run by itself, s, and the most the curtain's leaving gives it.
RUNS_S, ENDED_S = 60, 10.0


def test_q_ends_what_a_task_runs(report):
    """`cold.stop`, as the curtain is left: a task's process ended under it, its reader let go; one begun as the curtain was
    left ended too. A page opened by its name compiled its machine with the keys read by nobody."""
    import subprocess
    import sys
    import threading
    import time
    from terminal import cold

    def begun():
        """A process that says a line and stands."""
        return subprocess.Popen([sys.executable, '-c', 'import time; print("0.50|STANDING", flush=True); time.sleep(%d)' % RUNS_S],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)

    def late():
        """The same, the curtain left as it begins."""
        proc = begun()
        cold.stop()
        return proc
    told, codes = threading.Event(), []

    def task(start):
        """A task that reads its process till it ends."""
        with cold._ours(start) as proc:      # pyright: ignore[reportPrivateUsage]
            for _line in proc.stdout or ():
                told.set()
        codes.append(proc.returncode)
    began = time.monotonic()
    reader = threading.Thread(target=cold.refused, args=(lambda _step: task(begun), None), daemon=True)
    reader.start()
    heard = told.wait(RUNS_S)
    cold.stop()
    reader.join(ENDED_S)
    cold.refused(lambda _step: task(late), None)
    took = time.monotonic() - began
    report.check("the curtain left, a task's process is ended and its reader let go, one begun meanwhile too",
                 heard and not reader.is_alive() and took < RUNS_S / 2 and not cold._PROCS, (heard, reader.is_alive(), took, codes))      # pyright: ignore[reportPrivateUsage]
