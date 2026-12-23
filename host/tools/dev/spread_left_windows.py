"""The suites not yet held on the gate's Windows platforms, a row a suite (`tools.dev.spread_left`).

    ON_X86[suite], ON_ARM[suite]     # (why it does not hold there, what it would take)

x86-64 Windows is GitHub's windows-latest: the Python its own, the robot's C for AVX2 by the GNU compiler setup lays
on Windows, the robot's eyes on Mesa's software OpenGL. Every offline suite there once on each Python (runs
51211929390, Python 3.12, and 51214172511, Python 3.14): 173 of 174 hold. arm64 Windows is GitHub's windows-11-arm,
a Cobalt 100: the arm64 Python and nothing translated, the robot's C by Arm's GNU compiler for it, a weekly build of
GCC's trunk: no release of GCC is built for an arm64 Windows. Every offline suite
there once (run 51214172511, Python 3.14): 87 of 174 hold; with no compiler of its own, 12.
"""
from tools.dev import suites_named as s

#: A suite that imports MuJoCo, or builds a core that includes its header (wbc_world.c).
_MUJOCO = ("MuJoCo publishes no wheel for an arm64 Windows (3.14.0: win_amd64 alone; conda-forge has none either), "
           "and the suite imports it, starts a process that does, or builds a core on its header",
           "a MuJoCo wheel for win_arm64 from its project, or its library built from source there and kept as an input")
#: A suite that draws the robot's prints as CAD.
_CAD = ("cadquery's kernel (cadquery-ocp), VTK, casadi and nlopt publish no wheel for an arm64 Windows, on PyPI or "
        "conda-forge: the kernel refuses every solid asked (ModuleNotFoundError: No module named 'cadquery')",
        "those wheels from their projects, or OCCT and its bindings built from source there and kept as an input: "
        "hours on the runner's four processors, not tried")
_MCP = ("cryptography, which mcp asks for, publishes no wheel for an arm64 Windows: coaxial_mcp.server does not import",
        "a cryptography wheel for win_arm64 from its project, or its build from source there")
#: A suite whose process ends in an access violation (exit 3221225477, run 51214172511): a fault to trace, each told
#: by the last Python line before it. The C there is built by Arm's weekly build of GCC's trunk, 17.0.0 20261219.
_TRACED = 'the faulting instruction read on the runner under a debugger, and its cause fixed where it lies'
_OPENED = ("the process ends in an access violation in the native board's first call, native_open "
           '(tools/cores/native_board.py:69): the firmware built as a library by that compiler', _TRACED)

ON_X86: dict[str, tuple[str, str]] = {
    s.VIEWS_JITTER: ("the beat's frames come 46.87 ms apart at the median on the runner, three of Windows' 15.6 ms "
                     "ticks, where 31 to 36 is asked - on Python 3.12 and 3.14 alike, and as much with the page's "
                     "pacing off time.monotonic: a wait on the frame's path rounds to the tick there",
                     "the frame path's waits timed one by one on the runner, the one that rounds found"),
}
ON_ARM: dict[str, tuple[str, str]] = {
    **dict.fromkeys((
        s.AERO_CORE, s.AEROBAT, s.AFFORD, s.BORNE, s.BUSES, s.CAMERA, s.CHAIN, s.CHAIR_SEATED, s.CLASSES, s.COMPILED,
        s.CRAWL, s.DEPENDS, s.DOCKS, s.DSP, s.ENGRAMS, s.ERRANDS, s.FLOOR, s.GATE, s.GAZE, s.GYNOID, s.HELICOPTER,
        s.HOTSWAP, s.INTROSPECT, s.KERNEL, s.LAYOUT, s.LEAP, s.LIBM, s.METACOMPILER_PACK, s.METACOMPILER_RIG, s.MIRRORS,
        s.MOVE_HANDOVER, s.ORTHO, s.PLATFORM, s.PORTED, s.POSTURES, s.QP, s.QUAD, s.QUAD_COURSE, s.QUAD_PULL,
        s.QUAD_STREAMS, s.QUICK, s.REACH, s.REGISTRY, s.REPLAYS, s.SCENARIOS, s.SHIELD, s.SIGHT, s.SITUATION, s.STICTION,
        s.SWEEP, s.SYSID, s.SYSID_LIVE, s.TERMS, s.THERMAL_APP, s.TICK, s.TUNE, s.TURN_ENTRY, s.VIEWS_FLOOR,
        s.VIEWS_FLYING, s.VIEWS_FRONT, s.VIEWS_JITTER, s.VIEWS_QUAD, s.VIEWS_QUAD_FLIGHT, s.VIEWS_SEAT, s.VIEWS_TERMINAL,
        s.WASD, s.WBC_CORE, s.WEAR, s.WRENCH), _MUJOCO),
    **dict.fromkeys((s.VIEWS_BUILT, s.VIEWS_CLOTHES, s.VIEWS_FACE, s.VIEWS_RIBBED, s.VIEWS_STUTTERS), _CAD),
    **dict.fromkeys((s.MCP, s.STRUCTURE), _MCP),
    **dict.fromkeys((s.NATIVE, s.NATIVE_BODY, s.NATIVE_HEAT, s.NATIVE_SYSID), _OPENED),
    s.WIRE: ("the process ends in an access violation as the fake board opens (tools/cores/fakeboard.py:80), in "
             "its C built by that compiler", _TRACED),
    s.WBC: ("the process ends in an access violation inside numpy.linalg.inv (machine/stack/qp.py:147), numpy's "
            "own code of its win_arm64 wheel, in the solver's first check", _TRACED),
    s.WAYFINDER: ("numpy's wheel for an arm64 Windows carries no scipy-openblas64 beside it, and the robot's law in C "
                  "calls numpy's own BLAS (tools.cores.motion.numpy_blas)",
                  "an OpenBLAS the law in C links on an arm64 Windows, pinned as numpy's is elsewhere"),
    s.SETUP: ("two of setup's checks read every requirement as laid where the suite runs, and MuJoCo, cadquery and mcp "
              "are held off an arm64 Windows by their markers",
              "those three distributions' wheels for win_arm64, their markers gone"),
    s.VECTORIZED: ("the table of what each compiler vectorises has no section for GCC 17 on an arm64 Windows",
                   "that section laid on the runner (tools/cores/vectorized.py --json there, --take here)"),
}
