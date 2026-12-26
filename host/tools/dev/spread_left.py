"""The suites that do not run on a platform of the gate yet: work still to do, a row a suite.

    NOT_YET[platform][suite]     # (why it does not hold there, what it would take)

Every offline suite is to run on every platform; a row here is one that does not, measured there
(`gh workflow run probe.yml -f probe=SUITE -f runner=RUNNER`), and goes as soon as its suite holds. A new row tells
its reason and its way off the list (tests/test_spread.py); a suite's tolerance, pin or check is never loosened to
keep it from here. Measured on arm64 Linux (Neoverse V3 and N2, GCC 13) and arm64 macOS (M1, GCC 15), each once;
MuJoCo is built with nothing contracted on both since (`tools.setup.physics`).
"""
from tools.dev.suites_named import DAQ_API, ERRANDS, HOTSWAP, NATIVE_BODY, NATIVE_SYSID, SCENARIOS, SE3_CORE, SE3_GRIP, VIEWS_ROOMS
from tools.dev.spread_left_windows import ON_ARM as WINARM_NOT_YET, ON_X86 as WINDOWS_NOT_YET

#: The platforms beside the reference (`tools.dev.spread`): arm64 Linux; arm64 macOS; x86-64 Linux again, on the
#: other Python; x86-64 Windows, by the GNU compiler setup lays there; arm64 Windows, its own Python and no
#: translated process (`tools.dev.spread_left_windows`). Each builds the robot's C for the widest instruction set
#: its processor runs (tools/dev/metal.py).
ARM64, MACOS, AGAIN, WINDOWS, WINARM = 'arm64', 'macos', 'x86-64-again', 'windows', 'windows-arm64'

#: A suite that holds the wall's time on three processors.
_THREE = 'on the macOS runner of three processors'
#: A motion's suite that parted from the reference with the wheel's MuJoCo and holds on arm64 Linux with the build.
_UNREAD = ("a fall and a walk 1 cm short there with the wheel's MuJoCo; with the build it holds on arm64 Linux, whose bits "
           'a Mac gives (test_platform), and no Mac came for its probe in half an hour', 'its turn read on a Mac')

NOT_YET: dict[str, dict[str, tuple[str, str]]] = {
    ARM64: {},
    MACOS: {
        VIEWS_ROOMS: ('its 12 checks hold there (run 51877524350), 2206 s of work %s: 26 minutes of the slowest, whose turn '
                      'begins as late as a Mac comes' % _THREE, 'its rooms solved in fewer steps, or its slices given turns apart'),
        NATIVE_SYSID: ("the native board's identification ran 1868 s alone %s, 100 s on x86-64: past any part's "
                       'time' % _THREE,
                       "the native board's pace there traced: the wall it waits on, or its loop too slow on that runner"),
        NATIVE_BODY: ("the native board's body did not end in the 60 minutes its probe was given %s" % _THREE,
                      "the native board's pace there traced, as its identification's"),
        DAQ_API: ("'read(n, timeout=) gives what came in the time' saw no read returned in 0.37 s, 10 s of the wall %s (run "
                  '51875111218); its 83 other checks hold' % _THREE,
                  "a timed read's wait there traced: the wall it sleeps on, or its reader starved"),
        HOTSWAP: ('the prefetch core pins no library on macOS (pinned_libs 0, two asked)',
                  'a pinning of the mapped libraries on macOS, as on Linux and Windows'),
        SE3_GRIP: ('under friction no root is taken on a vector\'s lanes, nor on a single number, with GCC 15 for NEON',
                   'the friction roots vectorised for NEON, or the check told what that compiler lays'),
        SE3_CORE: ("its double and float passes run on a single number with GCC 15 for NEON: 0 operations on a vector's "
                   'lanes, 73 on one, and no flag-free code (seed 1184, run 50759129417)',
                   'the passes vectorised for NEON, or the check told what that compiler lays'),
        ERRANDS: _UNREAD, SCENARIOS: _UNREAD,
    },
    AGAIN: {},
    WINDOWS: WINDOWS_NOT_YET,
    WINARM: WINARM_NOT_YET,
}
