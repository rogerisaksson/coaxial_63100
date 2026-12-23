"""The suites that do not run on a platform of the gate yet: work still to do, a row a suite.

    NOT_YET[platform][suite]     # (why it does not hold there, what it would take)

Every offline suite is to run on every platform; a row here is one that does not, measured there
(`gh workflow run probe.yml -f probe=SUITE -f runner=RUNNER`), and goes as soon as its suite holds. A new row tells
its reason and its way off the list (tests/test_spread.py); a suite's tolerance, pin or check is never loosened to
keep it from here. Measured on arm64 Linux (Neoverse V3 and N2, GCC 13) and arm64 macOS (M1, GCC 15), each once.
"""
from tools.dev.suites_named import (CHAIR_SEATED, CONTROLLER, DAQ_API, DOCKS, ERRANDS, FLOOR, HOTSWAP, LEAP, NATIVE_BODY, NATIVE_SYSID, ORTHO, SCENARIOS, SE3_CORE, SE3_GRIP,
                                    VECTORIZED, WASD, VIEWS_BUILT, VIEWS_DEMO, VIEWS_ROOMS, VIEWS_FRONT, VIEWS_JITTER,
                                    VIEWS_KITTY, VIEWS_PLANE, VIEWS_STUTTERS)
from tools.dev.suites_views import DRAWN
from tools.dev.spread_left_windows import ON_ARM as WINARM_NOT_YET, ON_X86 as WINDOWS_NOT_YET

#: The platforms beside the reference (`tools.dev.spread`): arm64 Linux; arm64 macOS; x86-64 Linux again, on the
#: other Python; x86-64 Windows, by the GNU compiler setup lays there; arm64 Windows, its own Python and no
#: translated process (`tools.dev.spread_left_windows`). Each builds the robot's C for the widest instruction set
#: its processor runs (tools/dev/metal.py).
ARM64, MACOS, AGAIN, WINDOWS, WINARM = 'arm64', 'macos', 'x86-64-again', 'windows', 'windows-arm64'

#: Why a suite of the robot's numerics parts from the reference on arm64, and what takes it off.
_JUMP = ("the standing jump's 5 ms hold leaves the floor on x86-64 and not on arm64: air 0.000 s, rise 71.3 mm, the "
         'same bits on Linux and macOS - a parting of the robot\'s numerics on arm64',
         "a divergence trace of the jump on x86-64 against arm64 (the numerics lane), the parting's cause fixed")
_ROOMS = ("the thigh knuckle's room carries its load at 0.983 of the margin on arm64, where x86-64's holds: a "
          'parting of the prints\' finite elements on arm64',
          "the solve's arm64 bits traced against x86-64's (the numerics lane), the parting's cause fixed")
#: A suite that renders the robot's eyes through MuJoCo's own renderer, not read on a Mac since the eyes draw there:
#: MuJoCo's own context asks an accelerated renderer alone and the runner's CGL lists Apple's software one alone
#: (invalid pixel format); the eyes now ask the same context of any renderer (machine/eyes/opengl.py), and test_sight,
#: test_camera, test_gaze and test_engrams hold on a Mac by it (run 51277043185: 86 passed, 0 failed).
_CGL = ("drawn through MuJoCo's renderer and not read on a Mac since the eyes draw on Apple's software renderer there, "
        'as test_sight, test_camera, test_gaze and test_engrams now do',
        "its turn read on a Mac with the software renderer, the robot's drawing beside it")
#: A suite that draws the robot as CAD (`suites_views.DRAWN`): its part draws it first, on one baton. The front page's
#: suites the relay draws the robot before as well (`suites_views.WARM_DRAWN`'s others) hold on a Mac: the turns with
#: test_views_terminal, test_views_floor and test_views_inset took 221, 287 and 274 s as jobs there (runs 51246689169,
#: 51249070898, 51240849916), the robot drawn in 0.5 to 0.8 s from the meshes the gate keeps - the Mac's table, laid of
#: one cold drawing, had stood that part 857 s by the plan.
_DRAWN = ("slow there, held on arm64 Linux instead (the user's call): the robot's drawing, cold, takes 153 s on the "
          'macOS runner against 86 on x86-64 Linux with its read-out by index on main (setup run 50694005152; 332 to '
          "368 s before it), still a part's longest there",
          "a cold drawing on the macOS runner within a part's share of the reference's, measured there")
#: A suite that holds the wall's time on three processors.
_THREE = 'on the macOS runner of three processors'

NOT_YET: dict[str, dict[str, tuple[str, str]]] = {
    ARM64: {
        LEAP: _JUMP,
        WASD: ("WA then WD's right arc turns 15 deg where more is asked, on arm64 with Python 3.14: 16 of 16 probe runs "
               'red (the gate run on Python 3.12 there held it) - a parting of the robot\'s numerics',
               'a divergence trace of the arc on arm64 against x86-64, Python 3.14 (the numerics lane)'),
        VIEWS_BUILT: _ROOMS, VIEWS_ROOMS: _ROOMS,
        VECTORIZED: ("the table of what each compiler vectorises has no section for GCC 13 on aarch64, and two raster "
                     'kernels (rt_thermal_rgb, rs_crt_degauss_grid) do not vectorise for SVE2',
                     "that section laid on the runner (tools/cores/vectorized.py --json there, --take here), the two "
                     'kernels made to vectorise there'),
    },
    MACOS: {
        **dict.fromkeys(DRAWN, _DRAWN),
        LEAP: _JUMP,
        WASD: ("the keys' leap (W2 h3 -3) ends fallen at 9.7 s from each of its 3 starts on arm64 macOS, stumbling at "
               '8.42 and 9.6 s, where x86-64 stands (Python 3.12, seed 1303, run 51221184166): the same each start, a '
               "parting of the robot's numerics on arm64 as the standing jump's",
               "a divergence trace of that leap on arm64 against x86-64 (the numerics lane), the parting's cause fixed"),
        VIEWS_BUILT: _ROOMS, VIEWS_ROOMS: _ROOMS,
        VIEWS_FRONT: _CGL, VIEWS_STUTTERS: _CGL,
        NATIVE_SYSID: ("the native board's identification ran 1868 s alone %s, 100 s on x86-64: past any part's "
                       'time' % _THREE,
                       "the native board's pace there traced: the wall it waits on, or its loop too slow on that runner"),
        NATIVE_BODY: ("the native board's body did not end in the 60 minutes its probe was given %s" % _THREE,
                      "the native board's pace there traced, as its identification's"),
        VIEWS_KITTY: ("the front page under a typed terminal never stands whole on the macOS runner: 300 s waiting in "
                      'typed_at.until, the suite cut', "the page's terminal traced there: what it waits for"),
        CONTROLLER: ("the model's stream misses its 0.6 s alarm row %s (knees at 18 of 30 degrees)" % _THREE,
                     'the stream timed there: the failsafe on time, or the runner too slow for it'),
        VIEWS_DEMO: ("the rotor demo's switches spend 18.3 %% of their margin where 20 is asked, %s" % _THREE,
                     "the page's switches timed on that runner"),
        VIEWS_JITTER: ("the beat's hand-off timed past its grace %s (54.13)" % _THREE, 'the beat timed on that runner'),
        VIEWS_PLANE: ("a terminal stalled 0.5 s at its second frame let 25 of the 30 beats draw where fewer are asked, %s "
                      '(seed 1169, run 50718411459)' % _THREE, 'the beats timed on that runner'),
        DAQ_API: ("the sweep's stamps span 0.1987 s of the wall where the check asks the sweep's count's; %s" % _THREE,
                  "the front door's clock against the wall traced there"),
        HOTSWAP: ('the prefetch core pins no library on macOS (pinned_libs 0, two asked)',
                  'a pinning of the mapped libraries on macOS, as on Linux and Windows'),
        SE3_GRIP: ('under friction no root is taken on a vector\'s lanes, nor on a single number, with GCC 15 for NEON',
                   'the friction roots vectorised for NEON, or the check told what that compiler lays'),
        SE3_CORE: ("its double and float passes run on a single number with GCC 15 for NEON: 0 operations on a vector's "
                   'lanes, 73 on one, and no flag-free code (seed 1184, run 50759129417)',
                   'the passes vectorised for NEON, or the check told what that compiler lays'),
        ORTHO: ("five checks of the gym's texts fail: the robot's state and modes come back empty, a crouch reads 0.00",
                'a divergence trace against x86-64: a text compiled or timed otherwise on macOS'),
        DOCKS: ("the bed offers none of its docks in 30 s awake, and the chair's approach stops at its corners",
                'a divergence trace of the approach against x86-64'),
        ERRANDS: ('F for chair falls on its rise from the floor (fallen 0.105), where x86-64 completes it',
                  'a divergence trace of the rise against x86-64'),
        SCENARIOS: ('ice_told went 2.79 m where 2.8 is asked: a knife edge the reference passes',
                    "a divergence trace of the walk on ice against x86-64"),
        FLOOR: ("a chair rise ended at its lean on the slowest macOS runner seen (2.24 a baton): red in 1 of 4 "
                "visits (run 50709461395), where x86-64 completes it", 'a divergence trace of the rise against x86-64'),
        CHAIR_SEATED: ("the free 5 kg lodge chair's deep sit fails the strict seated judge on arm64 macOS: fell_at=34.347 "
                       'epoch=0, rise_chair failed (stood=False soles=0.00 tilt=15.50), the same to the digit on '
                       '5b6ce936f (seed 2202, run 51240849916) and 2122e0f59 (seed 1311, run 51231932918), Python 3.12, '
                       'where x86-64 Linux passes all 5 on both and arm64 Linux on the first',
                       "the fall's cause traced on arm64 macOS against arm64 Linux, which stands (the macOS lane)"),
    },
    AGAIN: {},
    WINDOWS: WINDOWS_NOT_YET,
    WINARM: WINARM_NOT_YET,
}
