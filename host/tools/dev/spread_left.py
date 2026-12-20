"""The suites that do not run on a platform of the gate yet: work still to do, a row a suite.

    NOT_YET[platform][suite]     # (why it does not hold there, what it would take)

Every offline suite is to run on every platform; a row here is one that does not, measured there
(`gh workflow run gate.yml -f probe=SUITE -f runner=RUNNER`), and goes as soon as its suite holds. A new row tells
its reason and its way off the list (tests/test_spread.py); a suite's tolerance, pin or check is never loosened to
keep it from here. Measured on arm64 Linux (Neoverse V3 and N2, GCC 13) and arm64 macOS (M1, GCC 15), each once.
"""
from tools.dev.suites_named import (AERO_CORE, CONTROLLER, DAQ_API, DOCKS, ERRANDS, GAZE, HOTSWAP, LEAP, MPPI_CORE,
                                    NATIVE, NATIVE_BODY, NATIVE_SYSID, ORTHO, SCENARIOS, SE3_GRIP, SIGHT, VECTORIZED,
                                    VIEWS_BUILT, VIEWS_DEMO, VIEWS_FRONT, VIEWS_JITTER, VIEWS_KITTY, VIEWS_STUTTERS)
from tools.dev.suites_views import DRAWN

#: The platforms beside the reference (`tools.dev.spread`): arm64 Linux, the robot's C for SVE2; arm64 macOS, NEON;
#: x86-64 Linux, the robot's C for AVX-512.
ARM64, MACOS, AVX512 = 'arm64', 'macos', 'avx512'

#: Why a suite of the robot's numerics parts from the reference on arm64, and what takes it off.
_JUMP = ("the standing jump's 5 ms hold leaves the floor on x86-64 and not on arm64: air 0.000 s, rise 71.3 mm, the "
         'same bits on Linux and macOS - a parting of the robot\'s numerics on arm64',
         "a divergence trace of the jump on x86-64 against arm64 (the numerics lane), the parting's cause fixed")
_ROOMS = ("the thigh knuckle's room carries its load at 0.983 of the margin on arm64, where x86-64's holds: a "
          'parting of the prints\' finite elements on arm64',
          "the solve's arm64 bits traced against x86-64's (the numerics lane), the parting's cause fixed")
#: A core whose checks read its machine code in GNU's objdump's words, which macOS's own objdump spaces otherwise.
_OBJDUMP = ("the branchless checks read the core's disassembly as GNU's objdump prints it; macOS's own puts spaces "
            "after an address's colon, and they read no code there",
            'branch fix/macos-cores landing (counted as both print it); then this row goes')
#: A suite that renders the robot's eyes through MuJoCo's own renderer.
_CGL = ("MuJoCo's renderer asks CGL for a pixel format the macOS runner's virtual display does not offer "
        '(CGLError: invalid pixel format)',
        "the eyes rendered where the runner has no GPU's pixel format, as EGL in software does on Linux")
#: A suite that draws the robot as CAD (`suites_views.DRAWN`): its part draws it first, on one baton.
_DRAWN = ("slow there, held on arm64 Linux instead (the user's call): the robot's OCCT drawings, cold, take 332 to "
          "368 s on the macOS runner against 82 on arm64 Linux, and a part that holds one ends past the reference's",
          'the drawings made as fast on macOS, or carried between runs warm, then measured there again')
#: A suite that holds the wall's time on three processors.
_THREE = 'on the macOS runner of three processors'

NOT_YET: dict[str, dict[str, tuple[str, str]]] = {
    ARM64: {
        LEAP: _JUMP,
        VIEWS_BUILT: _ROOMS,
        VECTORIZED: ("the table of what each compiler vectorises has no section for GCC 13 on aarch64, and two raster "
                     'kernels (rt_thermal_rgb, rs_crt_degauss_grid) do not vectorise for SVE2',
                     "that section laid on the runner (tools/cores/vectorized.py --json there, --take here), the two "
                     'kernels made to vectorise there'),
    },
    MACOS: {
        **dict.fromkeys(DRAWN, _DRAWN),
        LEAP: _JUMP,
        VIEWS_BUILT: _ROOMS,
        AERO_CORE: _OBJDUMP, MPPI_CORE: _OBJDUMP,
        GAZE: _CGL, VIEWS_FRONT: _CGL, SIGHT: _CGL, VIEWS_STUTTERS: _CGL,
        NATIVE_SYSID: ("the native board's identification ran 1868 s alone %s, 100 s on x86-64: past any part's "
                       'time' % _THREE,
                       "the native board's pace there traced: the wall it waits on, or its loop too slow on that runner"),
        NATIVE_BODY: ("the native board's body did not end in the 60 minutes its probe was given %s" % _THREE,
                      "the native board's pace there traced, as its identification's"),
        VIEWS_KITTY: ("the front page under a typed terminal never stands whole on the macOS runner: 300 s waiting in "
                      'typed_at.until, the suite cut', "the page's terminal traced there: what it waits for"),
        NATIVE: ("two timing checks - the board's clock keeping the wall's, 500 periods of the timer - %s: a fault or "
                 "the runner's load, not yet known" % _THREE,
                 'the Renode and numerics lane measuring them there; the checks are not loosened'),
        CONTROLLER: ("the model's stream misses its 0.6 s alarm row %s (knees at 18 of 30 degrees)" % _THREE,
                     'the stream timed there: the failsafe on time, or the runner too slow for it'),
        VIEWS_DEMO: ("the rotor demo's switches spend 18.3 %% of their margin where 20 is asked, %s" % _THREE,
                     "the page's switches timed on that runner"),
        VIEWS_JITTER: ("the beat's hand-off timed past its grace %s (54.13)" % _THREE, 'the beat timed on that runner'),
        DAQ_API: ("the sweep's stamps span 0.1987 s of the wall where the check asks the sweep's count's; %s" % _THREE,
                  "the front door's clock against the wall traced there"),
        HOTSWAP: ('the prefetch core pins no library on macOS (pinned_libs 0, two asked)',
                  'a pinning of the mapped libraries on macOS, as on Linux and Windows'),
        SE3_GRIP: ('under friction no root is taken on a vector\'s lanes, nor on a single number, with GCC 15 for NEON',
                   'the friction roots vectorised for NEON, or the check told what that compiler lays'),
        ORTHO: ("five checks of the gym's texts fail: the robot's state and modes come back empty, a crouch reads 0.00",
                'a divergence trace against x86-64: a text compiled or timed otherwise on macOS'),
        DOCKS: ("the bed offers none of its docks in 30 s awake, and the chair's approach stops at its corners",
                'a divergence trace of the approach against x86-64'),
        ERRANDS: ('F for chair falls on its rise from the floor (fallen 0.105), where x86-64 completes it',
                  'a divergence trace of the rise against x86-64'),
        SCENARIOS: ('ice_told went 2.79 m where 2.8 is asked: a knife edge the reference passes',
                    "a divergence trace of the walk on ice against x86-64"),
    },
    AVX512: {},
}
