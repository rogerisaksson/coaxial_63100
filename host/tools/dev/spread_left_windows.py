"""The suites not yet held on the gate's Windows platforms, a row a suite (`tools.dev.spread_left`).

    ON_X86[suite], ON_ARM[suite]     # (why it does not hold there, what it would take)

x86-64 Windows is GitHub's windows-latest: the Python its own, the robot's C for AVX2 by the GNU compiler setup lays
on Windows, the robot's eyes on Mesa's software OpenGL. Every offline suite there once on each Python (runs
51211929390, Python 3.12, and 51214172511, Python 3.14): every one holds. arm64 Windows is GitHub's windows-11-arm,
a Cobalt 100: the arm64 Python and nothing translated, the robot's C by Arm's GNU compiler for it, a weekly build of
GCC's trunk: no release of GCC is built for an arm64 Windows. Every offline suite
there once (run 51214172511, Python 3.14): 87 of 174 hold; with no compiler of its own, 12. MuJoCo built there of its
pinned sources with nothing contracted (tools/setup/studio.py), every suite that asks for it once (run 51330942123,
Python 3.12): 18 more hold, and the robot's world stops at its law's BLAS.
"""
from tools.dev import suites_named as s

#: A suite that lays the robot's world, or starts a process that does (run 51330942123).
_BLAS = ("the robot's law in C binds numpy's own ILP64 OpenBLAS (tools.cores.motion.numpy_blas), and numpy's win_arm64 "
         "wheel carries its LP64 build alone (numpy.libs/scipy_openblas-*.dll): the suite ends in RuntimeError 'numpy "
         "carries no scipy-openblas64 beside it' as it lays the robot's world",
         "the law in C on the repository's own fixed-order kernels, no OpenBLAS asked of numpy")
#: A suite that draws the robot's prints as CAD.
_CAD = ("cadquery's kernel (cadquery-ocp), VTK, casadi and nlopt publish no wheel for an arm64 Windows, on PyPI or "
        "conda-forge: the kernel refuses every solid asked (ModuleNotFoundError: No module named 'cadquery')",
        "those wheels from their projects, or OCCT and its bindings built from source there and kept as an input: "
        "hours on the runner's four processors, not tried")
_MCP = ("cryptography, which mcp asks for, publishes no wheel for an arm64 Windows: coaxial_mcp.server does not import",
        "a cryptography wheel for win_arm64 from its project, or its build from source there")

ON_X86: dict[str, tuple[str, str]] = {}
ON_ARM: dict[str, tuple[str, str]] = {
    **dict.fromkeys((
        s.AFFORD, s.BORNE, s.BUSES, s.CAMERA, s.CHAIN, s.CHAIR_SEATED, s.CLASSES, s.COMPILED, s.DEPENDS, s.DOCKS, s.DSP,
        s.ENGRAMS, s.ERRANDS, s.FLOOR, s.GATE, s.GAZE, s.GYNOID, s.HOTSWAP, s.INTROSPECT, s.KERNEL, s.LEAP,
        s.METACOMPILER_RIG, s.MIRRORS, s.MOVE_HANDOVER, s.FLOOR_MOVES, s.NATIVE_BODY, s.NATIVE_SYSID, s.ORTHO, s.PLATFORM, s.PORTED,
        s.POSTURES, s.QP, s.QUICK, s.REGISTRY, s.RELIEF, s.REPLAYS, s.SCENARIOS, s.SHIELD, s.SIGHT, s.SITUATION, s.SYSID,
        s.SYSID_LIVE, s.TICK, s.TUNE, s.TURN_ENTRY, s.VIEWS_FLOOR, s.VIEWS_SEAT, s.WASD, s.WBC_CORE, s.WEAR,
        s.WRENCH), _BLAS),
    s.METACOMPILER_PACK: ("two checks of the link's step in C - 'the link's step in C is its step in python on the study's "
                          "curve, bit for bit' and its braked twin - end in numpy_blas's RuntimeError (`_BLAS`)", _BLAS[1]),
    s.AERO_CORE: ("its check 'in this host's code no flag is set from its data' reads csetm in aero_share.c as Arm's GCC 17 "
                  "(17.0.0 20261219) builds it for an arm64 Windows (run 51330942123)",
                  "that compiler's csetm settled against the check: the code that asks it, or the check's word for it"),
    s.VIEWS_FRONT: ("three checks of show_humanoid.py: 'exits 0 simulated' - its drawing's CAD kernel refuses (`_CAD`) -, "
                    "'raised nothing' and 'humanoid runs here for two frames and answers 0' (answered 64) - its law in C "
                    "at numpy_blas (`_BLAS`)", "cadquery's wheels for win_arm64, and the law in C on its own kernels"),
    **dict.fromkeys((s.BOARD_SINK, s.CRAFT_PARTS, s.HAND_SOLIDS, s.HELIQUAD_BUILT, s.VIEWS_BACK, s.VIEWS_BUILT, s.VIEWS_CLAMPS, s.VIEWS_CLIPPED, s.VIEWS_CLOTH,
                     s.VIEWS_CLOTHES, s.VIEWS_CLOTH_CORE, s.VIEWS_FACE, s.VIEWS_HOSES, s.VIEWS_PASSED, s.VIEWS_RIBBED, s.VIEWS_ROOMS, s.VIEWS_SOFT,
                     s.VIEWS_STUTTERS, s.VIEWS_TERMINAL, s.VIEWS_WORN), _CAD),
    **dict.fromkeys((s.MCP, s.STRUCTURE), _MCP),
    s.WBC: ("the process ends in an access violation in ntdll under numpy's OpenBLAS (numpy.linalg.inv, "
            "machine/stack/qp.py:147), x18 - the TEB's register - 0 in the main thread once tools.dev.focus is loaded "
            "and the stack's QP has run (run 51351098484); no call of the robot's C lands off an entry (run "
            "51341939124)", "what leaves x18 at 0 found - numpy 2.5.4's win_arm64 OpenBLAS alone of the process's "
            "libraries saves and restores it, in its kernels - and fixed where it lies"),
    s.WAYFINDER: ("numpy's wheel for an arm64 Windows carries no scipy-openblas64 beside it, and the robot's law in C "
                  "calls numpy's own BLAS (tools.cores.motion.numpy_blas)",
                  "an OpenBLAS the law in C links on an arm64 Windows, pinned as numpy's is elsewhere"),
    s.SETUP: ("two of setup's checks read every requirement as laid where the suite runs, and cadquery and mcp are laid "
              "on no arm64 Python there (.github/withheld.txt)",
              "those two distributions' wheels for win_arm64, their rows of .github/withheld.txt gone"),
    s.VECTORIZED: ("three checks (run 51461988586): Arm's GCC 17 builds no SVE2 core there, so the guard reads the cores for "
                   "NEON, and eight required kernels hold no vectorised loop for it (rs_strokes_emit, rs_fan_lit, "
                   "rs_radar_p7_trail, wy_tile_box, wy_tile_box_ap, wy_gap_theirs, vs_vox_tally, vs_voxel_add); and "
                   "GCC PR 54412's check counts x86's vector moves, none in an arm64 core",
                   "those kernels made to vectorise for NEON, or the kernels a NEON core must vectorise settled; that "
                   "check held to the x86 cores it is about"),
}
