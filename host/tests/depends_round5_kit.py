"""Round-5 regression tests for CI hotfix, UI style caching, RCU 0-ring ABI, C11 bounds, and firmware fail-safes."""
import ctypes
import math
import time


def _check_stand_and_ui_caches(report):
    from rich.style import Style
    from coaxial.graphics import foc_panel, quat_panel, retro_meters
    from machine.rig import ansi
    from terminal import stand

    seen = []
    orig_draw = stand._draw
    with stand._LOCK:
        orig_stage = dict(stand._STAGE)
        stand._STAGE['ready'] = True
        stand._STAGE['lit'] = None
        stand._STAGE['crew'] = 'crew-sentinel'
    try:
        def _legacy_three_arg(view, width, height):
            seen.append((width, height, getattr(stand._TLS, 'refs', None)))
            return 'frame-ok'

        stand._draw = _legacy_three_arg
        frame = stand.turntable(stand.fresh(time.monotonic()), 20, 8)
    finally:
        stand._draw = orig_draw
        with stand._LOCK:
            stand._STAGE.clear()
            stand._STAGE.update(orig_stage)
    report.check('stand.turntable passes crew via thread-local storage cleanly under 3-arg _draw monkeypatch',
                 frame == 'frame-ok' and len(seen) == 1 and seen[0] == (20, 8, (None, 'crew-sentinel')),
                 (frame, seen))

    f_a = foc_panel._cell_style((72, 246, 178), (5, 16, 13))
    f_b = foc_panel._cell_style((72, 246, 178), (5, 16, 13))
    q_rows = quat_panel.quat_rows((0.1, 0.2, 0.3, 0.9), 1.0)
    fg_a = ansi.code((11, 22, 33))
    fg_b = ansi.code((11, 22, 33))
    row_a = ansi.run_row(['A', 'B'], [(11, 22, 33), (11, 22, 33)])
    row_b = ansi.run([('A', (11, 22, 33)), ('B', (11, 22, 33))])
    sync_ok = all(isinstance(s, Style) for s in retro_meters._SYNC_STYLES)
    report.check('Graphics RGB Style and ANSI escape helpers reuse cached immutable objects across frames',
                 f_a is f_b and fg_a is fg_b and row_a == row_b and len(q_rows) == quat_panel.QUAT_H and sync_ok,
                 (f_a is f_b, fg_a is fg_b, row_a == row_b, len(q_rows), sync_ok))


def _check_ipc_rcu_and_kept(report):
    import numpy as np
    from coaxial.acquire.fanout import Fanout
    from machine.process import rcu
    from tools.cores import kept

    neg_zero_diff = not kept.same(-0.0, 0.0)
    pos_zero_same = kept.same(0.0, 0.0)
    nan_same = kept.same(float('nan'), float('nan'))
    report.check('kept.same distinguishes -0.0 from +0.0 and matches NaN bit patterns like ndarray.tobytes',
                 neg_zero_diff and pos_zero_same and nan_same,
                 (neg_zero_diff, pos_zero_same, nan_same))

    ring = Fanout(stride=4, capacity=4)
    big = bytearray(range(40))  # 10 records of 4 bytes into capacity 4
    ring.put(big)
    blob, first, lost, nxt = ring.take(0)
    report.check('Fanout.put exceeding capacity keeps trailing capacity records without wrap corruption',
                 bytes(blob) == bytes(big[-16:]) and first == 6 and lost == 6 and nxt == 10,
                 (bytes(blob), first, lost, nxt))

    link = rcu.Link.made((), cols=2, capacity=4)
    try:
        src = np.array([[1.5, 2.5, 3.5], [4.5, 5.5, 6.5]], dtype=np.float64)
        link.published(src)
        got = link.taken()
        bad_tap = link.tap(src[0], ring=-1)
    finally:
        link.closed()
    rcu_ok = (got is not None and got[0] == 1 and np.array_equal(got[1], src) and not bad_tap)
    report.check('wbc_rcu handles 0-ring shared-memory bank offsets identically to Python and rejects negative rings',
                 rcu_ok, (None if got is None else got[0], bad_tap))


def _check_c11_wrappers_and_moves(report):
    import numpy as np
    from tools.cores import bedexit, build as c_build, scoot, sensed, vision, way

    if c_build.find_cc() is None:
        return

    bad_bed = False
    try:
        bedexit.step(np.zeros(4, dtype=np.float32), np.zeros(4, dtype=np.float64),
                     np.zeros(60), 0.0, 0.01, 0.0, 0.0, 0.0)
    except ValueError:
        bad_bed = True

    bad_scoot = False
    try:
        scoot.step(np.zeros(2, dtype=np.float64), np.zeros(60, dtype=np.float64),
                   np.zeros(60), 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    except ValueError:
        bad_scoot = True

    mv = sensed.move('bed-entry')
    bad_sensed = False
    try:
        mv.step(np.zeros(10, dtype=np.float64)[::2], np.zeros(60, dtype=np.float64),
                np.zeros(60), 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    except ValueError:
        bad_sensed = True

    q0 = np.zeros(60, dtype=np.float64)
    st = bedexit.laid(q0, 0.0)
    cmd = np.zeros(60, dtype=np.float64)
    st[0] = float('nan')
    done_nan = bedexit.step(st, cmd, q0, 0.05, 0.01, 0.0, 0.0, 0.0)
    report.check('C move wrappers reject non-contiguous/short buffers and clamp corrupt NaN phase indices safely',
                 bad_bed and bad_scoot and bad_sensed and math.isfinite(done_nan),
                 (bad_bed, bad_scoot, bad_sensed, done_nan))

    gaps_zero_k = way.gaps(np.zeros((1, 3)), np.zeros(4), 0, np.ones(1, dtype=np.uint8),
                           np.zeros(4), np.zeros((1, 2)), np.zeros((1, 2, 2)), np.zeros((1, 2)))
    bad_apart = False
    try:
        way.apart(np.zeros((2, 2)), np.zeros((3, 2)), np.zeros((1, 2, 2)), np.zeros((1, 2)))
    except ValueError:
        bad_apart = True
    report.check('way.gaps rejects k_dirs <= 0 and way.apart rejects truncated footprint arrays',
                 gaps_zero_k is None and bad_apart, (gaps_zero_k, bad_apart))

    huge = vision.box_i64(np.ones((3, 3), dtype=np.int64), 5000)
    ok_box = vision.box_i64(np.ones((3, 3), dtype=np.int64), 1)
    bad_warp = vision.warp_u8(np.zeros((4, 4, 3), dtype=np.uint8), np.zeros(8, dtype=np.int32),
                              np.zeros(8, dtype=np.int32), np.zeros(4, dtype=np.uint8), 2, 2, 16)
    report.check('vision.box_i64 refuses radius > 4096 and vision.warp_u8 refuses bits > 15 / short tables',
                 huge is None and ok_box is not None and int(ok_box[1, 1]) == 9 and bad_warp is None,
                 (huge, None if ok_box is None else int(ok_box[1, 1]), bad_warp))


def _check_c11_cores_and_firmware(report):
    from tools.cores import build as c_build
    from tools.cores.drive import INCLUDES as DRV_INC, SOURCES as DRV_SRC, Drive
    from tools.cores.thermal import INCLUDES as TH_INC, NODES as TH_NODES, SOURCES as TH_SRC, Model

    if c_build.find_cc() is None:
        return

    tlib = ctypes.CDLL(c_build.cached(TH_SRC, TH_INC, 'thermal')[0])
    with Model(tlib) as model:
        nan_limits = [float('nan')] + model.limits()[1:]
        nd_nan = float(model.node_derate(TH_NODES[0], limits=nan_limits))
    report.check('thermal_node_derate fails safe to 0.0 when SOA limit is NaN',
                 nd_nan == 0.0, nd_nan)

    dlib = ctypes.CDLL(c_build.cached(DRV_SRC, DRV_INC, 'drive')[0])
    with Drive(dlib) as drv:
        sc, duties = drv.svm(1.0, 0.0, float('nan'))
    report.check('drive_svm outputs zero duties fail-safe when vdc is NaN',
                 sc == 0.0 and duties == (0.0, 0.0, 0.0), (sc, duties))


def test_round5_audit_leaks_ui_c11_and_firmware(report):
    """Verify Round-5 stand TLS hotfix, UI style caches, RCU 0-ring ABI, C11 wrapper bounds, and firmware fail-safes."""
    _check_stand_and_ui_caches(report)
    _check_ipc_rcu_and_kept(report)
    _check_c11_wrappers_and_moves(report)
    _check_c11_cores_and_firmware(report)
