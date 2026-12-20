"""Round-4 regression tests for daemon-handle leaks, C11 bounds/NaN fail-safes, and IPC lifecycle."""
import gc
import math
import subprocess
import sys
import warnings
from types import SimpleNamespace


def _check_broker_and_probe(report):
    from coaxial.comm import broker, ports
    from coaxial.devices import board

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always', ResourceWarning)
        with subprocess.Popen(
            [sys.executable, '-X', 'utf8', '-c', 'pass'],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        ) as proc:
            proc.wait(timeout=5.0)
            broker.detach_daemon(proc)
        del proc
        gc.collect()
    res_warns = [w for w in caught if issubclass(w.category, ResourceWarning)]
    report.check('broker.detach_daemon leaves zero ResourceWarning on Popen GC',
                 not res_warns, len(res_warns))

    seen_flags = []
    orig_connect = board.connect

    class _FakeSess:
        def version_info(self):
            return {'firmware': '1.0.0'}

        def close(self):
            pass

    def _spy_connect(port=None, *args, **kwargs):
        _ = (port, args)
        seen_flags.append(kwargs.get('spawn_broker', True))
        return _FakeSess()

    board.connect = _spy_connect
    try:
        got = ports.probe('COM99')
    finally:
        board.connect = orig_connect
    report.check('ports.probe disables broker daemon spawning during passive probes',
                 seen_flags == [False] and got is True, (seen_flags, got))


def _check_stream_and_aside(report):
    from coaxial.acquire.fanout import Fanout
    from coaxial.acquire.stream import TaskStream
    from machine.errors import MachineError
    from machine.process.aside import Aside

    ring = Fanout(stride=8, capacity=6)
    src_a = bytearray(i & 0xFF for i in range(32))
    src_b = bytearray((100 + i) & 0xFF for i in range(24))
    ring.put(src_a)
    ring.put(src_b)
    blob, first, lost, nxt = ring.take(0)
    expected_tail = (src_a + src_b)[-6 * 8:]
    report.check('Fanout 2-run memoryview copy preserves exact record byte order across wrap',
                 bytes(blob) == bytes(expected_tail) and first == 1 and lost == 1 and nxt == 7,
                 (len(blob), first, lost, nxt))

    class _StoppedReader:
        running = False

        def __init__(self, blocks):
            self._blocks = list(blocks)

        @staticmethod
        def raise_if_failed():
            return None

        def take(self):
            return self._blocks.pop(0) if self._blocks else []

        def __len__(self):
            return len(self._blocks)

    class _DummyStream(TaskStream):
        def __init__(self, reader):
            self._reader = reader
            self.board = None

    ts = _DummyStream(_StoppedReader([[{'v': 1}]]))
    # Simulate empty first take followed by final buffered record visible after running=False check:
    seq_takes = [[], [{'v': 42}], []]
    ts._reader.take = lambda: seq_takes.pop(0)
    got_blocks = list(ts.read_buffer(count=1, timeout=0.1))
    report.check('TaskStream.read_buffer drains final queued records after reader thread stops',
                 got_blocks == [[{'v': 42}]], got_blocks)

    calls = [0]

    class _LateFailReader:
        running = False

        @staticmethod
        def raise_if_failed():
            calls[0] += 1
            if calls[0] >= 2:
                raise RuntimeError('reader died')

        @staticmethod
        def take():
            return []

    ts_err = _DummyStream(_LateFailReader())
    raised = False
    try:
        list(ts_err.read_buffer(count=1, timeout=0.1))
    except RuntimeError:
        raised = True
    report.check('TaskStream.read_buffer surfaces terminal failure set concurrently with thread exit',
                 raised)

    aside = Aside('machine.eyes.vision', 'test vision')
    aside.close()
    refused = False
    try:
        aside.send(('ping',))
    except MachineError:
        refused = True
    report.check('Closed Aside refuses send without spawning an orphan worker subprocess',
                 refused and aside.process is None, (refused, aside.process))


def _check_raster_and_vision_bounds(report):
    import numpy as np
    from tools.cores import raster, raster_braille, vision

    rows_short = [SimpleNamespace(text='abc', bg=b'\x00\x00\x00', put={-2: ('x', None), 99: ('y', None)})]
    free_short = raster_braille.crt_mark_free(rows_short, width=3, height=2)
    rows_ok = [
        SimpleNamespace(text='abc', bg=b'\x00\x00\x00', put={-2: ('x', None), 1: ('y', None), 9: ('z', None)}),
        SimpleNamespace(text='   ', bg=b'\x00\x00\x00', put={}),
    ]
    free_ok = raster_braille.crt_mark_free(rows_ok, width=3, height=2)
    field_zero = (None if free_ok is None else raster_braille.crt_field(
        free_ok, 3, 2, 7, 1.0, 0.0, float('nan'), decay_rows=0.0, noise_base=0.05, noise_swell=0.02, band_density=0.01))
    ov_empty = raster_braille.braille_stamp_ov(np.zeros((2, 0), dtype=np.uint8), 0, 2)
    prop_short_ink = raster_braille.braille_prop(
        np.ones((4, 4), dtype=np.bool_), np.ones(3, dtype=np.float64), 0,
        np.zeros((1, 2), dtype=np.uint8), np.zeros((1, 2), dtype=np.uint8),
        np.zeros((1, 1, 3), dtype=np.float64), 2, height=1,
    )
    field_ok = (free_ok is None) or (
        free_short is not None and field_zero is not None and len(field_zero) == 4)
    report.check('raster_braille handles short rows, out-of-range puts, zero decay, and short ink',
                 field_ok and ov_empty is None and prop_short_ink is False,
                 (field_ok, ov_empty, prop_short_ink))

    laid = (
        np.array([5], dtype=np.int64), np.zeros((1, 3)), np.zeros((1, 3)),
        np.zeros(0, dtype=np.int64), np.zeros(0), np.zeros((0, 3)), np.zeros((0, 3)), None, None,
    )
    short_pos = np.zeros((2, 3), dtype=np.float64)
    short_nrm = np.zeros((2, 3), dtype=np.float64)
    drape_refused = not raster.drape_row(
        short_pos, short_nrm, np.eye(3), np.zeros(3), np.eye(3), np.zeros(3), laid, rot_axes=[], rot_rads=[],
    )
    warp_refused = vision.warp_u8(
        np.zeros((4, 4, 3), dtype=np.uint8), np.zeros(2, dtype=np.int32),
        np.zeros(16, dtype=np.int32), np.zeros(4, dtype=np.uint8), 2, 2, 4,
    ) is None
    report.check('raster.drape_row and vision.warp_u8 refuse out-of-bounds indices and short lookup tables',
                 drape_refused and warp_refused, (drape_refused, warp_refused))


def _check_c_core_failsafes(report):
    import ctypes
    import struct
    from coaxial.devices.boot import HEADER, MAGIC, RUN_BASE
    from coaxial.simulated.boot import SimulatedBoot
    from tools.cores import aero, build as c_build
    from tools.cores.thermal import AMBIENT, INCLUDES, NODES, SOURCES, Model, power

    if c_build.find_cc() is None:
        return
    tlib_path, _warn = c_build.cached(SOURCES, INCLUDES, 'thermal_r4_check')
    tlib = ctypes.CDLL(tlib_path)
    with Model(tlib) as model:
        below = model.budget(limits=[AMBIENT - 5.0] * len(NODES))
        p_nan = power(tlib, phase_amps=(float('nan'), 0.0, 0.0), switching=True)
        nan_budget = model.budget(watt=p_nan)
    report.check('Thermal C budget skips finite limits <= ambient while failing safe on NaN watts',
                 below['derate'] == 1.0 and not below['tripped']
                 and nan_budget['tripped'] and nan_budget['derate'] == 0.0,
                 (below['derate'], nan_budget['tripped'], nan_budget['derate']))

    core = aero.Core()
    neg_qnan = struct.unpack('d', struct.pack('Q', 0xFFF8000000000001))[0]
    f_nan, _bound = core.share([neg_qnan, math.inf, -math.inf, float('nan')],
                               [1.0, 2.0, 3.0, 4.0], [5.0, 6.0, 7.0, 8.0])
    aero_ok = all(math.isfinite(v) and lo <= v <= hi
                  for v, lo, hi in zip(f_nan, (1.0, 2.0, 3.0, 4.0), (5.0, 6.0, 7.0, 8.0)))
    report.check('Branchless aero_share sanitizes -qNaN and +-Inf into finite box-clamped thrusts',
                 aero_ok, f_nan)

    sim_boot = SimulatedBoot()
    sim_boot.hold(session=0x1234)
    who = sim_boot.who()
    assert who is not None
    sim_boot.assign(who['uid'], 1, position=0)
    img = bytearray((i & 0x7F) for i in range(HEADER + 64))
    struct.pack_into('<II', img, 0, 0x20010000, RUN_BASE + 0x1001)
    struct.pack_into('<IIII', img, HEADER, MAGIC, len(img), 1, sim_boot.type)
    sim_boot.erase(sim_boot.type, bytes(img))
    oversized_ignored = sim_boot.chunk(0, b'\xAA' * 225) is None and 0 not in sim_boot.held
    for idx in range(sim_boot.chunks):
        piece = bytes(img[idx * 224:(idx + 1) * 224])
        if idx + 1 == sim_boot.chunks:
            piece = piece.ljust(224, b'\xAA')
        sim_boot.chunk(idx, piece)
    report.check('SimulatedBoot.chunk rejects >CHUNK payloads and clips final 224-byte chunk to image size',
                 oversized_ignored and sim_boot.ram[len(img)] == 0xFF and len(sim_boot.held) == sim_boot.chunks,
                 (oversized_ignored, sim_boot.ram[len(img)], len(sim_boot.held), sim_boot.chunks))


def test_round4_audit_leaks_bounds_and_failsafes(report):
    """Verify Round-4 daemon handle cleanup, stream/aside guards, C11 raster/vision bounds, and C core fail-safes."""
    _check_broker_and_probe(report)
    _check_stream_and_aside(report)
    _check_raster_and_vision_bounds(report)
    _check_c_core_failsafes(report)
