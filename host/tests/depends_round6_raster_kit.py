"""Round-6 checks of the raster cores and the terminal's planes: keys, held rows, bounds, casts, sizes."""
import io
import sys
import types

#: A frame's sides whose cells' count, taken in a 32-bit `int`, comes to 3: 7 * 613566757 = 2**32 + 3.
WRAP_W, WRAP_H = 7, 613566757
#: A scratch buffer's first value in these checks: a kernel that refuses its sizes leaves every one in place.
KEPT = -7


def _call(kernel, *args):
    """`kernel` on `args`, each array given by its address and held until the kernel returns."""
    return kernel(*[a.ctypes.data if hasattr(a, 'ctypes') else a for a in args])


def _some(answer):
    """`answer`, a wrapper's or a library where the cores are built - as wherever these checks run: never None."""
    if answer is None:
        raise RuntimeError('a raster wrapper answered None where its library is built')
    return answer


def _check_plane_keys(report):
    """A plane's keys go with its styles: a row C lays no more grades no style that was let go."""
    from terminal.ui import chrome_row, tty_plane
    from tools.cores import raster_tty

    plane = tty_plane.Plane()
    plane._lay(2, 4)
    plane.key[4:] = 5000 * tty_plane.KINDS
    plane._styles_let_go()
    report.check("a plane lets its keys go with its styles: no row keeps the id of a style no longer held",
                 not plane.key.any(), plane.key.tolist())
    if raster_tty.lay() is None or raster_tty.lib() is None:
        return
    from rich.console import Console
    from rich.segment import Segment
    from rich.style import Style

    def line(text, style):
        return chrome_row.Row([Segment(text, style)])

    console = Console(color_system='truecolor', force_terminal=True, width=4, file=io.StringIO())
    red, green, blue = Style(color='red'), Style(color='green'), Style(color='blue')
    plane = tty_plane.Plane()
    plane.frame(console, [line('abcd', red), line('efgh', red)], None, False)
    plane.styles.extend([None] * (tty_plane.STYLES_CAP - 1 - len(plane.styles)))    # a page's styles, one short of all
    plane.frame(console, [line('abcd', red), line('efgh', green)], None, True)      # green the last a plane holds
    wide, last = line('\u4e2d\u6587', green), len(plane.styles) - 1
    try:
        got = plane.frame(console, [line('abcd', blue), wide], None, True)          # blue one more: the styles let go
    except IndexError as fault:
        got = fault
    report.check("a row turned wide across a styles rollover is still sent: its stale keys grade no style let go",
                 isinstance(got, bytes) and '\u4e2d\u6587'.encode('utf-8') in got and not wide.single
                 and last == tty_plane.STYLES_CAP - 1 and len(plane.styles) == 3, (repr(got)[:90], last))


class _Scanned:
    """A row as the phosphor scan reads one: its segments, its puts, a cell a character, every cell blank."""

    def __init__(self, segs, asked=None):
        self.segs, self.put, self.single, self.asked = segs, {}, True, asked

    def blank(self, _c):
        """Blank, `asked` run first: Python between the scan's reading of a cell and its taking it."""
        if self.asked is not None:
            self.asked()
        return True


class _Counted:
    """A row of no segments that counts the scan's readings of it."""

    def __init__(self):
        self.segs, self.put, self.read = [], {}, 0

    @property
    def single(self):
        """One cell a character; each asking counted."""
        self.read += 1
        return True


def _check_scan_holds(report):
    """The phosphor scan (quick_crt.c) holds its row and segment and finds its cell again once Python has run."""
    from tools.cores import raster_tty

    scan = raster_tty.scan()
    if scan is None:
        report.check('the phosphor scan holds what it reads across calls into Python', True, 'no quick extension')
        return
    width, stride, hot = 8, 10, object()
    seg = (' ' * 6 + 'X ', hot, None)
    last = _Counted()
    rows = [_Scanned([]), _Scanned([seg]), _Scanned([]), last]
    row, seen = rows[1], []

    def held():
        return sys.getrefcount(row), sys.getrefcount(seg)

    def classify(_style):
        seen.append(held())
        seen.append(rows.pop())
        return False, (16, 32, 48)

    helps = (classify, lambda _rgb, _prof: None, lambda _t: True, len, lambda t: [(c, 1) for c in t], 64, 'L', 'R')
    before = held()
    scan(rows, bytearray(b'\x01' * (stride * 6)), stride, None, None, 0, True, width, {}, helps)
    during = seen[0] if seen else (0, 0)
    report.check('the scan holds its row and its segment while Python runs, and reads no row taken from the list',
                 during == (before[0] + 1, before[1] + 1) and last.read == 0 and len(rows) == 3,
                 (before, during, last.read, len(rows)))

    room = bytearray(b'\x01' * (stride * 6))
    at = 3 * stride + 1 + 5                 # row 2's cell 5: where the halo's dot goes, left of the X at cell 6
    rows = [_Scanned([]), _Scanned([]), _Scanned([seg], asked=lambda: room.__delitem__(slice(at, None))),
            _Scanned([])]
    helps = (lambda _s: (False, (16, 32, 48)),) + helps[1:]
    try:
        got = scan(rows, room, stride, None, None, 0, True, width, {}, helps)
    except IndexError as fault:
        got = fault
    report.check("a halo's cell cut from the frame while its row is asked is an IndexError, as the twin's: no write",
                 isinstance(got, IndexError) and len(room) == at and rows[2].put.get(5) == ('L', None),
                 (repr(got), len(room), rows[2].put))


def _check_wrapper_sizes(report):
    """The wrappers hold each buffer to what its kernel reads, and refuse what a kernel would leave unwritten."""
    import numpy as np
    from tools.cores import raster, raster_board, raster_draw

    pos = np.array([[0, 0, 0], [4, 0, 0], [0, 4, 0], [8, 0, 0], [12, 0, 0], [8, 4, 0]], dtype=np.float64)
    idx = np.array([[0, 1, 2], [3, 4, 5]], dtype=np.int32)
    nrm = np.array([[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]])
    cam = {'width': 16, 'height': 12, 'distance': 2.0, 'scale': 2.0, 'cx': 0.0, 'cy': 8.0, 'aspect': 1.0}
    eye = np.eye(3)
    both = np.array(_some(raster.triangles((pos, idx, nrm), eye, cam))[0]).reshape(12, 16)
    one = np.array(_some(raster.triangles((pos, idx, nrm[:1]), eye, cam))[0]).reshape(12, 16)
    f_both = _some(raster_board.raster_folded((pos, idx, nrm), eye, cam, 8, 3, None, 0.0))[0]
    f_one = _some(raster_board.raster_folded((pos, idx, nrm[:1]), eye, cam, 8, 3, None, 0.0))[0]
    drawn = (both[7, 1] > 0.0, both[7, 9] > 0.0, one[7, 1] > 0.0, one[7, 9] == 0.0,
             f_both[8] > 0.0, f_both[12] > 0.0, f_one[8] > 0.0, f_one[12] == 0.0)
    report.check('a mesh of fewer normals than triangles is drawn to its normals: none read past them', all(drawn),
                 drawn)

    depth, floor, noise, ink = np.zeros((4, 4)), np.zeros((4, 4)), np.zeros(4096), (1.0, 1.0, 1.0)
    rgb, dots = np.zeros((4, 4, 3), dtype=np.uint8), np.zeros(32, dtype=np.uint8)
    whole = raster.braille_cells(depth, rgb, floor, noise, dots[:16], dots[:16], dots[:16], floor_ink=ink, leader_ink=ink, width=2, height=1)
    masks = [[dots[:8] if k == j else None for k in range(3)] for j in range(3)]
    short = [raster.braille_cells(depth, rgb, floor, noise, m[0], m[1], m[2], floor_ink=ink, leader_ink=ink, width=2, height=1) for m in masks]
    thin = raster.braille_cells(depth, rgb[..., :2], floor, noise, None, None, None, floor_ink=ink, leader_ink=ink, width=2, height=1)
    report.check("the Braille fold refuses an overlay, an alone or a leaders plane shorter than its dots",
                 whole is not None and short == [None, None, None], [got is None for got in [whole] + short])
    report.check('the Braille fold refuses a raster of fewer than three channels: no cells returned unwritten',
                 thin is None, type(thin).__name__)

    runs = [('a', [(1.0, 1.0, 2.0), (6.0, 2.0, 3.0), (2.0, 3.0, 4.0)], 1.0)]
    laid = raster_board.ground_runs_shaded(runs, None, 4, 8, 4, 1.0, 8.0)
    cut = raster_board.ground_runs_shaded(
        runs, None, 4, 8, 4, 1.0, 8.0,
        roll=lambda fx, fy: (np.ascontiguousarray(fx)[:-1], np.ascontiguousarray(fy)[:-1]))
    pk = _some(raster_board.packed_runs(runs))
    lone = raster_board.ground_shaded(pk[0], pk[1], pk[2], pk[3], np.ascontiguousarray(pk[4])[:1], pk[5], pk[6],
                                      horizon_id=pk[7], width=8, height=4, near_depth=1.0, reach=8.0)
    report.check("the ground refuses points a roll left fewer than its segments' ends, and lines fewer than segments",
                 laid is not None and len(laid[0]) > 0 and cut is None and lone is None,
                 (None if laid is None else len(laid[0]), cut is None, lone is None))

    frame = types.SimpleNamespace(width=2, height=1, dots=None, owner=None, alpha=None, tally=[[None, None]])
    seat = {'kind': np.zeros((0, 16), dtype=np.int8), 'a': np.zeros((0, 16)), 'b': np.zeros((0, 16)),
            '_xc': np.zeros(0, dtype=np.int32), '_yc': np.zeros(0, dtype=np.int32)}
    radii = types.SimpleNamespace(tooth_in=1.0, tooth_out=2.0, magnet_in=3.0, magnet_out=4.0, line=0.5)
    done = raster_draw.csec_body(frame, seat, radii, 0.0, 12, 14, None, blur=0.0)
    none = [raster_draw.csec_body(frame, seat, radii, 0.0, slots, poles, None, blur=0.0)
            for slots, poles in ((0, 14), (12, 0), (-3, 14))]
    report.check('the cross-section refuses no slots or no poles: no frame laid from a scratch its kernel left',
                 done is True and frame.dots == [[0, 0]] and none == [False, False, False], (done, frame.dots, none))


def _check_casts(report):
    """A value far out of range, or none at all, is held to its range ahead of its cast: the picture's own end."""
    import numpy as np
    from tools.cores import raster_board, raster_braille, raster_draw, raster_retro

    high, u = 11, 0.3
    shift, pinch, chroma = _some(raster_retro.crt_degauss_grid(high, 8, u, 1e300, 0.0, 0.0, 0.0))
    band = 1.0 / max(2.5, high * 0.28)
    lit = [abs(r - u * (high - 1)) * band < 1.0 for r in range(high)]
    held = [(c == 255 and abs(s) == 6) if on else (c == 0 and s == 0) for on, s, c in zip(lit, shift, chroma)]
    report.check("a degauss of a huge envelope saturates: full chroma and a six-cell shear under its wave, none off it",
                 all(held) and not any(pinch), (shift, pinch, chroma))

    grid = b'\x01' * (10 * 6)
    kinds = _some(raster_braille.crt_field(bytearray(grid), 8, 4, 7, 1e300, 0.0, 10.0, decay_rows=4.0, noise_base=0.0, noise_swell=0.0, band_density=1.0))[3]
    none = _some(raster_braille.crt_field(bytearray(grid), 8, 4, 7, float('nan'), 0.0, 10.0, decay_rows=4.0, noise_base=0.0, noise_swell=0.0, band_density=1.0))[3]
    wake = sorted({k for k in kinds if k >= 8})
    report.check("the scan's wake under a huge pulse is its brightest level, under no pulse at all a level still",
                 wake == [15] and all(0 <= k <= 15 for k in none), (wake, sorted(set(none))))

    lib = _some(raster_draw.library())
    out = [np.zeros(2), np.zeros(2)] + [np.zeros(2, dtype=np.int32) for _ in range(4)] + [np.zeros(1, dtype=np.int32)]
    ramp, lut = np.arange(40, 50, dtype=np.int32), np.zeros(768, dtype=np.int32)
    lut[:3] = (10, 20, 30)
    _call(lib.rs_ascii3d_resolve, np.ones(2), np.full(2, -1e300), np.ones(2, dtype=np.int32), 2, 1, 2, 1, 1, ramp, 10,
          0, 1, 35, -1, 1, lut, 0, *out)
    band, tone = out[3].tolist(), out[5].tolist()
    report.check("a cell's band far past the ramp is the deepest: its shade the tint's third, no wrapped `int`",
                 band == [2 ** 31 - 1] * 2 and tone == [30, 30], (band, tone))

    rgba, unit = np.full(8, 9, dtype=np.uint8), np.array([0.0, 0.0, 1.0])
    _call(lib.rs_lit_shade_win, 2, 2, np.arange(2, dtype=np.int32), np.array([np.nan, 0.0, 1.0, 0.0, 0.0, 1.0]),
          np.ones(2, dtype=np.uint32), np.zeros(4), np.eye(3), unit, unit, unit, np.full(12, 0.5), rgba)
    report.check('a point of no normal (NaN) is shaded black, its neighbour as ever',
                 rgba.tolist() == [0, 0, 0, 255, 196, 196, 196, 255], rgba.tolist())

    levels, codes = np.array([np.nan, 0.6, 1.5, 2.0]), np.arange(100, 109, dtype=np.int64)
    glyph, flat = np.zeros(4, dtype=np.int64), np.zeros(4)
    _call(_some(raster_board.library()).rs_paint_glow, 4, 1, np.ones(4, dtype=np.uint8), levels, 0, 0, flat, flat, 0, 0,
          np.zeros(6), flat, flat, codes, np.zeros(6, dtype=np.int64), 2, glyph, np.zeros(4, dtype=np.int64), 0)
    report.check('a cell of no level (NaN) glows on the first rung, the others on their own',
                 glyph.tolist() == [101, 101, 103, 104], glyph.tolist())


def _check_wraps(report):
    """A kernel handed a frame of more cells than an `int` counts refuses it whole: nothing wrapped, nothing written."""
    import numpy as np
    from tools.cores import raster_board, raster_draw

    lib = _some(raster_board.library())
    region, queue, slot = (np.full(64, KEPT, dtype=np.int32) for _ in range(3))
    glyph, wide = np.full(64, KEPT, dtype=np.int64), np.zeros(64, dtype=np.int64)
    flat, bytes64 = np.zeros(64), np.zeros(64, dtype=np.uint8)
    _call(lib.rs_edge, WRAP_W, WRAP_H, bytes64, 0, 0, np.zeros(2048, dtype=np.int64), wide, 2, region, queue, glyph,
          wide.copy())
    laid = _call(lib.rs_ground_shaded, 0, flat, flat, flat, region.copy(), region.copy(), flat, -1, WRAP_W, WRAP_H,
                 1.0, 8.0, flat.copy(), 64, slot, np.zeros(64, dtype=np.uint64), wide.copy(), wide.copy(), wide.copy(),
                 flat.copy(), flat.copy(), region.copy(), bytes64.copy())
    kept = [bool((a == KEPT).all()) for a in (region, queue, glyph, slot)]
    report.check('the silhouette and the ground refuse a frame whose cells wrap an `int`: no cell of theirs written',
                 all(kept) and laid == 0, (kept, laid))

    out = [np.full(2, float(KEPT)), np.full(2, float(KEPT))] + [np.full(2, KEPT, dtype=np.int32) for _ in range(5)]
    _call(_some(raster_draw.library()).rs_ascii3d_resolve, np.ones(4), np.ones(4), 0, 2, 1, 3, 1, 2,
          np.arange(40, 50, dtype=np.int32), 10, 0, 0, 35, -1, 0, 0, 0, *out)
    kept = [bool((a == KEPT).all()) for a in out]
    report.check("the resolve refuses a cell row wider than its framebuffer's: no sample read past a row's end",
                 all(kept), kept)


def _check_refusals(report):
    """A wrapper refuses such a frame before its kernel is asked, and before any buffer of its size is made."""
    import numpy as np
    from tools.cores import raster, raster_board, raster_draw

    side, flat = 65536, np.zeros(4)
    cam = {'width': side - 1, 'height': side - 1, 'distance': 2.0, 'scale': 2.0, 'cx': 0.0, 'cy': 0.0}
    frame = types.SimpleNamespace(width=side // 2, height=side // 8)
    refused = (raster.splat_bins(np.zeros((1, 3)), np.zeros(1, dtype=np.uint32), np.eye(3), cam, np.zeros(3), 2, 0.0),
               raster_board.paint_edge(side, side, None, None, False, None, None, glyph=None, tone=None),
               raster_board.ground_shaded(flat, flat, flat, [], [], [], 1, horizon_id=-1, width=side, height=side, near_depth=1.0, reach=8.0),
               raster_draw.csec_body(frame, {}, None, 0.0, 12, 14, None, blur=0.0))
    report.check('the wrappers refuse a frame past what their kernels count, ahead of any buffer of its size',
                 refused == (None, False, None, False), refused)


def test_round6_raster(report):
    """Round-6 raster and terminal fixes hold: stale keys, held rows, wrapper bounds, casts and `int` sizes."""
    from tools.cores import build, raster

    _check_plane_keys(report)
    if build.find_cc() is None or raster.ensure() is None:
        report.check('the raster cores are held to their buffers, casts and sizes', True, 'no C compiler')
        return
    _check_scan_holds(report)
    _check_wrapper_sizes(report)
    _check_casts(report)
    _check_wraps(report)
    _check_refusals(report)
