"""The robot's right eye's turn past its calibration's model, told look by look from its pictures.

    sq = squint.Squint()                            # what the robot knows of it: the robot's church's, nothing past it
    right_R = told_R @ sq.turn()                    # the robot's right eye's turn as it holds it now
    sq.told(laid, (a, b, disp, kept), (left_R, right_R, line), gz)   # a look's matches told on it

The robot's eyes' line is held to their build (`gimbal.place`): what a squint moves is its right eye's turn
off its left's, `w` in its own frame. A point matched in both of the robot's pictures lies on one plane with
the robot's eyes' line - its rays' triple product with it nought, (q x b) . (R p) -, a turn of the model by `d`
moving that by (R p) x (q x b) . d. Points a look: in the robot's left eye's laid picture the most textured of each
TILE (Shi-Tomasi's least eigenvalue), each matched in its right eye's laid picture about its stereo's
disparity REACH rows and SIDE columns either way by normalised correlation, placed within a pixel by a parabola each
way, read back on each eye's own picture (`Laid.at`) as its ray. Weighed against what the robot knew before the
look - a Kalman's step on a turn its pushrods play between looks -, robust (Huber's, HUBER times a misfit's spread),
STEPS of Gauss-Newton's a look. Pitch and roll misfit the robot's rows at once and are told (UPDATED); the squint's
across turn, the robot's vergence, shows only at the pictures' corners and is no state of the look's update: the
gimbals' model (`gimbal.eye`, the church's word and the pushrods' play) is the across turn's only source. Replayed
against the world's own rays in the lodge, the pictures told the across turn with sd 0.10-0.71 mrad, while the eyes'
line's tilt (the levers' church share) and the textured matches' rows erring together within a look moved the across
turn 0.1-0.25 mrad. Updated by them, the across turn laid each look's disparity -0.21 to +0.20 px off (98 % of the
looks' offsets, ranges 2-10 cm off at 2-3.5 m); held to the model, 0.026 px sd and the same for every look. No
reweighting of the matches, and no line's tilt told beside the across turn, left the across turn unbiased.
"""
import math

from machine import libm
from machine.eyes import epipolar, gimbal
from machine.eyes.ground import HUBER
from machine.eyes.stereo import H, W, WINDOW, boxed, grey, numpy_once, indices

#: A point a TILE x TILE of the robot's left eye's laid picture, px; matched REACH rows and SIDE columns either
#: way of its stereo's match (`stereo.CENSUS`' rows' half), its window the robot's stereo's
#: (`stereo.WINDOW`).
TILE, REACH, SIDE = 32, 3, 2
#: Gauss-Newton's steps a look.
STEPS = 3
#: The squint's axes a look's pictures tell, in its eye's frame: its pitch (x) and roll (z); its across turn (y) its
#: gimbals' model's alone.
UPDATED = (0, 2)
#: UPDATED as an array's index: its rows of a vector, its block of a 3 x 3 matrix (rows by columns).
_AX, _BLOCK = list(UPDATED), ([[a] for a in UPDATED], [list(UPDATED)])
#: The robot's pictures blurred by a normal SMOOTH px wide for their matches' places (`_smoothed`), px.
SMOOTH = 1.0
#: Bilinear interior margin past `1 px` and Gaussian consistency factor `1 / Phi^-1(3/4)` for MAD.
BORDER_PAD_PX, MAD_NORMAL_SCALE = 1.001, 1.4826


def _vee(R):
    """(3,) the rotation vector of `R` (the log on SO(3))."""
    np = numpy_once()
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    a = libm.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return 0.5 * v if a < 1e-8 else a / (2.0 * libm.sin(a)) * v


def _known():
    """((3, 3) what the robot's church told it of its right eye's turn off its left's, as a
    covariance in its frame - each axis its squint's CHURCH share, rad squared -, (3, 3) what the robot's pushrods'
    play moves of it past the robot's word on it when the robot's servos turn: each axis' play's CHURCH share)."""
    np = numpy_once()
    sq = {s: np.radians(np.abs(np.asarray(gimbal.SQUINT[s]))) * abs(gimbal.CHURCH[s]) for s in ('left', 'right')}
    # the robot's camera's x the pitch's axis (down), its y the across's: each gimbal's play the robot tells
    # (`gimbal.played`)
    play = {s: np.radians(np.asarray(gimbal.PLAY[s])) * abs(gimbal.CHURCH[s]) for s in ('left', 'right')}
    both = np.array([play['left'][1] + play['right'][1], play['left'][0] + play['right'][0], 0.0])
    return np.diag(libm.sq(sq['left'] + sq['right'])), np.diag(both * both)


def _rays(at, rows, cols):
    """(n, 3) unit: the rays in an eye's frame of the places `at` ((rows, columns) in fixed point, `Laid.at`) holds at
    the planes' (`rows`, `cols`), bilinear between its pixels."""
    np = numpy_once()
    v, u = (np.asarray(a, float) / float(1 << epipolar.BITS) for a in at)
    r0, c0 = np.clip(np.floor(rows).astype(np.int64), 0, H - 2), np.clip(np.floor(cols).astype(np.int64), 0, W - 2)
    fr, fc = rows - r0, cols - c0

    def at_(a):
        return ((1 - fr) * (1 - fc) * a[r0, c0] + (1 - fr) * fc * a[r0, c0 + 1] + fr * (1 - fc) * a[r0 + 1, c0]
                + fr * fc * a[r0 + 1, c0 + 1])
    d = np.stack([(at_(u) - W / 2.0) / epipolar.F, (H / 2.0 - at_(v)) / epipolar.F, -np.ones(len(rows))], axis=1)
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def _smoothed(g, xp=None):
    """`g` (H, W) blurred by a normal SMOOTH px wide each way, three of them its reach, edges held: a place read between
    a picture's pixels read on what its pixels hold - sharp, a bilinear reading of it drew rows to whole pixels -; on
    array module `xp` (numpy's without)."""
    np = numpy_once()
    xp = xp or np
    r = int(math.ceil(3.0 * SMOOTH))
    k = np.exp(-0.5 * libm.sq(np.arange(-r, r + 1) / SMOOTH))
    k = k / k.sum()
    p, rows, out = xp.pad(g, r, mode='edge'), xp.zeros((g.shape[0], g.shape[1] + 2 * r)), xp.zeros(g.shape)
    for i in range(2 * r + 1):
        rows += float(k[i]) * p[i:i + g.shape[0], :]
    for i in range(2 * r + 1):
        out += float(k[i]) * rows[:, i:i + g.shape[1]]
    return out


def matches(laid, a, b, disp, kept):
    """((n,) rows, (n,) columns of the robot's left eye's laid picture, (n,) rows, (n,) columns of its right's they
    matched, each within a pixel) of a look's laid pictures `a`, `b` (H, W, 3) matched at `disp` where `kept`: the
    pictures' blur and texture on `laid`'s array module (the card's where one answers), each tile's match on the
    CPU."""
    np, xp = numpy_once(), laid.xp
    gl, gr = (_smoothed(grey(x, xp).astype(float), xp) for x in (a, b))
    r0 = WINDOW // 2
    gx, gy = xp.zeros_like(gl), xp.zeros_like(gl)
    gx[:, 1:-1], gy[1:-1, :] = (gl[:, 2:] - gl[:, :-2]) / 2.0, (gl[2:, :] - gl[:-2, :]) / 2.0
    sxx, syy, sxy = (boxed(g, r0, xp) for g in (gx * gx, gy * gy, gx * gy))
    least = epipolar.host((sxx + syy) / 2.0 - xp.sqrt(libm.sq((sxx - syy) / 2.0) + sxy * sxy))
    gl, gr = epipolar.host(gl), epipolar.host(gr)
    rows, cols = indices(np)
    right = cols - np.rint(disp).astype(np.int64)
    room = (kept & laid.on[0] & (rows >= r0 + REACH + 1) & (rows < H - r0 - REACH - 2) & (right >= r0 + SIDE + 1)
            & (right < W - r0 - SIDE - 2) & (cols >= r0) & (cols < W - r0))
    tiled = np.where(room, least, -np.inf).reshape(H // TILE, TILE, W // TILE, TILE).transpose(0, 2, 1, 3)
    k = tiled.reshape(H // TILE, W // TILE, -1).argmax(axis=-1)
    tr, tc = np.indices(k.shape)
    pr, pc = (tr * TILE + k // TILE).ravel(), (tc * TILE + k % TILE).ravel()
    sel = room[pr, pc]
    pr, pc = pr[sel], pc[sel]
    rc, dy, dx = right[pr, pc], np.arange(-REACH, REACH + 1), np.arange(-SIDE, SIDE + 1)
    lw, best = _matched(gl, gr, pr, pc, rc)
    iy, ix = best // len(dx), best % len(dx)
    i = np.flatnonzero((iy > 0) & (iy < len(dy) - 1) & (ix > 0) & (ix < len(dx) - 1))
    y, x = (pr[i] + dy[iy[i]]).astype(float), (rc[i] + dx[ix[i]]).astype(float)
    y, x, held = _followed(gr, lw[i], y, x, _slopes(disp, kept, pr[i], pc[i], np.arange(-r0, r0 + 1)))
    return pr[i][held], pc[i][held], y[held], x[held]


def _matched(gl, gr, pr, pc, rc):
    """`_matched_twin` in C (`vision_squint.c`'s `vs_squint_ncc`), the twin where no C is."""
    from tools.cores import vision_squint
    got = vision_squint.matched(gl, gr, (pr, pc, rc), (WINDOW, REACH, SIDE))
    return _matched_twin(gl, gr, pr, pc, rc) if got is None else got


def _matched_twin(gl, gr, pr, pc, rc):
    """((n, WINDOW, WINDOW) the left picture `gl`'s windows about (`pr`, `pc`), each its mean off, (n,) each one's best
    place on the right picture `gr` about (`pr`, `rc`) among REACH rows and SIDE columns either way, rows before
    columns): the bit-exact oracle of `vision_squint.c`'s `vs_squint_ncc`."""
    np = numpy_once()
    o = np.arange(-(WINDOW // 2), WINDOW // 2 + 1)
    lw = gl[pr[:, None, None] + o[None, :, None], pc[:, None, None] + o[None, None, :]]
    lw = lw - lw.mean(axis=(1, 2), keepdims=True)
    dy, dx = np.arange(-REACH, REACH + 1), np.arange(-SIDE, SIDE + 1)
    yy = pr[:, None, None, None, None] + dy[None, :, None, None, None] + o[None, None, None, :, None]
    xx = rc[:, None, None, None, None] + dx[None, None, :, None, None] + o[None, None, None, None, :]
    # a row of tiles at a time, its windows in a core's caches: all of a look's at once were tens of MB a temporary
    step = W // TILE
    ncc = np.concatenate([_ncc(gr, lw[s:s + step], yy[s:s + step], xx[s:s + step]) for s in range(0, len(pr), step)]
                         or [np.zeros((0, len(dy), len(dx)))])
    return lw, ncc.reshape(len(pr), len(dy) * len(dx)).argmax(axis=1)


def _ncc(gr, lw, yy, xx):
    """(n, rows, columns) each left window `lw` (n, w, w, its mean off) matched on the robot's right picture
    `gr` at the windows `yy`, `xx` reach: their normalized cross-correlation."""
    rw = gr[yy, xx]
    rw = rw - rw.mean(axis=(3, 4), keepdims=True)
    return (rw * lw[:, None, None]).sum(axis=(3, 4)) / numpy_once().maximum(
        numpy_once().sqrt((rw * rw).sum(axis=(3, 4)) * (lw * lw).sum(axis=(1, 2))[:, None, None]), 1e-12)


def _slopes(disp, kept, rows, cols, o):
    """(n, 2) each window's disparities' slope a row and a column on, a plane through its kept matches about (`rows`,
    `cols`) (`o` the window's offsets): a wall aslant moves a window's right half sideways past its left's, 0.45 px
    over the robot's own, and a window followed whole read its squint across on it 0.3 of its turn."""
    np = numpy_once()
    r, c = rows[:, None, None] + o[None, :, None], cols[:, None, None] + o[None, None, :]
    k = kept[r, c].astype(float)
    d = np.where(kept[r, c], disp[r, c], 0.0)
    u = np.stack(np.broadcast_arrays(1.0, o[:, None] + 0.0, o[None, :] + 0.0), axis=-1)
    a = np.einsum('nij,ijp,ijq->npq', k, u, u)
    # whole numbers' determinant: a half or more where it is not none
    flat = np.abs(np.linalg.det(a)) >= 0.5
    b = np.einsum('nij,ijp,nij->np', k, u, d)
    plane = np.linalg.solve(np.where(flat[:, None, None], a, np.eye(3)), b[..., None])[..., 0]
    return np.where(flat[:, None], plane[:, 1:], 0.0)


def _followed(g, lw, y, x, slope):
    """`_followed_twin` in C (`vision_squint.c`'s `vs_squint_follow`), the twin where no C is."""
    from tools.cores import vision_squint
    got = vision_squint.followed(g, lw, (y, x), slope, (BORDER_PAD_PX, 1.0 / (1 << epipolar.BITS)))
    return _followed_twin(g, lw, y, x, slope) if got is None else got


def _followed_twin(g, lw, y, x, slope):
    """((n,) rows, (n,) columns, (n,) whether held) of windows `lw` (n, WINDOW, WINDOW, means apart) followed on picture
    `g` from (`y`, `x`) by Lucas-Kanade both ways - each step its window bilinear where it stands, laid along its
    matches' `slope` (n, 2), moved by its own fall against `lw` - till each moves a 2^BITS'th of a pixel or less, held
    within a pixel of where it began: a correlation's parabola placed 66 of 182 rows within a fifth of a pixel of a
    whole one, and the robot's squint read on them 0.2-0.7 of its turn. The bit-exact oracle of `vision_squint.c`'s
    `vs_squint_follow`: its stillness is told on the step's square, no libm's hypot in it."""
    np = numpy_once()
    h, w_img = g.shape
    still = 1.0 / (1 << epipolar.BITS)
    r0, (y0, x0) = WINDOW // 2, (y.copy(), x.copy())
    o = np.arange(-r0, r0 + 1)
    lean = -slope[:, 0, None, None] * o[None, :, None] + (1.0 - slope[:, 1, None, None]) * o[None, None, :]
    flat = np.zeros(len(y), dtype=bool)
    for _ in range(WINDOW):
        yy, xx = y[:, None, None] + o[None, :, None] + 0.0 * lean, x[:, None, None] + lean
        inside = ((yy >= 0.0) & (yy <= h - BORDER_PAD_PX) & (xx >= 0.0) & (xx <= w_img - BORDER_PAD_PX)).all(axis=(1, 2))
        iy = np.clip(np.floor(yy).astype(np.int64), 0, h - 2)
        ix = np.clip(np.floor(xx).astype(np.int64), 0, w_img - 2)
        fy, fx = yy - iy, xx - ix
        a, b, c, d = g[iy, ix], g[iy, ix + 1], g[iy + 1, ix], g[iy + 1, ix + 1]
        top, low = a + (b - a) * fx, c + (d - c) * fx
        w = top + (low - top) * fy
        gx, gy = (b - a) * (1.0 - fy) + (d - c) * fy, low - top
        e = lw - (w - w.mean(axis=(1, 2), keepdims=True))
        sxx, syy, sxy = (gx * gx).sum(axis=(1, 2)), (gy * gy).sum(axis=(1, 2)), (gx * gy).sum(axis=(1, 2))
        bx, by = (gx * e).sum(axis=(1, 2)), (gy * e).sum(axis=(1, 2))
        det = sxx * syy - sxy * sxy
        flat = (det > 0.0) & inside
        det = np.where(flat, det, 1.0)
        sx, sy = np.where(flat, (syy * bx - sxy * by) / det, 0.0), np.where(flat, (sxx * by - sxy * bx) / det, 0.0)
        y, x = np.clip(y + sy, y0 - 1.0, y0 + 1.0), np.clip(x + sx, x0 - 1.0, x0 + 1.0)
        if bool((sx * sx + sy * sy <= still * still).all()):
            break
    return y, x, flat & (np.abs(y - y0) < 1.0) & (np.abs(x - x0) < 1.0)


class Squint:

    """The robot's right eye's turn past its calibration's model of it, `w` (3,) rad in its own frame, and
    what the robot knows of it (`P`, its covariance): the robot's church's word at first (`_known`), told on look by
    look (`told`)."""

    def __init__(self):
        np = numpy_once()
        self.w, (self.cov, self.cov_moved), self.gz = np.zeros(3), _known(), None

    def turn(self):
        """(3, 3) the robot's right eye's turn past its calibration's model of it as the robot holds it
        now, in its own frame."""
        return epipolar.turn(-self.w)

    def told(self, laid, look, held, gz, start=None):
        """(the look's start, whether to lay it anew): the robot's squint told on by a `look`'s laid pictures matched at a
        disparity where kept (`epipolar.matched`'s four), its eyes `held` turned (left, right, the robot's
        right one's this squint's) and a line apart at its servos' gaze `gz`: what its matches' planes say
        (`matches`) weighed against what the robot knew before the look (`start`, (w, P): its pushrods' play
        `Q` past `P` where its servos moved since - held still, it plays not -, a look laid anew on its own
        word weighing its pictures once); laid anew where the step moved the robot's matches past their own misfits'
        spread - read on pictures laid off by a misfit, a match's rows came 13 % short of it. Nothing where a look
        tells fewer than three."""
        np, (left_R, right_R, line) = numpy_once(), held
        if start is None:
            moved, self.gz = self.gz is not None and tuple(gz) != self.gz, tuple(gz)
            start = self.w.copy(), self.cov + self.cov_moved * float(moved)
        lr, lc, rr, rc = matches(laid, *look)
        # the robot's eyes told it square to the bit - no squint, no play - its pictures tell
        # it nothing past it
        if len(lr) <= 3 or not bool((np.linalg.eigvalsh(start[1]) > 0.0).all()):
            return start, False
        p, q = _rays(laid.at[0], lr.astype(float), lc.astype(float)), _rays(laid.at[1], rr, rc)
        R = np.asarray(right_R, float).T @ np.asarray(left_R, float)
        bl = np.asarray(right_R, float).T @ np.asarray(line, float)
        v = np.cross(q, bl / np.linalg.norm(bl))
        rp = p @ R.T
        r, J = np.einsum('ij,ij->i', v, rp), np.cross(rp, v)[:, _AX]
        # the information on the told axes given the across turn as its model holds it: their block of the prior's
        prior = np.linalg.inv(start[1])[_BLOCK]
        off, d = _vee(epipolar.turn(self.w) @ epipolar.turn(-start[0]))[_AX], np.zeros(3)
        for _ in range(STEPS):
            e = r + J @ d[_AX]
            spread = MAD_NORMAL_SCALE * float(np.median(np.abs(e)))
            if spread <= 0.0:
                return start, False
            k = HUBER * spread
            wt = np.where(np.abs(e) > k, k / np.maximum(np.abs(e), 1e-300), 1.0) / (spread * spread)
            seen = (J * wt[:, None]).T @ J
            d[_AX] = d[_AX] + np.linalg.solve(prior + seen, -((J * wt[:, None]).T @ e + prior @ (off + d[_AX])))
        cov = self.cov.copy()
        cov[_AX, :], cov[:, _AX] = 0.0, 0.0
        cov[_BLOCK] = np.linalg.inv(prior + seen)
        self.w, self.cov = _vee(epipolar.turn(d) @ epipolar.turn(self.w)), cov
        return start, float(np.abs(d).max()) > spread
