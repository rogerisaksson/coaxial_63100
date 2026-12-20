"""G2 Euler-spiral clothoid corners, arc clearance fitting, and speed profiling."""
import math

from machine import libm
from machine.eyes import voxels
from machine.law import rhythm, se2
from machine.way import obstacles

#: Realized walking yaw rate (`stance_turn` share of `YAW_RATE`, rad/s), braking deceleration (m/s^2), and corner speeds (m/s).
TURN = se2.YAW_RATE * se2.STEER['stance_turn']
BRAKE = (se2.WALK_SPEED * se2.WALK_SPEED) / (2.0 * se2.STOP_M)
SLOWEST = rhythm.R['spin_still_m_s']
CORNER_SPEED = SLOWEST + rhythm.R['edge_m_s']
_CLOTHOID = obstacles.laws()['clothoid']
#: Maximum curvature rate (1/m^2) and continuous centripetal speed scaling flag.
DKAPPA, CENTRIPETAL_SCALING = float(_CLOTHOID['dkappa-max']), bool(_CLOTHOID['centripetal-velocity-scaling'])


def cell(x, z):
    return (int(math.floor((x - voxels.X_M[0]) / voxels.CELL_M)), int(math.floor((z - voxels.Z_M[0]) / voxels.CELL_M)))


def cell_free(cells, cell):
    return 0 <= cell[0] < cells.shape[0] and 0 <= cell[1] < cells.shape[1] and not cells[cell]


def aim(v):
    """m the robot's aim runs on ahead of it at `v` m/s: where pure pursuit on its arc at that
    speed (v / YAW_RATE round) runs a cell inside it, a cell at least - AIM_M at the robot's walk."""
    return math.sqrt(max(2.0 * voxels.CELL_M * v / se2.YAW_RATE - voxels.CELL_M * voxels.CELL_M,
                         voxels.CELL_M * voxels.CELL_M))


def clothoid(p, a, b, r, dkappa=DKAPPA):
    """(`[(x, z)]`, `[signed_kappa]`): symmetric G2 Euler-spiral--circle--Euler-spiral transition of peak
    radius `r` around corner `p` from incoming unit `a` to outgoing unit `b`, zero curvature at both tangents."""
    if not (r > 0.0 and math.isfinite(r)):
        return [(float(p[0]), float(p[1]))], [0.0]
    dh = libm.arctan2(b[0] * a[1] - b[1] * a[0], a[0] * b[0] + a[1] * b[1])
    alpha = 0.5 * abs(dh)
    if alpha < 1e-6 or alpha >= 0.5 * math.pi - 1e-6:
        return [(float(p[0]), float(p[1]))], [0.0]
    k0 = 1.0 / r
    lc = min(k0 / max(dkappa, 1e-6), r * alpha)
    th_c = 0.5 * k0 * lc
    lm = max(0.0, r * (alpha - th_c))
    total = 2.0 * (lc + lm)
    n = max(2, int(math.ceil(2.0 * total / voxels.CELL_M))) + 1
    ds = total / (n - 1)
    sgn_turn = math.copysign(1.0, dh)
    cross = a[0] * b[1] - a[1] * b[0]
    side = math.copysign(1.0, cross) if abs(cross) > 1e-12 else 1.0
    nx, nz = -side * a[1], side * a[0]

    def theta_at(s):
        if s <= lc:
            return 0.5 * k0 * s * s / max(lc, 1e-9)
        if s <= total - lc:
            return th_c + k0 * (s - lc)
        rem = max(0.0, total - s)
        return 2.0 * alpha - 0.5 * k0 * rem * rem / max(lc, 1e-9)

    us, vs, ks = [0.0], [0.0], []
    for i in range(n):
        si = ds * i
        edge_s = min(si, total - si)
        ks.append(sgn_turn * (k0 if lc <= 1e-9 or edge_s >= lc else k0 * edge_s / lc))
        if i + 1 < n:
            th_m = theta_at(si + 0.5 * ds)
            us.append(us[-1] + ds * libm.cos(th_m))
            vs.append(vs[-1] + ds * libm.sin(th_m))
    sin_2a = libm.sin(2.0 * alpha)
    tau = vs[-1] / sin_2a if sin_2a > 1e-6 else 0.5 * us[-1]
    t0x, t0z = float(p[0]) - tau * a[0], float(p[1]) - tau * a[1]
    pts = [(t0x + u * a[0] + v * nx, t0z + u * a[1] + v * nz) for u, v in zip(us, vs)]
    return pts, ks


def _arc(p, a, b, r):
    """[(x, z)] G2 clothoid-blended corner curve of peak radius `r` around `p` from `a` to `b`."""
    return clothoid(p, a, b, r)[0]


def line(a, b):
    """[(x, z)] from `a` to `b` a half cell apart, both ends."""
    n = max(1, int(math.ceil(2.0 * math.dist(a, b) / voxels.CELL_M)))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def _setback(p, a, b, r):
    """Tangent setback distance `tau` along `a` and `b` required by `clothoid(p, a, b, r)`."""
    if not (r > 0.0 and math.isfinite(r)):
        return math.inf
    dh = libm.arctan2(b[0] * a[1] - b[1] * a[0], a[0] * b[0] + a[1] * b[1])
    if 0.5 * abs(dh) >= 0.5 * math.pi - 1e-6:
        return math.inf
    pts = _arc(p, a, b, r)
    return math.hypot(pts[0][0] - float(p[0]), pts[0][1] - float(p[1]))


def widest(cells, p, a, b, lo, hi, cap_in=math.inf, *, cap_out=math.inf, stop=False):
    """The widest peak radius from `lo` to `hi` whose G2 clothoid curve round `p` lies in free `cells` and fits
    within incoming leg `cap_in` and outgoing leg `cap_out` (keeping braking distance before a `stop`), preferring
    a one-cell clearance buffer where `lo` fits one; 0 where none does."""
    def fits(r):
        if r <= 0.0:
            return False
        tau = _setback(p, a, b, r)
        v_arc = min(se2.WALK_SPEED, TURN * r)
        need_out = tau + (0.5 * (v_arc * v_arc - CORNER_SPEED * CORNER_SPEED) / BRAKE
                          if stop and v_arc > CORNER_SPEED else 0.0)
        return tau <= cap_in + 1e-6 and need_out <= cap_out + 1e-6

    def free(r):
        return fits(r) and all(cell_free(cells, cell(x, z)) for x, z in _arc(p, a, b, r))

    def padded(r):
        if not fits(r):
            return False
        for x, z in _arc(p, a, b, r):
            ci, cj = cell(x, z)
            if not all(cell_free(cells, (ci + di, cj + dj)) for di, dj in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))):
                return False
        return True

    if hi < lo:
        return hi if fits(hi) else 0.0
    check = padded if padded(lo) else free
    if check(hi):
        return hi
    if not check(lo):
        return 0.0
    lo_s, hi_s = lo, hi
    while hi_s - lo_s > 0.5 * voxels.CELL_M:
        mid = 0.5 * (lo_s + hi_s)
        if not (lo_s < mid < hi_s):
            break
        lo_s, hi_s = (mid, hi_s) if check(mid) else (lo_s, mid)
    return lo_s


def room(ell, tan, out, stop):
    """The robot's arc's widest radius its legs give a corner turning by 2 atan(`tan`): its leg in `ell`,
    its leg out `out` - to a `stop`, the robot's braking distance from the arc's own speed (`TURN * r`) kept
    before it."""
    cap = min(se2.WALK_SPEED / TURN, ell / tan)
    if not stop:
        return min(cap, out / tan)
    a = 0.5 * TURN * TURN / BRAKE
    rq = (2.0 * out) / (tan + math.sqrt(tan * tan + 4.0 * a * out))
    r_out = max(0.0, (out - se2.STOP_M) / tan) if TURN * rq > se2.WALK_SPEED else rq
    return min(cap, r_out)
