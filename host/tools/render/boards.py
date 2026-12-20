"""The coaxial 63100 board as built: its model beside the tree, laid where a sketch draws an inverter.

    tris = boards.placed(x0, x1, (y, z), back, turn)   # between x0 and x1 about (y, z); None with no model
    bearing = boards.band(slot)                       # where its heatsink lies round its face, rad
    far, near = boards.bus()                          # the bearings its bus's terminals span
    tris = boards.leads(x0, x1, (y, z), back, turn, band_r)    # the motor's phase leads, a lug each
    tris = boards.wired(x0, x1, (y, z), back, turn, entry, outlet, lid=lid)   # the bus's leads under the guard

The board's model is the electronics' own (`electronic_simulations/3d_models/Coaxial 63100.glb`, Draco-packed),
unpacked once to an OBJ under boards/ beside the tree (BESIDE folders up, as `bells` finds the motors'; else the folder
COAXIAL_BOARDS names) - each group its parts' colour (`rgb_r_g_b`), merged near a millimetre a cell -, in its finishes
as built (FINISHES). On its tall side its heatsink: a finned strip across its power stage, between its middle's hole
and its three phase terminals, trimmed inside the rim and round what stands taller than the parts it lies on
(`_sink`). The board is laid with its face across x, its middle on the drive's axis and its bare side - the side its
parts stand least tall on - toward `back`, the motor's back it stands on, turned about the axis as its sketch puts its
heatsink or its bus's terminals (`bus`: the DC bus's press-fit pair at its rim, its RS-485's connector beside
them); what holds it keeps LEAD_M round its rim for its leads.
"""
import functools
import glob
import math
import os

from coaxial.graphics.likeness import BESIDE
from machine.body import mechatronics
from tools.render import board_sink
from tools.render import knee_mount as km
from tools.render import mounting as m

#: The board's finishes as built where the electronics' export colours them otherwise: its soldermask near black (the
#: export's green) and its press-fit screw terminals tinned (the export's grey).
FINISHES: dict[tuple[int, ...], tuple[int, ...]] = {(0, 128, 0): (34, 36, 40), (178, 178, 178): (206, 208, 212)}
#: The environment's word for the board's folder.
FOLDER = 'COAXIAL_BOARDS'
#: The room round the board's rim its bus's leads take on their way to its terminals, m: what a cage or a cover
#: round it keeps.
LEAD_M = 0.003
#: The leads a board takes (`materials.toml` [leads]): a phase's, a bus's power lead's and a signal lead's outside, m.
PHASE_M, BUS_M, SIGNAL_M = (float(mechatronics.materials()['leads'][k][1]) for k in ('phase', 'bus', 'signal'))
#: A phase's lead's ink, dark; its lug - a tinned 90-degree copper tube lug for it on an M6 stud, the kind bought
#: by the bag (no sheet tells its sizes), drawn as a 4 mm2 lead's, the room it keeps a thinner lead's as well: its
#: tube's outside and bore round the lead's strands,
#: its palm that tube flat, twice its wall; its stud's hole; its barrel's length; its palm's width; how far its
#: barrel's axis stands off its hole's; its bend's inner radius, m. The lug's screw's head (ISO 7380-1 M6: across,
#: tall), m, bright. Where a phase's lead leaves the motor: how far along the band round it, and how deep into that band it
#: is drawn, m.
LEAD_INK = (54, 56, 62)
LUG = (0.0048, 0.0030, 0.0064)
BARREL_M, PALM_M, REACH_M, BEND_M = 0.008, 0.011, 0.013, 0.002
HEAD_M, STEEL, RUN_M, ROOT_M = (0.0105, 0.0033), (226, 230, 236), 0.008, 0.002
#: The bus's leads under the guard, their inks - positive, negative, the signal pair, the shield's lead - and a ring
#: lug's radius and thickness on a bus terminal, m.
BUS_INKS, EYE_M = ((150, 44, 40), (38, 38, 42), (118, 120, 128), (64, 124, 76)), (0.005, 0.001)

def found(root=None):
    """The board's OBJ: COAXIAL_BOARDS's, else under boards/ beside the repo `root` (the tree's unless told) or the
    checkout a worktree of it stands in, BESIDE folders up at the most; None with none."""
    from coaxial.graphics import wavefront
    said = os.environ.get(FOLDER)
    folders = [said] if said is not None else [os.path.join(b, 'boards') for b in wavefront.roots(root, BESIDE)]
    return next((got[0] for got in (sorted(glob.glob(os.path.join(f, '*63100*.obj'))) for f in folders) if got), None)


@functools.lru_cache(maxsize=None)
def _model():
    """(corners (n, 3), [(rgb, triangles)], its laminate's group, the laminate's top face): the board, its bare side at
    x 0, its thickness along x and its tall side toward +x, its middle on the x axis; None with no model."""
    import numpy as np
    from coaxial.graphics import wavefront
    path = found()
    if path is None:
        return None
    corners, groups, _at = wavefront.read(path)
    c = (corners - 0.5 * (corners.min(axis=0) + corners.max(axis=0)))[:, [2, 0, 1]]   # its face across x: a turn
    rgbs = [tuple(int(v) for v in next(n for n in names.split() + ['rgb_150_150_150'] if n.startswith('rgb_'))
                  .split('_')[1:4]) for names, _t in groups]
    area = [0.5 * np.linalg.norm(np.cross(c[t[:, 1]] - c[t[:, 0]], c[t[:, 2]] - c[t[:, 0]]), axis=1).sum()
            for _n, t in groups]
    lam = int(np.argmax(area))                           # the laminate: the most of the board's faces
    face = c[groups[lam][1].reshape(-1), 0]
    flip = c[:, 0].max() - face.max() < face.min() - c[:, 0].min()
    c[:, 0] = -c[:, 0] if flip else c[:, 0]
    c[:, 0] -= c[:, 0].min()
    shaded = [(FINISHES.get(rgb, rgb), t[:, ::-1] if flip else t) for rgb, (_n, t) in zip(rgbs, groups)]
    return c, shaded, lam, float(c[groups[lam][1].reshape(-1), 0].max())


def band(slot):
    """The bearing about the board's axis its heatsink's band lies at (`_sink`), rad from +y toward +z in its own
    frame; 0 with no model."""
    return _sink(slot)[1]


def _pieces(corners, tris):
    """[corners (k, 3)] of each connected piece of a group's triangles."""
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    used = np.unique(tris)
    at = np.searchsorted(used, tris)
    edges = np.r_[at[:, [0, 1]], at[:, [1, 2]], at[:, [2, 0]]]
    n, label = connected_components(coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])),
                                               shape=(len(used), len(used))), directed=False)
    return [corners[used[label == k]] for k in range(n)]


def _tinned(c, shaded):
    """(the board's three phase terminals' corners - the three alike of its tinned press-fit terminals -, the
    others', the widest first)."""
    import numpy as np
    pieces = [p for rgb, tris in shaded if rgb == FINISHES[(178, 178, 178)] for p in _pieces(c, tris)]
    area = np.array([np.ptp(p[:, 1]) * np.ptp(p[:, 2]) for p in pieces])
    alike = min(range(len(pieces)), key=lambda i: float(np.sort(np.abs(area - area[i]))[:3].sum()))
    order = np.argsort(np.abs(area - area[alike]))
    return [pieces[i] for i in order[:3]], sorted((pieces[i] for i in order[3:]), key=lambda q: -np.ptp(
        q[:, 1]) * np.ptp(q[:, 2]))


def _phases(c, shaded):
    """The board's three phase terminals' corners."""
    return _tinned(c, shaded)[0]


@functools.lru_cache(maxsize=None)
def bus():
    """(far, near): the bearings about the board's axis its bus's terminals span - the widest of its tinned
    press-fits that is no phase's, the DC bus's pair, its RS-485's connector beside them -, from their end away
    from its phases' terminals to the end toward them, where the board lies bare; rad from +y toward +z in its own
    frame; (0, 0) with no model."""
    import numpy as np
    model = _model()
    if model is None:
        return 0.0, 0.0
    phases, others = _tinned(model[0], model[1])
    pair = others[0]
    mid = math.atan2(float(pair[:, 2].mean()), float(pair[:, 1].mean()))
    off = (np.arctan2(pair[:, 2], pair[:, 1]) - mid + math.pi) % (2.0 * math.pi) - math.pi
    ends = (mid + float(off.min()), mid + float(off.max()))
    beside = np.vstack(phases).mean(axis=0)
    toward = (math.atan2(float(beside[2]), float(beside[1])) - mid + math.pi) % (2.0 * math.pi) - math.pi
    return ends if toward > 0.0 else ends[::-1]


@functools.lru_cache(maxsize=None)
def _sink(slot):
    """([(tri, colour)], its strip's bearing, rad): the heatsink in the board's own frame (`_model`), its fins up to
    `slot` m over the bare side (`board_sink.laid`); ([], 0) with no model."""
    model = _model()
    if model is None:
        return [], 0.0
    c, shaded, lam, _top = model
    parts = km.points([(c[t], 0) for i, (_rgb, tris) in enumerate(shaded) if i != lam for t in tris], board_sink.APART_M)
    return board_sink.laid(slot, model, _phases(c, shaded), parts)


def _middle(part):
    """A part's corners' (y, z) middle and their top (x), m."""
    return tuple(float(v) for v in (*(0.5 * (part[:, 1:].min(axis=0) + part[:, 1:].max(axis=0))), part[:, 0].max()))


def _shielded(tall, mid, step):
    """(the shield's terminal, the RS-485's two connectors) among the parts as `tall` as the DC bus's pair, its middle
    `mid` and half its `step`: the largest a pitch past an end of that pair, and the two alike nearest it."""
    import itertools
    import numpy as np

    def side(q):
        return np.ptp(q[:, 1:], axis=0)
    past = [q for q in tall if min(float(np.hypot(*(np.array(_middle(q)[:2]) - mid - k * 3.0 * step)))
                                   for k in (-1.0, 1.0)) < 2.0 * float(np.abs(step).max())]
    shield = max(past, key=lambda q: float(side(q).prod()))
    here = np.array(_middle(shield)[:2])
    twins = [(float(np.hypot(*(0.5 * (np.array(_middle(a)[:2]) + _middle(b)[:2]) - here))), _middle(a), _middle(b))
             for a, b in itertools.combinations([q for q in tall if q is not shield], 2)
             if abs(_middle(a)[2] - _middle(b)[2]) < 1e-4 and float(np.abs(side(a) - side(b)).min()) < 1e-4]
    return shield, list(min(twins)[1:]) if twins else []


@functools.lru_cache(maxsize=None)
def screws():
    """(its three phase terminals' middles and tops, its DC bus's pair's two terminals', its shield's terminal's -
    the largest part a terminal's pitch past that pair's end -, its RS-485's two connectors' - the two alike
    standing nearest that terminal, the chain in at one and out at the other): [(y, z, x)] each, m in the
    board's own frame - what a lid over it covers whole, what its leads run onto; four empty with no model."""
    import numpy as np
    model = _model()
    if model is None:
        return [], [], [], []
    c, shaded, _lam, laminate = model
    phases, others = _tinned(c, shaded)
    pair = others[0]
    lo, hi, top = pair[:, 1:].min(axis=0), pair[:, 1:].max(axis=0), float(pair[:, 0].max())
    step = np.where(hi - lo == (hi - lo).max(), 0.25 * (hi - lo), 0.0)      # its two, side by side its long way
    mid = 0.5 * (lo + hi)
    tall = [q for rgb, tris in shaded if rgb != FINISHES[(178, 178, 178)] for q in _pieces(c, tris)
            if q[:, 0].max() - laminate > 0.5 * (top - laminate)]
    shield, serial = _shielded(tall, mid, step)
    return ([_middle(q) for q in phases], [tuple(float(v) for v in (*(mid + k * step), top)) for k in (-1.0, 1.0)],
            [_middle(shield)], serial)


def _own(at):
    """Whether a board laid about `at` (y, z, and where told its radius, m) is the model's own: a board of another
    size has no model, and its sketch draws its disc."""
    lib = mechatronics.library()['inverters']['coaxial_63100']
    return _model() is not None and (len(at) < 3 or abs(at[2] - 0.5 * lib['disc_m']) < 1e-6)


def _laid(x0, x1, at, back, turn):
    """(the map from the board's own frame to where it lies - between x0 and x1 about `at`, its bare side at `back`,
    turned `turn` rad -, +1 where its tall side stands toward +x, else -1)."""
    import numpy as np
    way, cos, sin = (1.0 if back == x0 else -1.0), math.cos(turn), math.sin(turn)

    def laid(q):
        return np.stack([back + way * q[..., 0], cos * q[..., 1] - sin * q[..., 2] + at[0],
                         sin * q[..., 1] + cos * q[..., 2] + at[1]], -1)
    return laid, way


def _screw(x, at, r=0.5 * HEAD_M[0]):
    """A terminal's screw's head, `r` round, on what it holds at `x` about `at` (y, z): a Torx's, its socket dark."""
    import numpy as np
    low = np.array([x, at[0], at[1]])
    return (km.rod(low, low + (HEAD_M[1], 0.0, 0.0), r, STEEL) + m.prism(
        m.socket_outline('torx', 0.5 * r) + np.asarray(at[:2], float), x + HEAD_M[1], x + HEAD_M[1] + m.SKIN_M, LEAD_INK, axis=0))


def _lug(top, at, out, up=False):
    """([(tri, colour)], (x, off) where its lead goes into it): a 90-degree tube lug in the board's own frame, its
    palm flat on a terminal's top at `top` (x) about `at` (y, z) and out along `out` (y, z, a unit) - its L along
    that way -, its barrel turned down past the board's rim; turned over, `up`, where its lead leaves over the board.
    The mouth is `off` out from `at`."""
    import numpy as np
    outside, bore, _hole = LUG
    thick, r, tin = outside - bore, 0.5 * outside, FINISHES[(178, 178, 178)]
    at, out = np.asarray(at, float), np.asarray(out, float)
    across, way = np.array([-out[1], out[0]]), (1.0 if up else -1.0)
    bend = BEND_M + r                                    # the bend's radius to the tube's middle
    neck, mid = REACH_M - bend, top + 0.5 * thick        # where the palm ends in the bend; the palm's middle

    def put(x, off):
        return np.array([x, at[0] + off * out[0], at[1] + off * out[1]])
    nose = [(0.5 * PALM_M * math.cos(a), 0.5 * PALM_M * math.sin(a)) for a in np.linspace(0.5 * math.pi, 1.5 * math.pi, 9)]
    flat = np.array([at + u * out + v * across for u, v in nose + [(neck, -r), (neck, r)]])
    tris = m.prism(flat, top, top + thick, tin, axis=0)
    tris += _screw(top + thick, at)
    line = [put(mid + way * bend * (1.0 - math.cos(a)), neck + bend * math.sin(a))
            for a in np.linspace(0.0, 0.5 * math.pi, 7)]
    end = mid + way * (bend + BARREL_M)
    tris += km.wire(line + [put(end, REACH_M)], r, tin)
    return tris, (end, REACH_M)


def window(turn=0.0):
    """(mid, half), rad: the bearings about the board's axis its phases' lugs' barrels and leads take up past its
    rim, the board turned `turn` rad - what a guard's wall is left open over; None with no model."""
    phases = screws()[0]
    if not phases:
        return None
    turns = sorted(math.atan2(z, y) for y, z, _x in phases)
    wide = math.asin((0.5 * LUG[0] + LEAD_M) / (math.hypot(*phases[0][:2]) + REACH_M))
    return turn + 0.5 * (turns[0] + turns[-1]), 0.5 * (turns[-1] - turns[0]) + wide


def leads(x0, x1, at, back, turn=0.0, band_r=None):
    """[(tri, colour)]: the motor's three phase leads where the board lies as `placed` has it - each a lug on its
    phase's terminal, its L out along the board's radius there and its barrel down past the rim (`_lug`), its
    screw's head on it; its lead out of that barrel, over onto the band round the motor - `band_r` round outside,
    where told -, RUN_M along it and into the motor; [] with no model."""
    import numpy as np
    if not _own(at):
        return []
    laid, way = _laid(x0, x1, at, back, turn)
    tris = []
    for y, z, top in screws()[0]:
        off = math.hypot(y, z)
        out = np.array([y, z]) / off
        lug, (mouth, reach) = _lug(top, (y, z), out)
        on = off + reach if band_r is None else band_r + 0.5 * PHASE_M      # the lead's middle, lying on the band
        over = abs(on - off - reach)                                         # its way over to the band, at 45 degrees
        path = [(mouth + ROOT_M, off + reach), (mouth - ROOT_M, off + reach), (mouth - ROOT_M - over, on),
                (mouth - ROOT_M - over - RUN_M, on)]
        path += [(path[-1][0], band_r - ROOT_M)] if band_r is not None else []
        wire = km.wire([np.array([x, q * out[0], q * out[1]]) for x, q in path], 0.5 * PHASE_M, LEAD_INK)
        tris += [(laid(tri), colour) for tri, colour in lug + wire]
    return tris if way > 0 else [(tri[::-1], colour) for tri, colour in tris]


def _rounded(rim, a, b, x):
    """[(x, y, z)] along the circle `rim` round at the height `x` from the bearing `a` to `b`, the shorter way."""
    import numpy as np
    sweep = (b - a + math.pi) % (2.0 * math.pi) - math.pi
    return [(x, rim * math.cos(a + f * sweep), rim * math.sin(a + f * sweep))
            for f in np.linspace(0.0, 1.0, max(2, int(abs(sweep) / 0.1) + 1))]


def _bus_lead(run, k, ink, rim, *, start, door, drop, tee):
    """[(tri, colour)], the board's own frame: the `k`th of the bus's leads, its `run` ((y, z, top) where it comes on, where
    it goes on from, its width), in from the bearing `start` round the `rim` and on to the bearing `door`, up its `drop`
    through the lid - a `tee`'s both ways there -; at a screw, its lugs and that screw's head."""
    import numpy as np
    (y, z, top), (v, w, _top), width = run
    one, on, level = (y, z) == (v, w), top + EYE_M[1] + 0.5 * width, LEAD_M + k * 2.0 * SIGNAL_M
    come = (drop + _rounded(rim, door, math.atan2(z, y), on + width) if tee
            else _rounded(rim, start, math.atan2(z, y), level))
    come += [(on, come[-1][1], come[-1][2]), (on, y, z)]
    go = [(on + width, v, w)] + _rounded(rim, math.atan2(w, v), door, on + width) + drop[::-1]
    tris = []
    for path in ((come,) if tee and one else (come, go)):
        tris += km.wire([np.array(q) for q in path], 0.5 * width, ink)
    if one:
        thick = (1.0 if tee else 2.0) * EYE_M[1]
        tris += km.rod(np.array([top, y, z]), np.array([top + thick, y, z]), EYE_M[0] * width / BUS_M,
                        FINISHES[(178, 178, 178)])
        tris += _screw(top + thick, (y, z), 0.5 * HEAD_M[0] * width / BUS_M)
    return tris


def wired(x0, x1, at, back, turn, entry, outlet, *, lid, tee=False):
    """[(tri, colour)]: the bus's leads under the guard, the board lying as `placed` has it: its power pair, its
    signal pair and its shield's lead in at the bearing `entry` (rad, about the axis) - from the saddle's channel -,
    round the board's rim in the room its leads take (LEAD_M) and in onto the DC bus's two terminals and the
    shield's, a ring lug each, and into the RS-485's one connector; and on - from the same screws, the chain's two
    lugs under one Torx screw, and from the RS-485's other connector, no stub - over to `outlet` (y, z) and up
    through the guard there, `lid` (x in the board's frame) its face, round the rim again, over no screw. A `tee`'s -
    the board a branch off a T-cross on the trunk - all through that one place, the outlet (the wall at `entry`
    with none): the power pair and the shield's lead once, a lug a screw, the signal pair in and out again; []
    with no model."""
    import numpy as np
    model = _model()
    if model is None or not _own(at):
        return []
    laid, way = _laid(x0, x1, at, back, turn)
    _phases, pair, shield, serial = screws()
    rim = float(np.hypot(model[0][:, 1], model[0][:, 2]).max()) + 0.5 * LEAD_M
    cos, sin = math.cos(turn), math.sin(turn)
    hole = None if outlet is None else np.array([cos * (outlet[0] - at[0]) + sin * (outlet[1] - at[1]),
                                                 -sin * (outlet[0] - at[0]) + cos * (outlet[1] - at[1])])   # its frame
    start = entry - turn
    door = start if hole is None else math.atan2(hole[1], hole[0])           # where the chain goes on
    tris = []
    runs = [(p, p, BUS_M) for p in pair] + [(serial[0], serial[-1], 2.0 * SIGNAL_M), (shield[0], shield[0], SIGNAL_M)]
    for k, (run, ink) in enumerate(zip(runs, BUS_INKS)):
        over = run[0][2] + EYE_M[1] + 0.5 * run[2] + run[2]
        drop = [] if hole is None else [(lid, hole[0], hole[1]), (over, hole[0], hole[1])]
        tris += _bus_lead(run, k, ink, rim, start=start, door=door, drop=drop, tee=tee)
    tris = [(laid(tri), colour) for tri, colour in tris]
    return tris if way > 0 else [(tri[::-1], colour) for tri, colour in tris]


def placed(x0, x1, at, back, turn=0.0):
    """[(tri, colour)]: the board and its heatsink between x0 and x1 about `at` (y, z), its bare side at `back` (x0 or
    x1), turned `turn` rad about the axis (+y toward +z); None with no model, where the sketch draws its drum."""
    model = _model()
    if model is None or not _own(at):
        return None
    c, shaded, _lam, _top = model
    laid, way = _laid(x0, x1, at, back, turn)
    pts = laid(c)
    board = [(pts[t if way > 0 else t[::-1]], rgb) for rgb, triangles in shaded for t in triangles]
    return board + [(laid(tri if way > 0 else tri[::-1]), rgb) for tri, rgb in _sink(round(abs(x1 - x0), 6))[0]]
