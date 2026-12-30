"""The robot's work glove: knitted in one, a tube a finger, the thumb's and the hand's own.

    cut = cloth_glove.knitted()                           # a `cloth_cut.Cut`, the left hand's, its places the hand's own (`cloth_hand.placed`)

As a glove is knitted on its machine: each finger a tube closed over its end, the four run together at the webs into the hand's own tube, the thumb a tube
of its own set in a hole at that side, a cuff with a rolled hem. A knit of nylon and elastane under a thin nitrile, it gives where the tee and the jeans
do not (`cloth_world.SHORT`): knitted narrower than the hand (`SNUG`), it is drawn on, and lies on it smooth. The knit is told on a hand at rest, its fingers a
little shut (`RELAXED`), so a finger's back is longer than its face and bends without drawing the cloth. A knit is shaped on the machine and never lies flat: its threads
are as long as on the shape (`cloth_cut.Sewn.panel`). Unrolled as flat cloth a bent finger's tube turned its cells over, and tore.
"""
import math
from typing import Any

from coaxial.graphics import cloth_hand as hand
from coaxial.graphics.cloth_cut import Sewn, numpy
from machine.body import hand_form as form

#: The pieces: a finger's tube and its end, the hand's, the thumb's, the cuff's. What each weighs, kg/m2: the knit with its nitrile, the bare knit.
FINGER, END, HAND, THUMB, CUFF = 'finger', 'end', 'hand', 'thumb', 'cuff'
KG_M2 = {**dict.fromkeys((FINGER, END, HAND, THUMB), 0.42), CUFF: 0.30}
#: The hand it is knitted to: how far each finger's bones and the thumb's stand folded, deg, and how far back the thumb is swung.
RELAXED, SWUNG = {**dict.fromkeys(form.FINGERS, (20.0, 25.0, 15.0)), 'thumb': (12.0, 18.0)}, 40.0
#: How large it is knitted, a share of the hand it goes on: it is drawn out over that.
SNUG = 0.985
#: From one row of corners to the next, m.
PITCH_M = 0.0098
#: Where between the fingers the web lies, past the knuckles' axle, m; how far the cuff goes up the forearm off the wrist's middle.
WEB_M, CUFF_TO_M = 0.0145, 0.056
#: How far off the hand it is laid, m: about a finger, about the thumb, past a tip; how round a ring's corners are, a share of its half breadth.
OFF_M, THUMB_OFF_M, PAST_M, CORNERED = 0.0005, 0.0003, 0.0010, 0.90
#: A digit's end: how far short of it its rings lie, m, and how wide each is, a share of the bone's: as a tip is round (`cloth_hand.TIP_R_M`).
ENDED = ((0.0085, 1.0), (0.0038, 0.98), (0.0004, 0.66))
#: Half a row of the hand's, from the middle of its face to its back's, in corners, both ends with it; how many of a row lie ahead, how many places a row's shell is told by.
HALF, AHEAD, STEPS = 11, 9, 12
#: How much longer than a tape round the hand a row is laid, m; the cuff's round at its hem.
EASE_M, CUFF_ROUND_M = 0.004, 0.165
#: How near a row the hand is told round, m, and in how many ways.
WITHIN_M, TOLD = 0.005, 144
#: How square a ring about the thumb is: a round one 1, a box 0.
SQUARED = 0.55
#: The hole of the thumb: its columns of the hand's twenty from the little finger's side ahead, and its rows, from and to off the wrist's middle, m.
HOLE, HOLE_M = (6, 8), (-0.060, 0.002)
#: Which column of the piece that is open across the hole runs down the middle of the hand's back.
BEHIND = 6
#: The thumb's rows off its middle joint, m along its metacarpal to the root; how many of them lie between the hole and the first; how far past
#: that joint the next lies.
BASE_M, FLARED, PAST_JOINT_M = (0.036, 0.024, 0.012, 0.0), 1, 0.008


def _rows(first, last):
    """Places from `first` to `last`, m, no further apart than PITCH_M or so."""
    np = numpy()
    return np.linspace(first, last, 1 + max(1, int(round(abs(last - first) / PITCH_M))))


def _flat(grid):
    """(rows, columns, 2): where the corners of a piece laid as `grid` (rows, columns, 3) are told to lie on it, for what is drawn on it: its columns as far apart
    as they are in the mean, its rows too."""
    np = numpy()
    wide, long = (np.linalg.norm(np.diff(grid, axis=axis), axis=2).mean(axis=1 - axis) for axis in (1, 0))
    x, y = (np.concatenate([[0.0], np.cumsum(each)]) for each in (wide, long))
    return np.stack(np.meshgrid(x - 0.5 * x[-1], y), 2)


class Glove:

    """The glove as it is knitted: its `sheet` (`cloth_cut.Sewn`), the hand it is knitted to `placed`."""

    def __init__(self):
        self.sheet, self.placed, self.shells = Sewn(), hand.placed(RELAXED, SWUNG), hand.shells()

    def set_down(self, places):
        """The numbers of corners laid at `places` (n, 3)."""
        return [self.sheet.corner(place) for place in places]

    def knit(self, name, numbers, seg, inside=None):
        """The piece `name` of the corners `numbers` (rows, columns), knitted as they lie; the cells over a row dress `seg`, a segment a row where it is a list. A tube
        faces away from its rows' middles, another piece from the place `inside`."""
        np, numbers = numpy(), _numbered(numbers)
        grid = np.array(self.sheet.corners, float)[numbers]
        cells = 0.25 * (grid[:-1, :-1] + grid[1:, :-1] + grid[:-1, 1:] + grid[1:, 1:])
        ways = np.cross(grid[:-1, 1:] - grid[:-1, :-1], grid[1:, :-1] - grid[:-1, :-1])
        middle = 0.5 * (grid[:-1].mean(axis=1, keepdims=True) + grid[1:].mean(axis=1, keepdims=True)) if inside is None else inside
        out = 1 if float(np.sum(ways * (cells - middle))) > 0.0 else -1
        self.sheet.panel(name, numbers.tolist(), _flat(grid), (lambda row: seg[row]) if isinstance(seg, list) else (lambda _row: seg), out, SNUG * grid)

    def round_bone(self, seg, along, places):
        """Corners laid in the frame of the segment `seg`, `along` it: `places` [(across, out)]."""
        np, (turn, spot) = numpy(), self.placed[seg]
        return self.set_down(np.array([(x, along, z) for x, z in places]) @ turn.T + spot)


def _numbered(numbers):
    """Corners' numbers as an array."""
    return numpy().array([list(row) for row in numbers])


def _outline(points, height, ease):
    """(n, 2): a line round the hull of the `points` near `height`, `ease` m longer than a tape there, close corners, from ahead round by the thumb's side."""
    from scipy.spatial import ConvexHull
    np = numpy()
    near = points[np.abs(points[:, 1] - height) < WITHIN_M][:, [0, 2]]
    hull = near[ConvexHull(near).vertices]
    ways = np.array([(math.sin(a), math.cos(a)) for a in np.arange(TOLD) * 2.0 * math.pi / TOLD])
    far, off = (hull @ ways.T).max(axis=0), ease / (2.0 * math.pi)
    slope = (np.roll(far, -1) - np.roll(far, 1)) * TOLD / (4.0 * math.pi)
    return ways * (far + off)[:, None] + np.stack([ways[:, 1], -ways[:, 0]], 1) * slope[:, None]


def _between(line, first, last, count):
    """`count` places evenly along the `line` (n, 2) from its corner `first` on to `last`, both with them."""
    np = numpy()
    own = line[np.arange(first, last + 1 if last > first else last + 1 + len(line)) % len(line)]
    along = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(own, axis=0), axis=1))])
    return np.stack([np.interp(np.linspace(0.0, along[-1], count), along, own[:, k]) for k in (0, 1)], 1)


def _hand(glove):
    """[the hand's rows from the webs to the cuff's hem], a ring of twenty each: nine ahead from the little finger's side to the thumb's, one at the side, nine
    behind and back, one: laid round the hand, the thumb's half by itself: the drive of its root stands out on that side."""
    np = numpy()
    points = np.vstack([_surface(shell) @ glove.placed[seg][0].T + glove.placed[seg][1]
                        for seg in (*hand.FIXED, *(hand.bone(digit, 1) for digit in form.FINGERS)) for shell in glove.shells[seg]])
    out, end = [], form.HEEL_M - form.WRIST_M
    for y in _rows(-form.WRIST_M - WEB_M, CUFF_TO_M):
        close = _outline(points, y, 0.0)
        tape = float(np.linalg.norm(np.diff(np.vstack([close, close[:1]]), axis=0), axis=1).sum())
        line = _outline(points, y, EASE_M if y < end else max(CUFF_ROUND_M - tape, EASE_M))
        # Ahead and behind the middle of the hand: the two halves each their own ten.
        front, back = (int(np.argmin(np.abs(line[:, 0]) + 1.0 * (sign * line[:, 1] < 0.0))) for sign in (1.0, -1.0))
        halves = _between(line, front, back, HALF), _between(line, back, front, HALF)
        ring = np.roll(np.concatenate([halves[0][:-1], halves[1][:-1]]), AHEAD // 2, axis=0)   # from ahead by the thumb's side round, the nine ahead first
        out.append(glove.set_down([(x, y, z) for x, z in ring]))
    return out


def _surface(shell):
    """Points on a shell's faces, near each other."""
    from scipy.spatial import ConvexHull
    np = numpy()
    faces = shell[ConvexHull(shell).simplices]
    grid = np.array([(i, j, STEPS - i - j) for i in range(STEPS + 1) for j in range(STEPS + 1 - i)]) / STEPS
    return np.einsum('gk,tkx->gtx', grid, faces).reshape(-1, 3)


def _box(half, ahead, behind):
    """[(across, out)] of a finger's ring of eight, from its little finger's side ahead round by the thumb's side to it again."""
    a, mid = CORNERED * half, 0.5 * (ahead - behind)
    f, b = mid + CORNERED * (ahead - mid), mid - CORNERED * (behind + mid)
    return [(-a, f), (0.0, ahead), (a, f), (half, mid), (a, b), (0.0, -behind), (-a, b), (-half, mid)]


def _along(digit, first):
    """[(segment, its pad's face and its back there, m, how far along it, how wide a ring is there, a share)] of a digit's rows past `first`, m from its hub, to
    its end."""
    out, base, bones = [], 0.0, hand.bones(digit)
    whole = sum(long for _seg, _joint, long, _pad in bones)
    told = [(at, 1.0) for at in _rows(first, whole - ENDED[0][0])[1:-1]] + [(whole - short, wide) for short, wide in ENDED]
    for at, wide in told:
        base = 0.0
        for seg, joint, long, pad in bones:
            if at <= base + long or joint == 'last':
                root, end = hand.BACKS_M[joint]
                out.append((seg, (pad[2], root + min(1.0, (at - base) / long) * (end - root)), at - base, wide))
                break
            base += long
    return out


def _finger(glove, digit, ring):
    """A finger's tube from its `ring` of eight at the web to its end."""
    rows, segs = [ring], [hand.bone(digit, 1)]
    for seg, (ahead, behind), at, wide in _along(digit, WEB_M):
        rows.append(glove.round_bone(seg, -at, _box((form.PAD_HALF_M + OFF_M) * wide, (ahead + OFF_M) * wide, (behind + OFF_M) * wide)))
        segs.append(seg)
    glove.sheet.hoops += list(zip(rows[1:], segs[1:]))
    glove.knit(FINGER, [[row[k % 8] for k in range(7, 16)] for row in rows], segs[:-1])
    _end(glove, digit, rows[-1])


def _end(glove, digit, ring):
    """What closes a digit: a small square whose rim is its last `ring`, from one corner of its box round, its middle over the bone's end."""
    np, seg, side = numpy(), hand.bone(digit, 3), len(ring) // 4
    turn, spot = glove.placed[seg]
    rim = [(0, k) for k in range(side)] + [(k, side) for k in range(side)] + [(side, side - k) for k in range(side)] + [(side - k, 0) for k in range(side)]
    at = {place: np.array(glove.sheet.corners[corner]) for place, corner in zip(rim, ring)}
    grid = np.zeros((side + 1, side + 1), int)
    for place, corner in zip(rim, ring):
        grid[place] = corner
    end = spot - (hand.bones(digit)[-1][2] + PAST_M) * turn[:, 1]
    for i, j in np.ndindex(side - 1, side - 1):
        u, v = (i + 1) / side, (j + 1) / side
        flat = (1.0 - u) * at[0, j + 1] + u * at[side, j + 1] + (1.0 - v) * at[i + 1, 0] + v * at[i + 1, side]
        flat = flat - (1.0 - u) * (1.0 - v) * at[0, 0] - (1.0 - u) * v * at[0, side] - u * (1.0 - v) * at[side, 0] - u * v * at[side, side]
        grid[i + 1, j + 1] = glove.set_down([flat - ((flat - end) @ turn[:, 1]) * turn[:, 1]])[0]
    glove.knit(END, grid, seg, spot)


def _thumb_rings(count):
    """[(segment, how far along it, its ring's `count` places about it)] of the thumb's rows, from its metacarpal's root to its end."""
    wide = (hand.BOXED_M[0] - THUMB_OFF_M, hand.BOXED_M[1] + THUMB_OFF_M)
    out = [(hand.METACARPAL, at, _oval(count, wide, hand.FACE_M + THUMB_OFF_M, hand.BACK_AT_M + THUMB_OFF_M)) for at in BASE_M]
    for seg, (ahead, behind), at, share in _along('thumb', PAST_JOINT_M):
        half = (form.PAD_HALF_M + THUMB_OFF_M) * share
        out.append((seg, -at, _oval(count, (-half, half), (ahead + THUMB_OFF_M) * share, (behind + THUMB_OFF_M) * share)))
    return out


def _matched(start, first):
    """[which of the ring `first` each of `start` goes to], both (n, 3): the nearest, the same way round."""
    np, count = numpy(), len(start)
    ways = [[(way * k + shift) % count for k in range(count)] for way in (1, -1) for shift in range(count)]
    return ways[int(np.argmin([np.linalg.norm(start - first[order], axis=1).sum() for order in ways]))]


def _thumb(glove, loop):
    """The thumb's tube from the corners `loop` of its hole, sixteen, to its end."""
    np = numpy()
    turn, spot = glove.placed[hand.METACARPAL]
    start, count = (np.array([glove.sheet.corners[corner] for corner in loop]) - spot) @ turn, len(loop)
    rings = _thumb_rings(count)
    first = np.array([(x, rings[0][1], z) for x, z in rings[0][2]])
    order = _matched(start, first)
    rows, segs = [list(loop)], []
    for k in range(1, FLARED + 1):
        share = k / (FLARED + 1.0)
        rows.append(glove.set_down(((1.0 - share) * start + share * first[order]) @ turn.T + spot))
        segs.append(hand.METACARPAL)
    for seg, at, ring in rings:
        rows.append(glove.round_bone(seg, at, ring[order]))
        segs.append(seg)
    glove.sheet.hoops += list(zip(rows[1:], segs))
    line = [(order.index(count // 2) + k) % count for k in range(count + 1)]
    glove.knit(THUMB, [[row[k] for k in line] for row in rows], segs)
    corner = order.index(count // 8)                                                   # known(shape: a box's corner lies an eighth of the way round from its side)
    way = 1 if order[(corner + 1) % count] == (order[corner] + 1) % count else -1
    _end(glove, 'thumb', [rows[-1][(corner + way * k) % count] for k in range(count)])


def _oval(count, wide, ahead, behind):
    """(count, 2): places evenly round a bone from wide[0] to wide[1] across, round-cornered, the first at its one side: (across, out)."""
    np = numpy()
    turn = math.pi - 2.0 * math.pi * np.arange(TOLD) / TOLD
    sides = [np.sign(way) * np.abs(way) ** SQUARED for way in (np.cos(turn), np.sin(turn))]
    line = np.stack([0.5 * sum(wide) + 0.5 * (wide[1] - wide[0]) * sides[0], 0.5 * (ahead - behind) + 0.5 * (ahead + behind) * sides[1]], 1)
    return _between(line, 0, TOLD, count + 1)[:-1]


def _fingers(glove, web):
    """The four fingers' tubes from the hand's first row, `web`: two corners of its face and of its back each, and the webs' middles between."""
    np = numpy()
    ahead, behind = web[:AHEAD], web[2 * AHEAD:AHEAD:-1]
    middles = glove.set_down([0.5 * (np.array(glove.sheet.corners[ahead[k]]) + glove.sheet.corners[behind[k]]) for k in (2, 4, 6)])
    sides = [web[-1], *middles, web[AHEAD]]
    for k, digit in enumerate(form.FINGERS):
        a = 2 * k
        _finger(glove, digit, [ahead[a], ahead[a + 1], ahead[a + 2], sides[k + 1], behind[a + 2], behind[a + 1], behind[a], sides[k]])


def _held_round(rings, heights, low, high, end):
    """[(a row's corners, the segment it goes round)] of the hand's `rings`: between the rows `low` and `high` there is no cloth across the thumb's hole, and
    no corner of it."""
    left, right = HOLE
    return [([corner for k, corner in enumerate(ring) if not (low < row < high and left < k < right)], hand.WRIST if heights[row] > end else hand.PALM)
            for row, ring in enumerate(rings)]


def knitted():
    """The glove, a `Cut`, its cuff's hem held by the forearm."""
    own, end_m = Glove(), form.HEEL_M - form.WRIST_M
    rings = _hand(own)
    heights, count = [own.sheet.corners[ring[0]][1] for ring in rings], len(rings[0])
    end = next(k for k, y in enumerate(heights) if y >= end_m)
    _fingers(own, rings[0])
    # The hole's rows of the hand's: from there to there the tube is open across it. Elsewhere a tube is slit up the middle of its face.
    low, high = (min(range(len(heights)), key=lambda k, at=at: abs(heights[k] - at)) for at in HOLE_M)
    left, right = HOLE
    whole, across = range(AHEAD // 2, AHEAD // 2 + count + 1), range(right, left + count + 1)
    for name, first, last, cells, seg in ((HAND, 0, low, whole, hand.PALM), (HAND, low, high, across, hand.PALM), (HAND, high, end, whole, hand.PALM), (CUFF, end, len(rings) - 1, whole, hand.WRIST)):
        own.knit(name, [[rings[row][k % count] for k in cells] for row in range(first, last + 1)], seg)
    loop: list[Any] = [rings[row][left] for row in range(low, high)] + [rings[high][k] for k in range(left, right)]
    loop += [rings[row][right] for row in range(high, low, -1)] + [rings[low][k] for k in range(right, left, -1)]
    _thumb(own, loop)
    own.sheet.hoops += _held_round(rings, heights, low, high, end_m)
    return own.sheet.cut_out('glove', rings[-1], hand.WRIST)
