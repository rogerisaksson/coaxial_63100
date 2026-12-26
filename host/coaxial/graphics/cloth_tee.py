"""The robot's tee: a front, a back and two sleeves with a cap, drafted flat and sewn.

    cut = cloth_tee.tee(built, shells)                    # `cloth_shells.Built`, `cloth_shells.shells`: a `cloth_cut.Cut`

As wide as the chest is round and an ease; a front longer than its back over the armpits by what the chest is deeper than the
back, up its face and in over its edge to the shoulders' seam. A sleeve is as wide at the armhole as its cap lets it be, and its
two edges are one seam under the arm; the neck is held in a round as long as the neckline is cut.
"""
import collections
import math

from coaxial.graphics.cloth_cut import PITCH_M, Sewn, about, girth, numpy, support
from coaxial.graphics.cloth_shells import worn_over

#: The tee, m: its ease round the chest; its hem; the armpit under the shoulder's joint; half its neck's width, and how much
#: lower than the shoulders' seam the neck is cut ahead and behind; that seam's fall from the neck to its end; how far in the
#: armhole is hollowed.
CHEST_EASE_M, TEE_HEM_M, PIT_M = 0.110, -0.055, 0.135
NECK_M, DROP_M, FALL_M, HOLLOW_ARM_M = 0.095, (0.100, 0.025), 0.035, 0.022
#: A sleeve, m: its cap's height, how far it is from the shoulder to its end, how wide it is there and at the armhole; how
#: far out from its hang the arm was as it was sewn in, deg.
CAP_M, SLEEVE_M, CUFF_M, SLEEVE_DEG = 0.080, 0.168, 0.370, 60.0
#: A cap's curve is so much longer than the straight way from its top to its end.
CAP_CURVED = 1.05
#: How a sleeve is laid as it is sewn in, m: its radius at its middle and at its end, and how far out its middle stands.
LAID_M = (0.082, 0.059, 0.010)
#: How far over the chest's top the shoulders' seam lies, m; how far under it the chest is measured, each so many m; the share of
#: the armhole's height its hollow is whole at; how far apart the rows over the armpit lie, pitches.
OVER_M, CHEST_TO_M, CHEST_EACH_M, HOLLOWED, YOKE = 0.018, 0.06, 0.02, 0.4, 1.15
#: Where the neck's round is laid about the neck's joint, m: over it, how much lower ahead, and behind it.
COLLAR_UP_M, COLLAR_FALL_M, COLLAR_BACK_M = 0.012, 0.026, 0.012

#: A tee as drafted: a panel's half width, its rows (under the armpit, over it) and columns, the armpit's height and the
#: shoulders' seam's in the world, and the front and the back on the flat cloth.
Draft = collections.namedtuple('Draft', 'wide rows columns pit top flats')


def _tee_flat(wide, rows, columns, high, drop):
    """(rows, columns + 1, 2): a tee's panel, its right to its left: straight up its sides to the armpit, `rows` (under, over) it,
    in along the armhole, and to the shoulders' seam `high` over the armpit at the neck, which falls `drop` lower."""
    np = numpy()
    across = np.linspace(-1.0, 1.0, columns + 1)
    out = []
    for up in np.linspace(TEE_HEM_M, 0.0, rows[0] + 1):
        out.append(np.stack([wide * across, np.full(columns + 1, up)], 1))
    # The seam's height over each column: level with the neck's, falling to the shoulder's end; the neck's curve within it.
    tip = wide - HOLLOW_ARM_M
    x = tip * across
    top = high - FALL_M * np.clip((np.abs(x) - NECK_M) / (tip - NECK_M), 0.0, 1.0)
    top = top - drop * np.sqrt(np.clip(1.0 - (x / (NECK_M + 0.001)) ** 2, 0.0, 1.0))
    for share in np.linspace(0.0, 1.0, rows[1] + 1)[1:]:
        hollow = wide - HOLLOW_ARM_M * min(1.0, share / HOLLOWED) ** 0.5
        out.append(np.stack([hollow * across, share * top], 1))
    return np.array(out)


def _drafted(built, chest):
    """The tee's `Draft` for the robot `built`, its `chest` told by points."""
    np = numpy()
    pit, top = float(built.placed['left_upper_arm'][1][1]) - PIT_M, float(chest[:, 1].max()) + OVER_M
    wide = 0.25 * (max(girth(chest, height) for height in np.arange(pit, top - CHEST_TO_M, CHEST_EACH_M)) + CHEST_EASE_M)
    # How far the chest stands out ahead and behind.
    deep = chest[chest[:, 1] > pit][:, 2]
    ahead, behind = float(deep.max(initial=0.0)), float(-deep.min(initial=0.0))
    columns = 2 * int(round(wide / PITCH_M))
    rows = (int(round((pit - TEE_HEM_M) / PITCH_M)), int(round((top - pit + 0.5 * (ahead + behind)) / PITCH_M / YOKE)))
    # Up the chest's face and in over its edge to the shoulders' seam: that much longer ahead, where the chest is deeper.
    flats = [_tee_flat(wide, rows, columns, top - pit + out, drop) for out, drop in ((ahead, DROP_M[0]), (behind, DROP_M[1]))]
    for flat in flats:
        flat[:rows[0] + 1, :, 1] = np.linspace(TEE_HEM_M, pit, rows[0] + 1)[:, None] - pit
    return Draft(wide, rows, columns, pit, top, flats)


def _rounds(sheet, trunk, draft, waist):
    """[the front's rows, the back's] from the hem to the armpit, corners of `sheet` laid about the `trunk`: the two panels' sides are
    one seam each. A row is the torso's over its joint, `waist`, else the pelvis's."""
    np = numpy()
    grids, across = [[], []], draft.wide * np.linspace(1.0, -1.0, draft.columns + 1)
    for up in draft.flats[0][:draft.rows[0] + 1, 0, 1]:
        height = draft.pit + float(up)
        numbers = [[sheet.corner((x, height, z)) for x, z in about(support(trunk, height), 4.0 * draft.wide, side * across, way, 1)]
                   for side, way in ((1.0, 0.5 * math.pi), (-1.0, 1.5 * math.pi))]
        numbers[1][0], numbers[1][-1] = numbers[0][0], numbers[0][-1]
        for grid, row in zip(grids, numbers):
            grid.append(row)
        sheet.hoops.append((numbers[0] + numbers[1][-2:0:-1], 'torso' if height > waist else 'pelvis'))
    return grids


def _yoke(sheet, grids, draft, neck, collar):
    """The rows of `grids` over the armpit, up over the chest's edge to the shoulders' seam, one for the two panels, and the `neck`."""
    np = numpy()
    start = [np.array([sheet.corners[corner] for corner in grid[-1]]) for grid in grids]
    ends = _tops(neck, draft.top, draft.wide, draft.columns, draft.flats)
    for row in range(1, draft.rows[1] + 1):
        for panel, sign in ((0, 1.0), (1, -1.0)):
            sewn = grids[0][-1] if panel and row == draft.rows[1] else None
            grids[panel].append(_over(sheet, start[panel], ends[panel], row / draft.rows[1], sign, collar, sewn))


def tee(built, shells):
    """The robot's tee, a `Cut`: a front and a back sewn at the sides and the shoulders, a sleeve in each armhole, the neck held."""
    np = numpy()
    draft, sheet = _drafted(built, worn_over(built, shells, 'torso')), Sewn()
    collar, under = _collar(draft.wide, draft.columns), draft.rows[0]
    grids = _rounds(sheet, worn_over(built, shells, 'torso', 'pelvis'), draft, built.placed['torso'][1][1])
    _yoke(sheet, grids, draft, built.placed['neck'][1], collar)
    for name, grid, flat, out in zip(('front', 'back'), grids, draft.flats, (1, -1)):
        sheet.panel(name, grid, flat, lambda _row: 'torso', out)
    for side, column in (('left', -1), ('right', 0)):
        edges = [[row[column] for row in grid[under:]] for grid in grids]
        lengths = [float(np.linalg.norm(np.diff(flat[under:, column], axis=0), axis=1).sum()) for flat in draft.flats]
        _sleeve(sheet, built, side, edges[0] + edges[1][-2::-1], sum(lengths))
    return sheet.cut_out('tee', [grid[-1][k] for grid in grids for k in collar], 'torso', SLEEVE_DEG)


def _across(wide, columns):
    """Where a tee's columns stand along its top, from its right to its left, m from its middle."""
    return (wide - HOLLOW_ARM_M) * numpy().linspace(-1.0, 1.0, columns + 1)


def _collar(wide, columns):
    """The tee's columns that end at its neck, from its right to its left; the outer two on the shoulders' seams."""
    return [k for k, x in enumerate(_across(wide, columns)) if abs(x) <= NECK_M + 0.25 * PITCH_M]


def _tops(neck, top, wide, columns, flats):
    """[(columns + 1, 3)] of a tee's front and back: where each column ends as it is laid - round the neck, as far round as the
    collar is long, or on the shoulders' seam from there out."""
    np = numpy()
    x, collar = _across(wide, columns), _collar(wide, columns)
    first, last = collar[0], collar[-1]
    along = [np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(flat[-1, first:last + 1], axis=0), axis=1))]) for flat in flats]
    whole = along[0][-1] + along[1][-1]
    radius, out = whole / (2.0 * math.pi), []
    # The front's half of the round is the front's length of it: its seams stand that much behind the neck's middle.
    middle = math.pi * along[0][-1] / whole
    for sign, length in ((1.0, along[0]), (-1.0, along[1])):
        half = middle if sign > 0.0 else math.pi - middle
        turn = half * (2.0 * length / length[-1] - 1.0)
        ends = np.empty((columns + 1, 3))
        fall = (COLLAR_FALL_M if sign > 0.0 else 0.0) * np.cos(turn).clip(0.0)
        ends[first:last + 1] = np.stack([radius * np.sin(turn), neck[1] + COLLAR_UP_M - fall,
                                         neck[2] - COLLAR_BACK_M + sign * radius * np.cos(turn)], 1)
        for side, seam in ((slice(0, first), first), (slice(last + 1, None), last)):
            share = ((np.abs(x[side]) - abs(x[seam])) / (np.abs(x).max() - abs(x[seam])))[:, None]
            tip = np.array([np.sign(x[seam]) * np.abs(x).max(), top, neck[2] - COLLAR_BACK_M])
            ends[side] = ends[seam] + share * (tip - ends[seam])
        out.append(ends)
    return out


def _over(sheet, start, end, share, sign, collar, sewn):
    """A tee's row a `share` of the way up from the armpit's row `start` over the chest's edge to `end`: numbers, those on the
    shoulders' seam - all but the `collar`'s columns within its outer two - the front's own (`sewn`); an armhole's edges
    stood out from the arm, `sign` ahead or behind."""
    np = numpy()
    turn = np.linspace(0.0, 0.5 * math.pi, 91)
    inward, up = np.cos(turn) ** 0.5, np.sin(turn) ** 0.5                # round a corner nearly square
    along = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(inward), np.diff(up)))])
    a, b = (float(np.interp(share * along[-1], along, line)) for line in (inward, up))
    at = np.stack([end[:, 0] + (start[:, 0] - end[:, 0]) * a, start[:, 1] + (end[:, 1] - start[:, 1]) * b,
                   end[:, 2] + (start[:, 2] - end[:, 2]) * a], 1)
    hole = LAID_M[0] * math.sqrt(max(0.0, 1.0 - abs(2.0 * share - 1.0) ** 3))
    at[[0, -1], 2] = sign * np.maximum(sign * at[[0, -1], 2], hole)
    if sewn is None:
        return [sheet.corner(place) for place in at]
    return [sheet.corner(place) if k in collar[1:-1] else sewn[k] for k, place in enumerate(at)]


def _sleeve(sheet, built, side, loop, hole):
    """A sleeve sewn in the armhole `loop` - from the armpit up ahead, over the shoulder and down behind to it again -, `hole` m
    round: a panel with a cap, its two edges one seam under the arm."""
    np = numpy()
    columns, rows = len(loop) - 1, max(2, int(round((SLEEVE_M - 0.5 * CAP_M) / PITCH_M)))
    # As wide at the armhole as a cap CAP_M high and `hole` long lets it be.
    wide = 2.0 * math.sqrt((0.5 * hole / CAP_CURVED) ** 2 - CAP_M ** 2)
    across = np.linspace(-1.0, 1.0, columns + 1)
    cap = (SLEEVE_M - CAP_M) + CAP_M * 0.5 * (1.0 + np.cos(math.pi * across))
    shares = np.linspace(0.0, 1.0, rows + 1)                             # from the armhole down to the sleeve's end
    flat = np.stack([np.stack([0.5 * across * (wide + share * (CUFF_M - wide)), (1.0 - share) * cap], 1) for share in shares])
    sign = 1.0 if side == 'left' else -1.0
    shoulder = built.placed[side + '_upper_arm'][1]
    hang = math.atan2(*(np.abs(built.placed[side + '_forearm'][1] - shoulder)[:2]))
    spread = math.radians(SLEEVE_DEG) + hang
    down = np.array([sign * math.sin(spread), -math.cos(spread), 0.0])
    out = np.array([sign * math.cos(spread), math.sin(spread), 0.0])
    start = np.array([sheet.corners[corner] for corner in loop[:-1]])
    turn = math.pi * (1.0 + across[:-1])

    def about(radius, along, aside=0.0):
        return (shoulder + down * along + out * aside - np.outer(np.cos(turn) * radius, out)
                + np.outer(np.sin(turn) * radius, (0.0, 0.0, 1.0)))
    middle, cuff = about(LAID_M[0], 0.5 * SLEEVE_M, LAID_M[2]), about(LAID_M[1], SLEEVE_M)
    grid = [list(loop)]
    for share in shares[1:]:
        places = (1.0 - share) ** 2 * start + 2.0 * share * (1.0 - share) * middle + share ** 2 * cuff
        numbers = [sheet.corner(place) for place in places]
        grid.append(numbers + numbers[:1])
        sheet.hoops.append((numbers, side + '_upper_arm'))
    sheet.panel('sleeve', grid, flat, lambda _row: side + '_upper_arm', -1 if side == 'left' else 1)
