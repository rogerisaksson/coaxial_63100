"""The robot's jeans: a front and a back a leg, drafted as a jeans' block and sewn.

    cut = cloth_jeans.jeans(built, shells)                # `cloth_shells.Built`, `cloth_shells.shells`: a `cloth_cut.Cut`

The block is drafted off the hips' and the waist's girth and the body's rise: the front crotch out by a twentieth of the hips,
the back by twice that on a seam that leans, a thigh line the inside's seam has come in at, a knee line, a hem. The seam down the
seat is as long as a tape there and an ease (`_raised`), or it holds the robot from sitting down. A leg's front and back are
sewn at the outside and the inside seam, the two fronts and the two backs at the rise, all four in the one point between the
legs. A leg is as wide at the calf as that lets it be, which holds two drives side by side, and in from there to the hem.
"""
import collections
import math

from coaxial.graphics.cloth_cut import PITCH_M, Sewn, about, girth, numpy, support, tape
from coaxial.graphics.cloth_shells import LINKS, worn_over

#: The jeans' lines, m over the pelvis's middle: the waistband's, the hips', the crotch's, the thigh's, the knee's, the calf's, the
#: hem's.
WAIST_M, HIPS_M, CROTCH_M, THIGH_M, KNEE_M, CALF_M, HEM_M = 0.110, 0.020, -0.135, -0.235, -0.465, -0.570, -0.800
#: Their ease, m, round the waistband, the hips and the calf.
BAND_EASE_M, HIPS_EASE_M, CALF_EASE_M = 0.045, 0.025, 0.014
#: How wide a leg is round at its other lines, m: no wider at the calf than over it, or it hangs as a bell, and in from there.
ROUND_M = {THIGH_M: 0.510, KNEE_M: 0.495, HEM_M: 0.395}
#: The block, of the hips' girth and m: the crease from the rise's foot; the front crotch out from there, the back's twice as far;
#: a front and a back at the hips.
CREASE, FORK, FRONT, BACK = (1.0 / 12.0, 0.010), (1.0 / 20.0, -0.005), (0.25, -0.005), (0.25, 0.010)
#: ... and, m: how far the front seam leans in at the waist and the back's, which is laid RAISED_M higher there; the rise's hollow,
#: front and back; what a panel is narrower than half its leg a side, a back is wider than its front, and the outside's seam is let
#: in on the crotch's line.
LEANS_M, RAISED_M, HOLLOW_M, LESS_M, BACK_WIDER_M, SIDE_IN_M = (0.010, 0.020), 0.020, (0.030, 0.0425), 0.005, 0.010, 0.004
#: How much longer the seam down the seat is cut than a tape over it from the waist to the crotch, m; how near the middle that is
#: laid; and the most a back is raised at the waist for it.
RISE_EASE_M, RISE_AT_M, RAISED_MOST_M = 0.020, 0.060, 0.200
#: A panel's columns, front and back.
COLUMNS = (5, 6)
#: How far under the top of a leg's shells a row over it is measured, m: above, a hull closes in.
LEG_TOP_M = 0.05


def _curve(points, heights):
    """How far across the line through `points` [(across, height)], bottom up, is at `heights`: a smooth curve, flat where told so."""
    from scipy.interpolate import PchipInterpolator
    across, up = zip(*points)
    return PchipInterpolator(up, across)(heights)


#: The jeans as drafted: their rows' heights, how many of them are under the crotch's, and each panel's edges at each row:
#: inside - the inner leg's seam and the rise -, outside.
Block = collections.namedtuple('Block', 'heights crotch front back')


def block(hips, waist, calf):
    """The jeans' block for a body `hips` round and a waistband `waist`, its legs `calf` round there, m (`Block`): each panel drafted
    about its crease, the leg's middle line, inside to the left."""
    np = numpy()
    legs = int(round((CROTCH_M - HEM_M) / PITCH_M))
    seat = int(round((WAIST_M - CROTCH_M) / PITCH_M))
    heights = np.concatenate([np.linspace(HEM_M, CROTCH_M, legs + 1), np.linspace(CROTCH_M, WAIST_M, seat + 1)[1:]])
    of = lambda share: share[0] * hips + share[1]
    foot, fork = -of(CREASE), of(FORK)                                   # the rise's foot on the crotch's line, from the crease
    rounds = {**ROUND_M, CALF_M: calf}

    def edges(inside, outside, wider):
        leg = [(0.25 * rounds[up] - LESS_M + wider, up) for up in sorted(rounds)]
        return np.stack([_curve([(-half, up) for half, up in leg] + inside, heights),
                         _curve([(half, up) for half, up in leg if up < THIGH_M] + outside, heights)], 1)
    # The front: out to the fork, up in a hollow to the hips' line, a little in at the waist.
    dip = HOLLOW_M[0] / math.sqrt(2.0)
    front = edges([(foot - fork, CROTCH_M), (foot - dip, CROTCH_M + dip), (foot, HIPS_M), (foot + LEANS_M[0], WAIST_M)],
                  [(foot + of(FRONT) - SIDE_IN_M, CROTCH_M), (foot + of(FRONT), HIPS_M), (foot + LEANS_M[0] + 0.25 * waist, WAIST_M)], 0.0)
    # The back: twice as far out, a deeper hollow from a seam that leans.
    seam, dip, middle = 0.75 * foot, HOLLOW_M[1] / math.sqrt(2.0), 0.5 * (CROTCH_M + WAIST_M)
    back = edges([(foot - 2.0 * fork, CROTCH_M), (seam - dip, CROTCH_M + dip), (seam, middle), (seam + LEANS_M[1], WAIST_M)],
                 [(seam + of(BACK) - SIDE_IN_M, CROTCH_M), (seam + of(BACK), HIPS_M), (seam + LEANS_M[1] + 0.25 * waist, WAIST_M)], BACK_WIDER_M)
    return Block(heights, legs, front, back)


def _flat(edges, heights, columns, raised, crotch):
    """(rows, columns + 1, 2): a panel's corners on the flat cloth, inside first; its rows rise to `raised` more at the inside of the
    waist, evenly from the crotch's."""
    np = numpy()
    across = np.linspace(0.0, 1.0, columns + 1)
    u = edges[:, :1] + (edges[:, 1:] - edges[:, :1]) * across
    up = np.maximum(0.0, (heights - heights[crotch]) / (heights[-1] - heights[crotch]))[:, None] * raised * (1.0 - across)
    return np.stack([u, heights[:, None] + up], 2)


def _raised(pelvis, drafted):
    """How much higher than its outside a back's inside is cut at the waist, m: so much that the seam down the seat is RISE_EASE_M
    longer than a tape there on the `pelvis`' points."""
    np = numpy()
    waist = WAIST_M + RAISED_M
    section = pelvis[(np.abs(pelvis[:, 0]) < RISE_AT_M) & (pelvis[:, 1] < waist)][:, [2, 1]]
    behind = float(section[section[:, 1] > waist - PITCH_M, 0].min())
    needed = tape(section, (behind, waist), (0.0, CROTCH_M), (0.0, waist)) + RISE_EASE_M
    tried = np.linspace(0.0, RAISED_MOST_M, 41)
    seams = [_flat(drafted.back, drafted.heights, 1, up, drafted.crotch)[drafted.crotch:, 0] for up in tried]
    return float(np.interp(needed, [np.linalg.norm(np.diff(seam, axis=0), axis=1).sum() for seam in seams], tried))


def jeans(built, shells):
    """The robot's jeans, a `Cut`: a front and a back a leg off the block, the waistband held on the hips."""
    np = numpy()
    trunk = worn_over(built, shells, 'pelvis', 'left_thigh', 'right_thigh', *LINKS)
    leg = worn_over(built, shells, 'left_thigh', 'left_shank')
    hip, knee = (float(built.placed['left_' + seg][1][k]) for seg, k in (('thigh', 0), ('shank', 1)))
    drafted = block(girth(trunk, HIPS_M) + HIPS_EASE_M, girth(trunk, WAIST_M) + BAND_EASE_M, girth(leg, CALF_M, hip) + CALF_EASE_M)
    heights, crotch = drafted.heights, drafted.crotch
    front = _flat(drafted.front, heights, COLUMNS[0], 0.0, crotch)
    # The back as it is cut, and as it is laid about the seat: what is over lies in folds there until the robot sits.
    back, laid = (_flat(drafted.back, heights, COLUMNS[1], up, crotch)
                  for up in (_raised(worn_over(built, shells, 'pelvis'), drafted), RAISED_M))
    sheet, fronts, backs = Sewn(), {}, {}
    grids = [{'left': [], 'right': []} for _panel in range(2)]
    for row, height in enumerate(heights):
        wide = [float(panel[row, -1, 0] - panel[row, 0, 0]) for panel in (front, back)]
        ahead = np.linspace(0.0, wide[0], COLUMNS[0] + 1)
        behind = wide[0] + np.linspace(wide[1], 0.0, COLUMNS[1] + 1)
        if row > crotch:                                                 # the seat: from the front's seam by the left to the back's
            at = about(support(trunk, height), 2.0 * sum(wide), np.concatenate([ahead, behind]), 0.5 * math.pi, -1)
        else:                                                            # a leg: from the inside's seam by ahead, about its own bone
            far = support(leg, min(height, float(leg[:, 1].max()) - LEG_TOP_M), hip)
            at = about(far, sum(wide), np.concatenate([ahead, behind]), math.pi, -1) + (hip, 0.0)
        up = np.concatenate([front[row, :, 1], laid[row, :, 1]])
        places = np.stack([at[:, 0], up, at[:, 1]], 1)
        if row == crotch:
            places[0] = places[len(ahead)] = (0.0, height, float(places[[0, len(ahead)], 2].mean()))
        _row(sheet, grids, places, len(ahead), row >= crotch, row == crotch)
    for side, out in (('left', 1), ('right', -1)):
        limb = lambda row, side=side: ('pelvis' if row >= crotch else side + (
            '_thigh' if 0.5 * (heights[row] + heights[row + 1]) > knee else '_shank'))
        fronts[side], backs[side] = grids[0][side], grids[1][side]
        sheet.panel('front', fronts[side], front, limb, out)
        sheet.panel('back', backs[side], back, limb, -out)
        for row in range(crotch):
            ring = fronts[side][row] + backs[side][row][-2:0:-1]
            sheet.hoops.append((ring, side + ('_thigh' if heights[row] > knee else '_shank')))
    waist = [corner for grid in grids for side in ('left', 'right') for corner in grid[side][-1]]
    return sheet.cut_out('jeans', waist, 'pelvis')


def _row(sheet, grids, places, count, joined, point):
    """One row of the jeans sewn: `places` its left side's corners, `count` of them the front's from the inside out, the rest the
    back's. The outside's corner is both panels'; the inside's too, down a leg, and where `joined` - the rise - each panel's
    is both sides'; at the `point` between the legs one is all four's."""
    left = [sheet.corner(place) for place in places]
    ahead, behind = left[:count], left[count:]
    behind[-1] = ahead[-1]
    if not joined or point:
        behind[0] = ahead[0]
    grids[0]['left'].append(ahead)
    grids[1]['left'].append(behind)
    kept = {ahead[0], behind[0]} if joined else set()
    other = {corner: corner if corner in kept else None for corner in ahead + behind}
    for corner in other:
        if other[corner] is None:
            x, y, z = sheet.corners[corner]
            other[corner] = sheet.corner((-x, y, z))
    grids[0]['right'].append([other[corner] for corner in ahead])
    grids[1]['right'].append([other[corner] for corner in behind])
