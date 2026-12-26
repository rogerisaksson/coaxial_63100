"""The robot's jeans: a front and a back a leg, drafted as the classic trouser block and sewn.

    cut = cloth_jeans.jeans(built, shells)                # `cloth_shells.Built`, `cloth_shells.shells`: a `cloth_cut.Cut`

The block is drafted off the hips' and the waist's girth and the body's rise: the front crotch out by a sixteenth of the hips,
the back by half as much again on a seam that leans and stands higher at the waist, a knee line, a hem. A leg's front and
back are sewn at the outside and the inside seam, the two fronts and the two backs at the rise, all four in the one point
between the legs. Under a knee a leg is as wide as its calf lets it be, which holds two drives side by side.
"""
import collections
import math

from coaxial.graphics.cloth_cut import PITCH_M, Sewn, about, girth, numpy, support
from coaxial.graphics.cloth_shells import worn_over

#: The jeans' lines, m over the pelvis's middle: the waistband's, the hips', the crotch's, the knee's, the hem's.
WAIST_M, HIPS_M, CROTCH_M, KNEE_M, HEM_M = 0.110, 0.020, -0.135, -0.465, -0.800
#: Their ease, m, for they are to hang loose: round the waistband; round the hips, over the block's own 0.040; round the leg at
#: the calf, which holds two drives side by side, and where that is.
BAND_EASE_M, HIPS_EASE_M, CALF_EASE_M, CALF_M = 0.075, 0.045, 0.060, -0.570
#: The block, of the hips' girth and m: the crease from the rise's foot; the front crotch out from there and the back's half as
#: much again; a front and a back at the hips; how far the front seam leans in at the waist and the back's, which stands
#: RAISED_M higher; the rise's hollow, front and back; what a knee is wider than its hem a side, a back than its front.
CREASE, FORK, FRONT, BACK = (1.0 / 12.0, 0.015), (1.0 / 16.0, 0.005), (0.25, 0.005), (0.25, 0.015)
LEANS_M, RAISED_M, HOLLOW_M, KNEE_WIDER_M, BACK_WIDER_M = (0.010, 0.020), 0.020, (0.030, 0.0425), 0.045, 0.010
#: ... and, m: what a front is narrower than half its hem a side, what the outside's seam is let in on the crotch's line, what the
#: back's fork is let out over the front's half as much again.
HEM_LESS_M, SIDE_IN_M, FORK_MORE_M = 0.005, 0.004, 0.005
#: A panel's columns, front and back.
COLUMNS = (5, 6)
#: How far under the top of a leg's shells a row over it is measured, m: above, a hull closes in.
LEG_TOP_M = 0.05


def _curve(points, heights):
    """How far across the line through `points` [(across, height)], bottom up, is at `heights`: a smooth curve, flat where told so."""
    from scipy.interpolate import PchipInterpolator
    across, up = zip(*points)
    return PchipInterpolator(up, across)(heights)


#: The jeans as drafted: their rows' heights, how many of them are under the crotch's, and each panel's edges at each row,
#: (inside - the inner leg's seam and the rise -, outside), and how much higher its inside stands at the waist.
Block = collections.namedtuple('Block', 'heights crotch front back raised')


def block(hips, waist, hem):
    """The trouser block for a body `hips` round and a waistband `waist`, its legs `hem` wide laid flat, m (`Block`): each panel
    drafted about its crease, the leg's middle line, inside to the left."""
    np = numpy()
    legs = int(round((CROTCH_M - HEM_M) / PITCH_M))
    seat = int(round((WAIST_M - CROTCH_M) / PITCH_M))
    heights = np.concatenate([np.linspace(HEM_M, CROTCH_M, legs + 1), np.linspace(CROTCH_M, WAIST_M, seat + 1)[1:]])
    of = lambda share: share[0] * hips + share[1]
    foot, fork = -of(CREASE), of(FORK)                                   # the rise's foot on the crotch's line, from the crease
    half = 0.5 * hem - HEM_LESS_M
    knee = half + KNEE_WIDER_M
    middle = 0.5 * (CROTCH_M + WAIST_M)

    def edges(points_in, points_out):
        return np.stack([_curve(points_in, heights), _curve(points_out, heights)], 1)
    # The front: out to the fork, up in a hollow to the hips' line, a little in at the waist.
    dip = HOLLOW_M[0] / math.sqrt(2.0)
    front = edges(((-half, HEM_M), (-knee, KNEE_M), (foot - fork, CROTCH_M), (foot - dip, CROTCH_M + dip), (foot, HIPS_M),
                   (foot + LEANS_M[0], WAIST_M)),
                  ((half, HEM_M), (knee, KNEE_M), (foot + of(FRONT) - SIDE_IN_M, CROTCH_M), (foot + of(FRONT), HIPS_M),
                   (foot + LEANS_M[0] + 0.25 * waist, WAIST_M)))
    # The back: half as far out again, a deeper hollow from a seam that leans, higher at the waist.
    seam, dip = foot - 0.25 * foot, HOLLOW_M[1] / math.sqrt(2.0)
    half, knee = half + BACK_WIDER_M, knee + BACK_WIDER_M
    back = edges(((-half, HEM_M), (-knee, KNEE_M), (foot - 1.5 * fork - FORK_MORE_M, CROTCH_M), (seam - dip, CROTCH_M + dip),
                  (seam, middle), (seam + LEANS_M[1], WAIST_M)),
                 ((half, HEM_M), (knee, KNEE_M), (seam + of(BACK) - SIDE_IN_M, CROTCH_M), (seam + of(BACK), HIPS_M),
                  (seam + LEANS_M[1] + 0.25 * waist, WAIST_M)))
    return Block(heights, legs, front, back, RAISED_M)


def _flat(edges, heights, columns, raised, crotch):
    """(rows, columns + 1, 2): a panel's corners on the flat cloth, inside first; its rows rise to `raised` more at the inside of the
    waist, evenly from the crotch's."""
    np = numpy()
    across = np.linspace(0.0, 1.0, columns + 1)
    u = edges[:, :1] + (edges[:, 1:] - edges[:, :1]) * across
    up = np.maximum(0.0, (heights - heights[crotch]) / (heights[-1] - heights[crotch]))[:, None] * raised * (1.0 - across)
    return np.stack([u, heights[:, None] + up], 2)


def jeans(built, shells):
    """The robot's jeans, a `Cut`: a front and a back a leg off the trouser block, the waistband held on the hips."""
    np = numpy()
    trunk = worn_over(built, shells, 'pelvis', 'left_thigh', 'right_thigh')
    leg = worn_over(built, shells, 'left_thigh', 'left_shank')
    hip, knee = (float(built.placed['left_' + seg][1][k]) for seg, k in (('thigh', 0), ('shank', 1)))
    calf = girth(leg, CALF_M, hip) + CALF_EASE_M
    # A leg is twice its hem round there and KNEE_WIDER_M and BACK_WIDER_M more at the knee: so wide that the calf goes in.
    down = (KNEE_M - CALF_M) / (KNEE_M - HEM_M)
    hem = 0.5 * (calf - (1.0 - down) * 4.0 * KNEE_WIDER_M)
    drafted = block(girth(trunk, HIPS_M) + HIPS_EASE_M, girth(trunk, WAIST_M) + BAND_EASE_M, hem)
    heights, crotch = drafted.heights, drafted.crotch
    front = _flat(drafted.front, heights, COLUMNS[0], 0.0, crotch)
    back = _flat(drafted.back, heights, COLUMNS[1], drafted.raised, crotch)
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
        up = np.concatenate([front[row, :, 1], back[row, :, 1]])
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
