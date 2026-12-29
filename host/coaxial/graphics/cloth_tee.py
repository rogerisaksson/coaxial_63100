"""The robot's tee: a front, a back and two sleeves with a cap, drafted flat and sewn.

    cut = cloth_tee.tee(built, shells)                    # `cloth_shells.Built`, `cloth_shells.shells`: a `cloth_cut.Cut`

As wide as the robot is round under the arms and at its hips, an ease at each, and near straight between (`LET_IN`). Cloth that does not give
across its cells keeps the shape it is cut to, so a front and a back are each as long over the armpits and as wide between the
armholes as a tape says that is laid there on the robot (`_taped`): cut the same for both and by guess, the shoulders' seam was
60 mm long a side and the front 80 mm narrow, and as wide all the way down as round the shoulders' drives it hung as a sack. A sleeve
is as wide at the armhole as its cap lets it be, and its two edges are one seam under the arm; the neck is held in a round as
long as the neckline is cut.
"""
import collections
import math

from coaxial.graphics.cloth_cut import PITCH_M, Sewn, about, girth, numpy, support, tape
from coaxial.graphics.cloth_shells import LINKS, worn_over

#: The tee, m: its hem over the pelvis's middle; the armpit under the shoulder's joint, and its ease round the robot there; where over the
#: pelvis's middle else the robot is taped, its hips, down from which the tee hangs straight over the jeans, and its ease there. An arm raised
#: draws the armpit up over the shoulders' drives: 90 mm narrower, a sleeve's end stood twice as long as it was cut.
TEE_HEM_M, PIT_M, PIT_EASE_M, HIPS_M, HIPS_EASE_M = -0.040, 0.110, 0.200, 0.030, 0.090
#: How much narrower than its hips it is cut higher up, at its belt and its waist, m over the pelvis's middle: a tee is cut near straight and
#: hangs from the blades. Told off a tape round the robot's waist, a tee was 250 mm narrower there, and lay on the robot as if stuck to it.
LET_IN = (0.105, 0.030), (0.190, 0.070)
#: Half the tee's neck's width, m, and how much lower than the shoulders' seam the neck is cut ahead and behind; that seam's fall from
#: the neck to its end.
NECK_M, DROP_M, FALL_M = 0.078, (0.100, 0.040), 0.055
#: Half the shoulders' width at their seam's end, m; how high up an armhole it comes furthest in, how far ahead and behind an arm
#: stands there, m, and the ease of a front and a back between their armholes, half of it.
TIP_M, HOLLOWED, ARM_M, ACROSS_EASE_M = 0.215, 0.45, 0.050, 0.015
#: Where over the shoulder the tape is laid that tells how long a front and a back are, m from the middle.
TAPED_M = 0.110
#: A sleeve, m: its cap's height, how far it is from the shoulder to its end, how wide it is there; how far out from its hang the
#: arm was as it was sewn in, deg. The lower the cap the further an arm is raised in it, and the further out it stands from one that
#: hangs. A sleeve's end lies over the upper arm's guard and short of the elbow's: 335 mm round and 205 long it lay on the elbow's guard,
#: and an arm raised drew the shoulder's cap through it - the tee 17.6 % stretched in the moves for 5.9.
CAP_M, SLEEVE_M, CUFF_M, SLEEVE_DEG = 0.105, 0.190, 0.400, 60.0
#: A cap's curve is so much longer than the straight way from its top to its end.
CAP_CURVED = 1.05
#: How a tee is laid as its sleeves are sewn in, m: how far an armhole's edges stand ahead of the arm and behind it, and how far out a
#: sleeve's middle stands. A sleeve is laid as wide as it is cut: a fifth wider, its threads threw it together through the arm.
HOLE_M, OUT_M = 0.082, 0.010
#: A front and a back are three panels each, sewn down from the ends of the neck: so many columns the outer ones. What each edge at a
#: seam takes of what the tee is narrower at a height than under the arms, a share of it all: a front's, a back's, one under an arm.
#: A front let in under the chest's drives drew them; the back takes most, and falls in at the small of it.
SIDED, TAKEN, SIDE_TAKEN = 3, (0.0250, 0.1500), 0.0750
#: How far over the chest's top the shoulders' seam lies, m; how much longer than its tape a front is cut and a back, for the robot
#: stands with a hollow back and is taped straight: cut alike, the hem rode up ahead; how near a height a tape there is laid, m.
OVER_M, LONGER_M, NEAR_M = 0.018, (0.038, -0.008), 0.02
#: Where the neck's round is laid about the neck's joint, m: over it, how much lower ahead, and behind it.
COLLAR_UP_M, COLLAR_FALL_M, COLLAR_BACK_M = 0.012, 0.055, 0.012

#: A tee as drafted: its rows (under the armpit, over it) and columns, the armpit's height and the shoulders' seam's in the world, and
#: the front and the back on the flat cloth, each its panels' (`_panels`).
Draft = collections.namedtuple('Draft', 'rows columns pit top flats')


def _tee_flat(wide, between, rows, columns, high, drop):
    """(rows, columns + 1, 2): a tee's panel, its right to its left: straight up its sides to the armpit, `rows` (under, over) it,
    in along the armholes to half the way `between` them, and to the shoulders' seam `high` over the armpit at the neck, which
    falls `drop` lower."""
    np = numpy()
    across, x = np.linspace(-1.0, 1.0, columns + 1), _across(columns)
    out = []
    for up in np.linspace(TEE_HEM_M, 0.0, rows[0] + 1):
        out.append(np.stack([wide * across, np.full(columns + 1, up)], 1))
    # The seam's height over each column: level with the neck's, falling to the shoulder's end; the neck's curve within it.
    top = high - FALL_M * np.clip((np.abs(x) - NECK_M) / (TIP_M - NECK_M), 0.0, 1.0)
    top = top - drop * np.sqrt(np.clip(1.0 - (x / NECK_M) ** 2, 0.0, 1.0))
    for share in np.linspace(0.0, 1.0, rows[1] + 1)[1:]:
        # The columns even at the armpit, come together at the neck.
        out.append(np.stack([_armhole(wide, between, share) * ((1.0 - share) * across + share * x / TIP_M), share * top], 1))
    return np.array(out)


def _armhole(wide, between, share):
    """How far out a panel `wide` a side reaches a `share` of the way up its armhole: in from the armpit in a round to half the way
    `between` the two, from there to the shoulder's end."""
    if share < HOLLOWED:
        return between + (wide - between) * (1.0 - math.sqrt(1.0 - (1.0 - share / HOLLOWED) ** 2))
    return between + (TIP_M - between) * ((share - HOLLOWED) / (1.0 - HOLLOWED)) ** 2


def _panels(flat, narrower, taken):
    """A front or a back, `flat` (rows, columns, 2), as its three panels: [(its first column, its last, its own flat cloth)], each seam
    between them let in to either side by the share `taken` of what the tee is `narrower` at a row than under the arms, m, and the
    side's by SIDE_TAKEN: cut in one piece, a back hung straight from its blades to the seat."""
    np = numpy()
    last, out = flat.shape[1] - 1, []
    for first, end in ((0, SIDED), (SIDED, last - SIDED), (last - SIDED, last)):
        own = flat[:, first:end + 1].copy()
        # So much each edge of the panel is moved in, the cloth between them evenly with them.
        edges = [(SIDE_TAKEN if column in (0, last) else taken) * narrower for column in (first, end)]
        share = np.linspace(0.0, 1.0, end - first + 1)
        own[:, :, 0] += edges[0][:, None] * (1.0 - share) - edges[1][:, None] * share
        out.append((first, end, own))
    return out


def _taped(chest, over, pit, sign):
    """(half a front's or a back's way across between the armholes, how long it is from the shoulders' ridge to the armpits' height
    `pit`, half its way round the chest from side to side), each a tape laid on the robot ahead (`sign` 1) or behind (-1): over
    its `chest`, and `over` its shoulders too, about TAPED_M from the middle."""
    np = numpy()
    height = pit + HOLLOWED * (float(chest[:, 1].max()) - pit)
    round_ = chest[np.abs(chest[:, 1] - height) < NEAR_M][:, [0, 2]]
    side, ahead = float(round_[:, 0].max()), sign * ARM_M
    between, about_ = (tape(round_, (-side, at), (side, at), (0.0, -sign)) for at in (ahead, 0.0))
    down = over[(np.abs(np.abs(over[:, 0]) - TAPED_M) < NEAR_M) & (over[:, 1] > pit)][:, [2, 1]]
    long = tape(down, (0.0, float(down[:, 1].max())), (sign * float((sign * down[:, 0]).max()), pit), (0.0, pit))
    return 0.5 * between + ACROSS_EASE_M, long + LONGER_M[sign < 0.0], 0.5 * about_


def _drafted(built, trunk, chest, over):
    """The tee's `Draft` for the robot `built`, its `trunk` and the `chest` of it told by points, and what lies `over` it at the
    shoulders."""
    from scipy.interpolate import PchipInterpolator
    np = numpy()
    pit, top = float(built.placed['left_upper_arm'][1][1]) - PIT_M, float(chest[:, 1].max()) + OVER_M
    hips, heights, less = girth(trunk, HIPS_M) + HIPS_EASE_M, *zip(*LET_IN)
    rounds = PchipInterpolator([TEE_HEM_M, HIPS_M, *heights, pit], [hips, hips, *(hips - narrower for narrower in less), girth(trunk, pit) + PIT_EASE_M])
    # Up the chest's face and in over its edge to the shoulders' seam: a front and a back as long as a tape laid there, and as wide.
    # Halved evenly the round left the back 60 mm over, which lay bunched over its small.
    between, long, about_ = zip(*(_taped(chest, over, pit, sign) for sign in (1.0, -1.0)))
    wides = [0.5 * float(rounds(pit)) * own / sum(about_) for own in about_]
    columns = 2 * int(round(0.5 * sum(wides) / PITCH_M))
    rows = (int(round((pit - TEE_HEM_M) / PITCH_M)), int(round(0.5 * sum(long) / PITCH_M)))
    flats = [_tee_flat(wide, half, rows, columns, high, drop) for wide, half, high, drop in zip(wides, between, long, DROP_M)]
    under = np.linspace(TEE_HEM_M, pit, rows[0] + 1)
    for flat in flats:
        flat[:rows[0] + 1, :, 1] = under[:, None] - pit
    narrower = np.concatenate([rounds(pit) - rounds(under), np.zeros(rows[1])])
    return Draft(rows, columns, pit, top, [_panels(flat, narrower, taken) for flat, taken in zip(flats, TAKEN)])


def _whole(panels):
    """The flat cloth of a front's or a back's `panels` put side by side: (rows, columns, 2)."""
    np = numpy()
    out = [panels[0][2]]
    for _first, _end, own in panels[1:]:
        moved = own.copy()
        moved[:, :, 0] += (out[-1][:, -1:] - own[:, :1])[:, :, 0]
        out.append(moved[:, 1:])
    return np.concatenate(out, axis=1)


def _rounds(sheet, trunk, draft, waist):
    """[the front's rows, the back's] from the hem to the armpit, corners of `sheet` laid about the `trunk`: the two panels' sides are
    one seam each. A row is the torso's over its joint, `waist`, else the pelvis's."""
    grids, wholes = [[], []], [_whole(panels)[:draft.rows[0] + 1] for panels in draft.flats]
    for front, back in zip(*wholes):
        height = draft.pit + float(front[0, 1])
        # How far out from the middle of the front and of the back each corner lies.
        across = [0.5 * (row[0, 0] + row[-1, 0]) - row[:, 0] for row in (front, back)]
        round_ = 2.0 * float(across[0][0] + across[1][0])
        numbers = [[sheet.corner((x, height, z)) for x, z in about(support(trunk, height), round_, side * places, way, 1)]
                   for side, way, places in ((1.0, 0.5 * math.pi, across[0]), (-1.0, 1.5 * math.pi, across[1]))]
        numbers[1][0], numbers[1][-1] = numbers[0][0], numbers[0][-1]
        for grid, row in zip(grids, numbers):
            grid.append(row)
        sheet.hoops.append((numbers[0] + numbers[1][-2:0:-1], 'torso' if height > waist else 'pelvis'))
    return grids


def _yoke(sheet, grids, draft, neck, collar):
    """The rows of `grids` over the armpit, up over the chest's edge to the shoulders' seam, one for the two panels, and the `neck`."""
    np = numpy()
    start = [np.array([sheet.corners[corner] for corner in grid[-1]]) for grid in grids]
    ends = _tops(neck, draft.top, draft.columns, [_whole(panels) for panels in draft.flats])
    for row in range(1, draft.rows[1] + 1):
        for panel, sign in ((0, 1.0), (1, -1.0)):
            sewn = grids[0][-1] if panel and row == draft.rows[1] else None
            grids[panel].append(_over(sheet, start[panel], ends[panel], row / draft.rows[1], sign, collar, sewn))


def tee(built, shells):
    """The robot's tee, a `Cut`: a front and a back, three panels each, sewn at the sides and the shoulders, a sleeve in each armhole,
    the neck held."""
    np = numpy()
    chest, over = worn_over(built, shells, 'torso'), worn_over(built, shells, 'torso', 'left_upper_arm', 'right_upper_arm')
    trunk = worn_over(built, shells, 'torso', 'pelvis', *LINKS)
    draft, sheet = _drafted(built, trunk, chest, over), Sewn()
    collar, under = _collar(draft.columns), draft.rows[0]
    grids = _rounds(sheet, trunk, draft, built.placed['torso'][1][1])
    _yoke(sheet, grids, draft, built.placed['neck'][1], collar)
    for name, grid, panels, out in zip(('front', 'back'), grids, draft.flats, (1, -1)):
        for first, end, flat in panels:
            sheet.panel(name, [row[first:end + 1] for row in grid], flat, lambda _row: 'torso', out)
    for side, column in (('left', -1), ('right', 0)):
        edges = [[row[column] for row in grid[under:]] for grid in grids]
        lengths = [float(np.linalg.norm(np.diff(panels[column][2][under:, column], axis=0), axis=1).sum()) for panels in draft.flats]
        _sleeve(sheet, built, side, edges[0] + edges[1][-2::-1], sum(lengths))
    return sheet.cut_out('tee', [grid[-1][k] for grid in grids for k in collar], 'torso', SLEEVE_DEG)


def _across(columns):
    """Where a tee's columns stand along its top, from its right to its left, m from its middle: the seams between its panels at the
    neck's ends."""
    np = numpy()
    return np.interp(np.arange(columns + 1), (0, SIDED, columns - SIDED, columns), (-TIP_M, -NECK_M, NECK_M, TIP_M))


def _collar(columns):
    """The tee's columns that end at its neck, from its right to its left; the outer two on the shoulders' seams."""
    return list(range(SIDED, columns - SIDED + 1))


def _tops(neck, top, columns, flats):
    """[(columns + 1, 3)] of a tee's front and back: where each column ends as it is laid - round the neck, as far round as the
    collar is long, or on the shoulders' seam from there out."""
    np = numpy()
    x, collar = _across(columns), _collar(columns)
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
    hole = HOLE_M * math.sqrt(max(0.0, 1.0 - abs(2.0 * share - 1.0) ** 3))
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

    def about(round_, along, aside=0.0):
        radius = round_ / (2.0 * math.pi)
        return (shoulder + down * along + out * aside - np.outer(np.cos(turn) * radius, out)
                + np.outer(np.sin(turn) * radius, (0.0, 0.0, 1.0)))
    middle, cuff = about(0.5 * (wide + CUFF_M), 0.5 * SLEEVE_M, OUT_M), about(CUFF_M, SLEEVE_M)
    grid = [list(loop)]
    for share in shares[1:]:
        places = (1.0 - share) ** 2 * start + 2.0 * share * (1.0 - share) * middle + share ** 2 * cuff
        numbers = [sheet.corner(place) for place in places]
        grid.append(numbers + numbers[:1])
        sheet.hoops.append((numbers, side + '_upper_arm'))
    sheet.panel('sleeve', grid, flat, lambda _row: side + '_upper_arm', -1 if side == 'left' else 1)
