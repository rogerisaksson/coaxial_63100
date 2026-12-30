"""A garment as it is drawn: its skins in their inks, and the stitches, pockets and cuffs on them.

    drawn = cloth_drawn.Drawn(cut)                      # a `cloth_cut.Cut`
    places, facings = drawn.laid(skin)                  # of its skins (`cloth_skin.Skins.laid`), as the cloth's world has them
    drawn.triangles, drawn.inks, drawn.parts            # of the drawn corners; which part of the robot each triangle dresses

What is sewn on is told as a tailor tells it, in metres on the flat panel: a line so far in from a seam, a pocket's corners. Each
of its corners is drawn as a share of the four of the skin about it (`cloth_skin.Skins.on_flat`), so it goes with the cloth into its
folds. A triangle is of the ink of its first corner.
"""
import math

from coaxial.graphics import cloth_glove
from coaxial.graphics.cloth_cut import PITCH_M, numpy
from coaxial.graphics.cloth_skin import Skins
from coaxial.graphics.lit import PALE, WORN as WORN_CLOTH, paint
from machine import sown
from tools.cores import raster_cloth

#: How far out along its facing a skin is drawn, and what lies on it - a stitch, a pocket's edge, a leg's cuff -, what lies on a
#: cuff, m; how far apart a line's points are at the most.
FULLER_M, SEWN_M, ON_CUFF_M, STEP_M = 0.003, 0.0050, 0.0065, 0.012
CUFF_M = SEWN_M
#: The inks, as the pictures' cloth over what the page's light leaves of one: a tee's jersey, denim, denim's wrong side, a jeans'
#: thread; and how much one corner's tone is another's, a share.
JERSEY, DENIM, WRONG, THREAD = (250, 36, 48), (56, 86, 126), (150, 164, 180), (168, 122, 84)
UNEVEN = {'tee': 0.012, 'jeans': 0.050, 'glove': 0.010}
#: A glove's: its nitrile's blue, the rolled hem of its cuff, the field on its back; how far out its skin is drawn, m, what lies on it, and its hem.
NITRILE, HEM, FIELD = (52, 66, 164), (40, 50, 128), (26, 26, 28)
GLOVE_FULLER_M, GLOVE_SEWN_M, HEM_FULLER_M, GLOVE_STEP_M = 0.0006, 0.0011, (0.0010, 0.0026, 0.0010), 0.003
#: How broad the hem's roll is, m; the field's three corners on the hand's back, m to the thumb's side of its middle and from the webs to the wrist, and how
#: round they are; how many places that round is told by.
HEM_M, FIELD_SIDES, FIELD_AT, FIELD_ROUND_M = 0.0040, 72, ((-0.024, 0.006), (0.023, 0.003), (0.004, 0.048)), 0.006
#: Tones of a cloth's ink, under 0 darker, over it so far toward pale (`lit.WORN`): a seam's line in denim; a stitch in jersey and its
#: seams'; the rib about a neck; a seam within a front or a back; where denim is worn along a seam; and of a leg's hem, which lies in
#: ropes where its stitches draw it: three parts dark to one worn pale.
SEAM, STITCH, RIB, WITHIN, WORN, ROPED = -0.38, -0.20, -0.10, -0.04, 0.22, (-0.34, -0.34, -0.34, 0.30)
#: A line is so wide, m: a seam's, a stitch, where denim is worn; how far in from its seam a tee's lies.
SEAM_M, STITCH_M, WORN_M, BESIDE_M = 0.0020, 0.0018, 0.0025, 0.0034
#: A tee's hem is sewn with two needles so far in, m; its rib is so wide.
NEEDLES_M, RIB_M = (0.020, 0.026), 0.018
#: A jeans' felled seam has two lines of stitches, so far in, m; a cuff turned up is so high, its own hem on it so high, and a rope of
#: that so wide.
FELLED_M, TURNED_M, TURNED_HEM_M, ROPE_M = (0.003, 0.009), 0.042, 0.012, 0.0036
#: A back pocket on its panel, m: from its inside to its outside, from its top to its sides' feet, how much lower its point is;
#: the fly's stitches: how far out from the front's seam, how low they turn in and how low they end.
POCKET, POINT_M, FLY_M = ((-0.018, 0.137), (0.050, -0.105)), 0.026, (0.036, -0.055, -0.088)
#: Where denim is worn pale: the panel, across from its crease and up, m, how far each way, m, by how much of its tone.
FADED = (('front', 0.000, -0.330, 0.052, 0.190, 0.46), ('front', 0.010, -0.100, 0.080, 0.060, 0.12),
         ('back', 0.060, -0.060, 0.070, 0.075, 0.20), ('back', 0.010, -0.340, 0.060, 0.120, 0.08))
#: The lines worn across the front of the hips: how high each starts at the inside, m, how much it rises a metre out, how wide it
#: is, m, by how much of its tone, how far out from the crotch it is worn most, m, and how much of that way it is whole for.
WHISKERS, RISES, WHISKER_M, WHISKER, HIP_M, WHOLE = (-0.045, -0.072, -0.100, -0.128, -0.158), 0.16, 0.0075, 0.14, 0.11, 0.3


def _shaded(ink, *tones):
    """(n): the paint of a woven cloth's `ink` at each of the `tones`."""
    np = numpy()
    tone, own = np.asarray(tones, float)[:, None], np.asarray(ink, float)
    tint = own * (1.0 + np.minimum(tone, 0.0)) + np.maximum(tone, 0.0) * (255.0 * np.array(PALE) - own)
    tint = np.clip(tint, 0.0, 255.0).astype(np.uint32)
    return np.uint32(paint((0, 0, 0), True)) | tint[:, 0] << 16 | tint[:, 1] << 8 | tint[:, 2]


def _quads(rows, columns):
    """The triangles of a grid of corners, `rows` by `columns`: two a cell, both from its first corner, whose ink they are of."""
    np = numpy()
    i, j = (each.ravel() for each in np.indices((rows - 1, columns - 1)))
    a = i * columns + j
    return np.stack([a, a + 1, a + columns + 1, a, a + columns + 1, a + columns], 1).reshape(-1, 3)


def _stepped(line, step=STEP_M):
    """The `line` (n, 2) with points no further apart than `step`, m."""
    np = numpy()
    out = [np.asarray(line[:1], float)]
    for a, b in zip(line, line[1:]):
        count = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out.append(a + (b - a) * (np.arange(1, count + 1) / count)[:, None])
    return np.concatenate(out)


def _worn(piece, flat):
    """The tone of denim over each corner of a panel `piece`, `flat` (n, 2) on its cloth, m."""
    np = numpy()
    x, y = flat.T
    tone = np.zeros(len(flat))
    for where, across, up, wide, high, pale in FADED:
        if where == piece:
            tone += pale * np.exp(-((x - across) / wide) ** 2 - ((y - up) / high) ** 2)
    if piece == 'front':
        out = x - x.min()
        whole = np.clip((1.0 - np.abs(out / HIP_M - 1.0)) / (1.0 - WHOLE), 0.0, 1.0)
        for starts in WHISKERS:
            tone += WHISKER * whole * np.exp(-((y - starts - RISES * out) / WHISKER_M) ** 2)
    return tone


class Drawn:

    """How a cut garment is drawn: its `skins` (`cloth_skin.Skins`), the `shares` of their corners each drawn corner is (which four,
    how much of each), `fuller` how far out along its facing it is, m, the `triangles`, the corners' `inks` and `tones`, `parts` the segment
    of the robot each triangle dresses."""

    def __init__(self, cut):
        np = numpy()
        self.skins, self._cut, self._lists, self._count = Skins(cut), cut, [], 0
        ink, rng = {'tee': JERSEY, 'jeans': DENIM, 'glove': NITRILE}[cut.name], np.random.default_rng(1)
        fuller = GLOVE_FULLER_M if cut.name == 'glove' else FULLER_M
        for k, (panel, skin) in enumerate(zip(cut.panels, self.skins.panels)):
            rows, columns = skin.flat.shape[:2]
            own = skin.first + np.arange(rows * columns)
            tones = UNEVEN[cut.name] * sown.uniform(rng, -1.0, 1.0, len(own))
            if cut.name == 'jeans':
                tones += _worn(panel.piece, skin.flat.reshape(-1, 2))
            shares = np.repeat(own[:, None], 4, axis=1).astype(np.int32), np.tile((1.0, 0.0, 0.0, 0.0), (len(own), 1))
            self._sewn_on(k, (*shares, np.repeat(skin.up, columns)), _shaded(ink, 0.0), _quads(rows, columns), fuller, tones)
        for k, panel in enumerate(cut.panels):
            if cut.name == 'tee':
                self._tee(k, panel)
            elif cut.name == 'jeans':
                self._jeans(k, panel)
            else:
                self._glove(k, panel)
        which, share, self.fuller, self.inks, self.tones, self.triangles, self.parts = (np.concatenate(each) for each in zip(*self._lists))
        self.shares = which, share
        del self._lists, self._cut

    def _sewn_on(self, k, told, inks, triangles, fuller, tones=None):
        """Corners drawn on the panel `k`, `told` of its skin as `Skins.on_flat` does, their `inks` - fewer are told over and over -,
        worn in `tones` where told, and the `triangles` between them."""
        np = numpy()
        (which, share, up), panel = told, self._cut.panels[k]
        rows = np.clip(up[triangles].mean(axis=1).astype(int), 0, len(panel.parts) - 1)
        inks = np.resize(inks, len(up)) | np.uint32(0 if tones is None else WORN_CLOTH)
        self._lists.append((which, share, np.full(len(up), fuller), inks, np.zeros(len(up)) if tones is None else tones,
                            triangles + self._count, np.array(panel.parts)[rows]))
        self._count += len(up)

    def _sewn_line(self, k, line, wide, ink, fuller=SEWN_M, step=STEP_M):
        """A line sewn on the panel `k`: along `line` (n, 2), m on its flat cloth, `wide` m, of the paint `ink`, its inks' each `step` m
        long where it has more than one."""
        np = numpy()
        line = _stepped(line, step)
        way = np.gradient(line, axis=0)
        aside = 0.5 * wide * np.stack([-way[:, 1], way[:, 0]], 1) / np.maximum(np.linalg.norm(way, axis=1), 1e-9)[:, None]
        places = np.stack([line - aside, line + aside], 1).reshape(-1, 2)
        self._sewn_on(k, self.skins.on_flat(k, places), ink, _quads(len(line), 2), fuller)

    def _sewn_patch(self, k, corners, ink, fuller=SEWN_M, tones=None):
        """A piece of cloth sewn on the panel `k`: a grid of `corners` (rows, columns, 2), m on its flat cloth, of the paint `ink`, worn in
        `tones`."""
        self._sewn_on(k, self.skins.on_flat(k, corners.reshape(-1, 2)), ink, _quads(*corners.shape[:2]), fuller, tones)

    def _rim(self, k, side, inset, cells=(0.0, math.inf)):
        """A line `inset` m in from a `side` of the panel `k` - its 'foot' or its 'top', its 'first' or its 'last' column -, over the
        `cells` from one to another along it."""
        np = numpy()
        skin = self.skins.panels[k]
        flat, along = (skin.flat, skin.across) if side in ('foot', 'top') else (skin.flat.transpose(1, 0, 2), skin.up)
        edge, inner = (flat[0], flat[1]) if side in ('foot', 'first') else (flat[-1], flat[-2])
        way = np.gradient(edge, axis=0)
        across = np.stack([-way[:, 1], way[:, 0]], 1) / np.linalg.norm(way, axis=1)[:, None]
        across *= np.sign(((inner - edge) * across).sum(axis=1))[:, None]
        return (edge + inset * across)[(along > cells[0] - 1e-6) & (along < cells[1] + 1e-6)]

    def _row(self, k, up):
        """The line across the panel `k`, side to side, `up` m over its foot as its cloth runs: the panel beside it has its own end
        there."""
        np = numpy()
        x, y = self.skins.panels[k].flat.transpose(2, 1, 0)
        return np.stack([[np.interp(foot + up, own, across) for own, across, foot in zip(y, x, y[:, 0])], y[:, 0] + up], 1)

    def _tee(self, k, panel):
        """What is sewn on a tee's panel `k`: its hem's two lines, its seams, a rib about the neck."""
        np = numpy()
        stitch, sleeve = _shaded(JERSEY, STITCH), panel.piece == 'sleeve'
        for inset in NEEDLES_M:
            self._sewn_line(k, self._rim(k, 'top' if sleeve else 'foot', inset), STITCH_M, stitch)
        neck = not sleeve and np.isin(panel.numbers[-1], self._cut.pins).all()
        for side, line in (('first', 0), ('last', -1)):
            # A front's seams to its own other panels are to be felt, not seen.
            within = sum(panel.numbers[0, line] in other.numbers for other in self._cut.panels if other.piece == panel.piece) > 1
            self._sewn_line(k, self._rim(k, side, BESIDE_M), SEAM_M, _shaded(JERSEY, WITHIN) if within and not sleeve else stitch)
        for side in ['foot'] * sleeve + ['top'] * (not sleeve and not neck):
            self._sewn_line(k, self._rim(k, side, BESIDE_M), SEAM_M, stitch)
        if neck:
            rib = [self._rim(k, 'top', inset) for inset in (0.0, 0.5 * RIB_M, RIB_M)]
            self._sewn_patch(k, np.stack(rib), _shaded(JERSEY, RIB))
            self._sewn_line(k, rib[-1], SEAM_M, stitch)

    def _jeans(self, k, panel):
        """What is sewn on a jeans' panel `k`: the seams, a pocket behind, the fly ahead, its cuff turned up. The inside's seam is felled
        to the back, the rise's to the left."""
        thread, seam, worn = _shaded(THREAD, 0.0), _shaded(DENIM, SEAM), _shaded(DENIM, WORN)
        over, crotch, waist = TURNED_M / PITCH_M, panel.parts.index('pelvis'), len(panel.parts)
        left = self._cut.corners[panel.numbers[0, -1], 0] > 0.0
        for side, inset, wide, ink in (('last', 0.5 * SEAM_M, SEAM_M, seam), ('last', SEAM_M + WORN_M, WORN_M, worn),
                                       ('first', 0.5 * SEAM_M, SEAM_M, seam)):
            self._sewn_line(k, self._rim(k, side, inset, (over, waist)), wide, ink)
        felled = [(over, crotch)] * (panel.piece == 'back') + [(crotch, waist)] * bool(left)
        for cells in felled:
            for inset in FELLED_M:
                self._sewn_line(k, self._rim(k, 'first', inset, cells), STITCH_M, thread)
        if panel.piece == 'back':
            self._pocket(k, thread, seam, worn)
        elif left:
            self._fly(k, thread)
        self._cuff(k, seam, thread)

    def _pocket(self, k, thread, seam, worn):
        """A pocket on a back panel: its edge dark on the cloth and worn, two lines of stitches within."""
        np = numpy()
        (inside, outside), (top, foot) = POCKET
        middle, half = np.array((0.5 * (inside + outside), 0.5 * (top + foot))), 0.5 * np.array((outside - inside, top - foot))
        around = np.array([(inside, top), (inside, foot), (middle[0], foot - POINT_M), (outside, foot), (outside, top), (inside, top)])
        for inset, wide, ink in ((-0.5 * SEAM_M, SEAM_M, seam), (0.5 * SEAM_M, SEAM_M, worn),
                                 *((each + STITCH_M, STITCH_M, thread) for each in FELLED_M)):
            self._sewn_line(k, middle + (around - middle) * (1.0 - inset / half), wide, ink)

    def _fly(self, k, thread):
        """The fly's two lines on the left front: down beside its seam, and round in to it."""
        np = numpy()
        out, turns, ends = FLY_M
        edge = self._rim(k, 'first', 0.0)
        down, turn = np.arange(float(edge[-1, 1]), turns, -STEP_M), np.linspace(0.0, 0.5 * math.pi, 7)
        heights = np.concatenate([down, turns - (turns - ends) * np.sin(turn)])
        for wide in (out, out - (FELLED_M[1] - FELLED_M[0])):
            far = wide * np.concatenate([np.ones(len(down)), np.cos(turn)])
            self._sewn_line(k, np.stack([np.interp(heights, edge[:, 1], edge[:, 0]) + far, heights], 1), STITCH_M, thread)

    def _cuff(self, k, seam, thread):
        """A leg's cuff, its lowest cloth turned up: denim's wrong side, its own hem on top and the thread it is sewn with, the outside's
        seam open on it."""
        np = numpy()
        rows = np.stack([self._row(k, up) for up in np.linspace(0.0, TURNED_M, 5)])
        tones = -2.0 * UNEVEN['jeans'] * np.random.default_rng(k).random(rows.shape[0] * rows.shape[1])
        self._sewn_patch(k, rows, _shaded(WRONG, 0.0), CUFF_M, tones)
        ropes = np.repeat(_shaded(DENIM, *ROPED), 2)                      # a line has two corners a point
        self._sewn_line(k, self._row(k, TURNED_M - 0.5 * TURNED_HEM_M), TURNED_HEM_M, ropes, ON_CUFF_M, ROPE_M)
        self._sewn_line(k, self._row(k, TURNED_M - TURNED_HEM_M), STITCH_M, thread, ON_CUFF_M)
        self._sewn_line(k, self._rim(k, 'last', FELLED_M[1], (0.0, TURNED_M / PITCH_M)), SEAM_M, seam, ON_CUFF_M)

    def _glove(self, k, panel):
        """What a glove's panel `k` has on it: its cuff's rolled hem, the field on its back."""
        np = numpy()
        if panel.piece == cloth_glove.CUFF:
            rows = np.stack([self._rim(k, 'top', HEM_M * share) for share in (0.0, 0.5, 1.0)])
            told = self.skins.on_flat(k, rows.reshape(-1, 2))
            self._sewn_on(k, told, _shaded(HEM, 0.0), _quads(*rows.shape[:2]), np.repeat(HEM_FULLER_M, rows.shape[1]))
        elif panel.piece == cloth_glove.HAND and panel.numbers[0, 0] != panel.numbers[-1, 0] and (panel.numbers[1, 0] != panel.numbers[1, -1]):
            self._back_field(k)

    def _back_field(self, k):
        """The dark field on a glove's back: a triangle round at its corners."""
        np = numpy()
        flat = self.skins.panels[k].flat
        middle, corners = np.array([flat[0, cloth_glove.BEHIND * self.skins.each, 0], flat[0, 0, 1]]), np.array(FIELD_AT)
        inner = corners.mean(axis=0) + (corners - corners.mean(axis=0)) * (1.0 - FIELD_ROUND_M / np.linalg.norm(corners - corners.mean(axis=0), axis=1))[:, None]
        round_ = np.array([(math.cos(a), math.sin(a)) for a in np.arange(FIELD_SIDES) * 2.0 * math.pi / FIELD_SIDES])
        far = inner[np.argmax(inner @ round_.T, axis=0)] + FIELD_ROUND_M * round_                  # the hull of a round about each corner
        rim = _stepped(np.vstack([far, far[:1]]), GLOVE_STEP_M)
        shares = np.linspace(1.0, 0.0, 12)[:, None, None]
        self._sewn_patch(k, middle + corners.mean(axis=0) + shares * (rim - corners.mean(axis=0)), _shaded(FIELD, 0.0), GLOVE_SEWN_M)

    def laid(self, skin):
        """(places, facings) of the drawn corners, the garment's `skin` as `Skins.laid` has it."""
        np = numpy()
        places, facings = (np.empty((len(self.fuller), 3)) for _each in range(2))
        raster_cloth.drawn(self.shares, self.fuller, skin, np.zeros(3), places, facings)
        return places, facings
