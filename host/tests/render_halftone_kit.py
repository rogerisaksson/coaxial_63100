"""Key light, blue-noise halftone dither, corner triad, frame voting and crew-ahead checks."""
import collections
import math

from coaxial.draw import orientation
from coaxial.graphics import crew as crewmod, engine, paint, raster, shading, wireframe


def test_key_light(report):
    """The key light on a synthetic plane: leaning into the beam is brighter
    than flat, leaning away is darker - the sign, held exactly.
    """
    w = h = 3
    cam = {'width': w, 'height': h, 'distance': 3.2, 'scale': 60.0,
           'reach': 1.0, 'cx': 1.5, 'cy': 1.5}
    classes = bytearray([2] * 9)
    levels = [2.0] * 9
    seed = [0.5] * 9
    coverage = [1.0] * 9

    def luma_at_centre(slope):
        bare = [2.0 + slope * (c - 1) for _r in range(h) for c in range(w)]
        grid = [[' '] * w for _ in range(h)]
        tone: list = [[None] * w for _ in range(h)]
        shading.glow(grid, tone, classes, levels, bare, seed, coverage,
                      width=w, height=h, colour=True, cam=cam)
        cell = tone[1][1]
        if cell is None:
            raise AssertionError('no tone in the cell')
        r, g, b = cell
        return 0.2126 * r + 0.7152 * g + 0.0722 * b

    # A gentle slope: this camera scales a bare step of 0.04 a cell to a
    # gradient of 0.3 - a plane a third tilted.
    flat, toward, away = (luma_at_centre(0.0), luma_at_centre(-0.04),
                          luma_at_centre(0.04))
    report.check('key light: a plane leaning into the beam is brighter',
                 toward > flat + 1.0, '%.1f vs %.1f' % (toward, flat))
    report.check('key light: a plane leaning away is darker',
                 away < flat - 1.0, '%.1f vs %.1f' % (away, flat))


def test_the_face_is_a_halftone(report):
    """The glyph is a dither at dot resolution: a 64 x 64 blue-noise mask
    laid over the dots, against the light sampled at each dot, between a
    density floor and a ceiling.
    """
    w = wireframe

    n = shading.NOISE_N
    flat = sorted(v for row in shading.NOISE for v in row)
    report.check('the mask holds every rank once, 0 to %d' % (n * n - 1),
                 n == 64 and flat == list(range(n * n)))

    def field(width, height, heat_of):
        classes = bytearray([1] * (width * height))
        coverage = [1.0] * (width * height)
        heat = [heat_of(x, y) for y in range(height) for x in range(width)]
        grid = [[' '] * width for _ in range(height)]
        shading.dots(grid, heat, classes, coverage, width, height, (0.0, 1.0))
        return grid

    def dots_in(grid, x0, y0, wide, tall):
        return sum(bin(ord(grid[y][x]) - raster.BRAILLE).count('1')
                   for y in range(y0, y0 + tall)
                   for x in range(x0, x0 + wide))

    floor, ceil = shading.DENSITY_FLOOR, shading.DENSITY_CEIL
    ok, said = True, []
    for s in (0.0, 0.25, 0.5, 0.75, 1.0):
        want = int((floor + (ceil - floor) * s) * n * n + 0.5)
        got = dots_in(field(n // 2, n // 4, lambda x, y, s=s: s),
                      0, 0, n // 2, n // 4)
        said.append('%.2f: %d of %d' % (s, got, want))
        # A cell the mask leaves blank keeps one dot - a drawn cell is never
        # blank - so at the floor, one dot a cell on average, the count runs
        # over by up to a dot for every cell left blank; and on two rows of
        # four the mask's ranks are a sample of the whole, so the count sits
        # within a couple of per cent of its share.
        ok = ok and want - 0.02 * n * n <= got <= want + (n // 2) * (n // 4)
    report.check('a flat field lights the mask\'s share of a tile: the '
                 'floor, then the light, up to the ceiling',
                 ok, ', '.join(said))

    # Blue noise at the middle density: every 8 x 8 window of dots holds near
    # the middle's share - no clusters, no voids - which a Bayer tile holds
    # exactly and a random field does not hold at all.
    grid = field(n // 2, n // 4, lambda x, y: 0.5)
    middle = 0.5 * (floor + ceil) * 64.0
    windows = [dots_in(grid, x, y, 4, 2)
               for y in range(0, n // 4, 2) for x in range(0, n // 2, 4)]
    report.check('at the middle density every 8 x 8 window of dots holds '
                 'within six of %.0f - even, and no structure to it'
                 % middle,
                 all(abs(got - middle) <= 6 for got in windows),
                 '%d..%d' % (min(windows), max(windows)))
    report.check('and a cell whose density clears no dot keeps one',
                 all(ord(g) > raster.BRAILLE
                     for row in field(8, 4, lambda x, y: -5.0) for g in row))

    # On two rows of four the mask is a sample of itself, so a band can come
    # out a dot or two under the one before it; the ramp still climbs, and end
    # to end it climbs by more than any dip.
    ramp = field(n, 4, lambda x, y: x / float(n - 1))
    columns = [dots_in(ramp, x, 0, 8, 4) for x in range(0, n, 8)]
    report.check('a ramp gains dots from one band to the next, within the '
                 'mask\'s own grain',
                 all(b >= a - 3 for a, b in zip(columns, columns[1:]))
                 and columns[-1] > columns[0] + 8,
                 ' '.join(map(str, columns)))

    report.check('the floor rolls off: continuous at the knee, ordered '
                 'below it, never DIMMEST',
                 shading.floor(shading.DIMMEST + shading.KNEE) == shading.DIMMEST + shading.KNEE
                 and shading.DIMMEST < shading.floor(-10.0) < shading.floor(0.0)
                 < shading.floor(0.3) < shading.floor(shading.DIMMEST + shading.KNEE))

    classes = bytearray([1] * 100)
    heat_a = [1.0 + 2.0 * i / 99.0 for i in range(100)]
    heat_b = [h + 3.0 for h in heat_a]
    persist = {}
    lo_a, hi_a = shading.expose(heat_a, classes, persist)
    lo_b, hi_b = shading.expose(heat_b, classes, persist)
    raw_lo, raw_hi = shading.expose(heat_b, classes)
    report.check('the exposure follows a jump a third of the way a frame',
                 abs((lo_b - lo_a) - shading.EXPOSE_FOLLOW * (raw_lo - lo_a)) < 1e-9
                 and hi_a < hi_b < raw_hi,
                 '%.2f -> %.2f toward %.2f' % (lo_a, lo_b, raw_lo))

    # The shipped board at the attitude page's size, at the attitude the
    # stand-in reports - `(i, j, k, real)`, rpy -5.6, +2.8, -0.6: a board lying
    # on a bench.
    q = (-0.0489, 0.0245, -0.0036, 0.9984)
    width, height, zoom = 78, 30, 0.88
    _edges, solid = w.model(zoom, 0)
    pts = solid[0]
    reach = max(math.sqrt(pts[3 * i] ** 2 + pts[3 * i + 1] ** 2
                          + pts[3 * i + 2] ** 2)
                for i in range(len(pts) // 3))
    cam = engine.camera(width, height, reach, distance=3.2, zoom=zoom,
                        tip=w.CAMERA_TIP, lift=orientation.LIFT)
    m = engine.multiply(cam['view'], orientation.matrix(q))
    buf, coverage, reached, classes, levels, bare, seed = w.cell_stages(
        solid, m, cam, None, True, False)
    if classes is None:
        raise AssertionError('no classes came back')
    grid = [[' '] * width for _ in range(height)]
    tone: list = [[None] * width for _ in range(height)]
    heat = [0.0] * (width * height)
    shading.glow(grid, tone, classes, levels, bare, seed, coverage, width=width,
                  height=height, colour=True, cam=cam, buf=buf, heat_out=heat)
    shading.dots(grid, heat, classes, coverage, width, height,
                  shading.expose(heat, classes), reached=reached)
    w.rim(grid, tone, classes, reached, heat, width, height, colour=True)
    face = [grid[i // width][i % width] for i in range(width * height)
            if classes[i]]
    report.check('no lit cell carries a background: the ink is the '
                 'foreground alone',
                 all(isinstance(tone[i // width][i % width], tuple)
                     and len(tone[i // width][i % width]) == 3
                     for i in range(width * height) if classes[i]))
    counts = [bin(ord(g) - raster.BRAILLE).count('1') for g in face]
    hist = collections.Counter(counts)
    mean = sum(counts) / float(8 * len(face))
    # The density window, from the bench's screenshot: in the terminal the
    # glyph box is narrower than the cell, and past about three dots in ten
    # every cell reads as a brick.
    report.check('the shipped board at the page\'s size is scanlines, not '
                 'a wall: the face sits inside the density window, no '
                 'cell is blank, and whole and broken lines both occur',
                 floor - 0.03 <= mean <= ceil + 0.05 and hist[0] == 0
                 and hist[4] and (hist[2] or hist[3]),
                 '%.2f lit, %s' % (mean, ' '.join(
                     '%d:%d' % (r, hist[r]) for r in range(0, 9))))
    # Near-whole scanlines on two rows of four: the face's own alphabet is the
    # handful of patterns those rows make, plus the rim's lines.
    report.check('and it wears more glyphs than a carpet of one',
                 len(set(face)) >= 8, '%d distinct' % len(set(face)))

    def luma(rgb):
        return 0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]

    rim, spilled, edge, inside = 0, 0, [], []
    for i in range(width * height):
        if not classes[i]:
            continue
        cell = tone[i // width][i % width]
        if reached[i] in (0, 0xFF):
            inside.append(luma(cell))
            continue
        rim += 1
        edge.append(luma(cell))
        mask = ord(grid[i // width][i % width]) - raster.BRAILLE
        spilled += bin(mask & ~reached[i] & 0xFF).count('1')
    edge.sort()
    inside.sort()
    report.check('no dot past the rim: every dot of a part-covered cell is '
                 'one the model reaches',
                 rim > 0 and spilled == 0,
                 '%d spilled over %d rim cells' % (spilled, rim))
    report.check('and the rim is a line of light, brighter than the face',
                 edge and inside
                 and edge[len(edge) // 2] > inside[len(inside) // 2],
                 'rim %.0f against face %.0f luma'
                 % (edge[len(edge) // 2], inside[len(inside) // 2]))


def test_triad(report):
    """The board's axes in the corner: each lettered once, X right and
    Y up at rest, and a quarter turn about Z puts X where Y was."""
    def letters(q):
        text = wireframe.render(q, 60, 20, zoom=1.0, colour=False,
                                horizon=False, triad=True)
        found = {}
        for r, line in enumerate(text.split('\n')):
            for c, ch in enumerate(line):
                if ch in 'XYZ':
                    found.setdefault(ch, []).append((c, r))
        return found

    rest = letters((0.0, 0.0, 0.0, 1.0))
    report.check('triad: X, Y and Z each lettered once at rest',
                 sorted(rest) == ['X', 'Y', 'Z']
                 and all(len(v) == 1 for v in rest.values()), str(rest))
    # Reach 4 at 20 rows (the floor), so in a 60-column frame the origin sits
    # at column 54, row 3 - flush into the upper right, see _triad.
    ox, oy = 54, 3
    x_at = rest.get('X', [(0, 0)])[0]
    y_at = rest.get('Y', [(0, 99)])[0]
    report.check('triad: at rest X points right and Y up',
                 x_at[0] > ox and y_at[1] < oy, '%s %s' % (x_at, y_at))
    half = math.sqrt(0.5)
    turned = letters((0.0, 0.0, half, half))        # a quarter turn about Z
    report.check('triad: a quarter turn about Z puts X where Y was',
                 turned.get('X') == rest.get('Y'),
                 '%s vs %s' % (turned.get('X'), rest.get('Y')))


def test_steady(report):
    """Three frames vote: a frame that differs from both its neighbours
    is outvoted, a change that stays shows one frame late and stays."""
    def draw(q, persist=None):
        return wireframe.render(q, 60, 20, zoom=1.0, colour=False,
                                horizon=False, persist=persist)

    a = (0.0, 0.0, 0.0, 1.0)
    b = (0.0, 0.0, math.sin(math.radians(2.0)), math.cos(math.radians(2.0)))
    fresh_a, fresh_b = draw(a), draw(b)
    state = {}
    draw(a, state)
    draw(b, state)
    report.check('steady: a one-frame blink is outvoted by its neighbours',
                 draw(a, state) == fresh_a, 'the blink showed')
    state = {}
    draw(a, state)
    draw(a, state)
    report.check('steady: a change shows one frame late',
                 draw(b, state) == fresh_a, 'shown at once')
    report.check('steady: and then stays',
                 draw(b, state) == fresh_b, 'not shown')


def test_the_face_is_held_while_the_pose_holds(report):
    """At rest the face is replayed from `persist` and only the ground is
    drawn: no raster, no shading, no outline.
    """
    calls, rasters = [], []
    real, real_cells = paint.painted, wireframe.cell_stages

    def counted(*args, **kwargs):
        calls.append(1)
        return real(*args, **kwargs)

    def counted_cells(*args, **kwargs):
        rasters.append(1)
        return real_cells(*args, **kwargs)

    q = (0.05, 0.02, 0.0, 0.998)
    state = {}
    paint.painted, wireframe.cell_stages = counted, counted_cells
    try:
        shown = [wireframe.render(q, 60, 20, zoom=1.0, colour=True,
                                  persist=state, scroll=0.0)
                 for _ in range(wireframe.FACE_SETTLE + 1)]
        drawn, rastered = len(calls), len(rasters)
        held = wireframe.render(q, 60, 20, zoom=1.0, colour=True,
                                persist=state, scroll=0.0)
        # The vote shows a change a frame late: the second frame at the new scroll.
        moved = [wireframe.render(q, 60, 20, zoom=1.0, colour=True, persist=state,
                                  scroll=0.7) for _ in range(2)][-1]
        after_hold = len(calls)
        turned = wireframe.render((0.3, 0.02, 0.0, 0.95), 60, 20, zoom=1.0,
                                  colour=True, persist=state, scroll=0.7)
        after_turn, face = len(calls), dict(state['face'])
        turned = wireframe.render((0.3, 0.02, 0.0, 0.95), 60, 20, zoom=1.0,
                                  colour=True, persist=state, scroll=0.7)
    finally:
        paint.painted, wireframe.cell_stages = real, real_cells

    report.check('a new pose is drawn in full FACE_SETTLE + 1 times',
                 drawn == wireframe.FACE_SETTLE + 1, '%d drawings' % drawn)
    report.check('from ONE raster: the cells are kept while the pose '
                 'settles and only the exposure moves', rastered == 1,
                 '%d rasters' % rastered)
    report.check('then held: two more frames at the same pose cost no '
                 'drawing', after_hold == drawn,
                 '%d drawings' % (after_hold - drawn))
    report.check('and the held frame is the drawn one, cell for cell',
                 held == shown[-1], 'differs')
    report.check('the ground still moves under the held face',
                 moved != held, 'the same picture')
    report.check('a turned board is drawn again',
                 after_turn == drawn + 1 and turned != moved,
                 '%d drawings' % (after_turn - drawn))
    report.check('and the cache is one entry, keyed by everything the '
                 'face depends on',
                 face['settles'] == 0 and face['key'][:2] == (60, 20), str(face['key']))


def test_the_crew_paints_one_pose_behind(report):
    """With `ahead`, a crew and `persist`, a moving board is painted one
    pose behind the one asked for - the crew rastering the newest while
    the previous is painted - and every picture is the one the
    synchronous path draws, a frame later.
    """
    rest = (0.05, 0.02, 0.0, 0.998)
    turn = [(0.05 + 0.04 * k, 0.02, 0.01 * k, 0.998) for k in range(1, 5)]
    asked = [rest] * 3 + turn + [turn[-1]] * 3
    pool = crewmod.Crew(wireframe.lods(), art=shading.face_art(), workers=4)
    try:
        sync, ahead = {}, {}
        s = [wireframe.render(q, 60, 20, zoom=1.0, colour=True, crew=pool,
                              persist=sync, scroll=0.0) for q in asked]
        a = [wireframe.render(q, 60, 20, zoom=1.0, colour=True, crew=pool,
                              persist=ahead, scroll=0.0, ahead=True)
             for q in asked]
        drained = ahead.get('flight') is None and pool.pending == 0
    finally:
        pool.close()
    report.check('at rest the two paths draw the same frames',
                 a[:3] == s[:3], 'differ')
    report.check('the frame the lag begins on is the held picture',
                 a[3] == s[2], 'differs')
    report.check('from then on every picture is the sync path\'s, one '
                 'frame later - through the turn and the rest after it',
                 all(a[i] == s[i - 1] for i in range(4, len(asked))),
                 str([i for i in range(4, len(asked)) if a[i] != s[i - 1]]))
    report.check('and a rest drains the crew: nothing in flight',
                 drained, str(ahead.get('flight')))
    # The steady vote shows the previous frame's glyphs, so the turn's first
    # picture still looks like the rest: count from the second.
    report.check('the pictures moved: the turn was drawn, not held',
                 len(set(s[3:8])) == 5, '%d distinct' % len(set(s[3:8])))
