"""Ground scroll, approach corridor, craft fly-bys, braille ladder and gynoid raster checks."""
import math

from coaxial.draw import braille
from coaxial.graphics import engine, ground, ground_fan, raster, shading, wireframe


def test_scroll(report):
    """The ground moves: a quarter spacing on, every rung sits nearer
    the camera - lower on the screen - and the backdrop differs."""
    cam = engine.camera(60, 20, 1.5, distance=3.2, zoom=1.0,
                        tip=wireframe.CAMERA_TIP)
    static = ground_fan.ground_static(60, 20, 3.2, cam['view'])
    before = ground.rungs_at(static, 0.0)
    after = ground.rungs_at(static, 0.25)
    report.check('scroll: a quarter spacing on, every rung is nearer',
                 len(before) == len(after)
                 and all(b[0] < a[0] for b, a in zip(before, after)),
                 '%d rungs' % len(before))
    report.check('scroll: the backdrop differs between the two phases',
                 ground.backdrop(60, 20, 3.2, cam['view'], 0.0)
                 != ground.backdrop(60, 20, 3.2, cam['view'], 0.25),
                 'the same')
    # A step is under half a dot row for every rung on screen: measured 0.105
    # rows at 108x44 and 150x44, 0.048 at 60x20 - a rung slides
    # rather than jumps.
    a = ground.rungs_at(static, 0.0)
    b = ground.rungs_at(static, 1.0 / ground.RUNG_STEPS)
    moved = max(y1 - y0 for (y0, *_), (y1, *_) in zip(a, b)
                if static['hrow'] <= y0 < 20)
    report.check('scroll: one step moves a rung on screen under half a '
                 'dot row', 0.0 < moved < 0.125, '%.3f rows' % moved)


def test_approach(report):
    """The approach: gates down a bending path, moving with the floor; the scene rolled by
    the bank; the HUD reading the flight - its heading, its clock."""
    from coaxial.graphics import approach, craft
    cam = engine.camera(60, 20, 1.5, distance=3.2, zoom=1.0, tip=wireframe.CAMERA_TIP)
    static = ground_fan.ground_static(60, 20, 3.2, cam['view'])
    gates = [approach.corridor(static, 60, 20, travel, 0.03, None, ground.segment)
             for travel in (0.0, 0.5)]
    inks = {rgb for _mask, rgb in gates[0].values()}
    report.check('approach: the gates are amber, the one about to pass green; they move',
                 gates[0] and gates[0] != gates[1]
                 and all(r >= b or g > r for r, g, b in inks), '%d cells' % len(gates[0]))
    passing = approach.corridor(static, 60, 20, approach.GATE_EVERY - 0.2, 0.0, None,
                                ground.segment)
    report.check('approach: the gate about to be passed is cleared green',
                 any(g > r and g > b for _mask, (r, g, b) in passing.values()))
    passes = [t / 4.0 for t in range(4 * 600) if craft.craft(60, 20, t / 4.0)]
    report.check('approach: the craft passes rarely, the first at once',
                 passes and passes[0] < 5.0 and len(passes) < 0.12 * 4 * 600,
                 '%d of %d quarter-seconds, first at %s s' % (len(passes), 4 * 600,
                                                              passes[0] if passes else '-'))
    # The board's bound at 116x46, bare and framed: every attitude inside this circle.
    kind = {t: now[3] for t, now in zip(passes, map(craft.under_way, passes)) if now}
    report.check('approach: corner passes and fly-bys both come',
                 set(kind.values()) == {'corner', 'by'}, set(kind.values()))
    for board in ((58.0, 20.24, 53.6), (58.0, 23.0, 53.6)):
        drawn = {t: craft.craft(116, 46, t, board) for t in passes}
        marks = [craft.marker(116, 46, t, board)[0] for t in passes]
        near = [divmod(at, 116) for cells in drawn.values() for at in cells] + [
            (r, c + i) for corners in marks for r, c, text in corners for i in range(len(text))]
        near = [(r, c) for r, c in near
                if math.hypot(c + 0.5 - board[0], (r + 0.5 - board[1]) * 2.0)
                < board[2] + craft.CLEAR - 1.0]
        corner = [cells for t, cells in drawn.items() if kind[t] == 'corner']
        by = [cells for t, cells in drawn.items() if kind[t] == 'by']
        report.check('approach: with the board filling the frame (bound %s) both kinds come, '
                     'the corner gripped by its marker, none of them on the board at any '
                     'attitude' % (board,), all(corner) and any(by) and any(
                         craft.marker(116, 46, t, board)[1] for t in passes) and not near,
                     '%d of %d corner frames and %d of %d fly-by frames drawn, %d cells inside '
                     'the bound' % (sum(1 for d in corner if d), len(corner),
                                    sum(1 for d in by if d), len(by), len(near)))
    sides = {now[2] for now in map(craft.under_way, passes) if now}
    report.check('approach: its passes come from both sides', sides == {1.0, -1.0}, sides)
    straight = approach.corridor(static, 60, 20, 0.0, 0.0, None, ground.segment)
    report.check('approach: the curvature bends the corridor', straight != gates[0])
    left, right = (approach.corridor(static, 60, 20, 0.0, 0.0, None, ground.segment,
                                     search=(way, 0.0)) for way in (-1.0, 1.0))
    look = approach.LOOK
    held = [approach.flight(look + approach.SLIDE[1] + f * (look - approach.SLIDE[1]) * 0.9)
            ['search'] for f in (0.0, 0.5, 1.0)]
    sites = {tuple(round(v, 6) for v in approach.flight((j + 0.99) * look)['search'])
             for j in range(12)}
    report.check('approach: the corridor sweeps for a site - slides to one each LOOK, holds it',
                 left != right and held[0] == held[1] == held[2] and len(sites) == 12,
                 '%d sites' % len(sites))
    rise = [q / 20.0 for q, now in ((q, craft.under_way(q / 20.0)) for q in range(20 * 60))
            if now and now[3] == 'by']
    beam, off = 0, 0.0
    for q in rise[len(rise) // 3:2 * len(rise) // 3]:
        pose = craft.pose(116, 46, q, None) or {}
        h = pose['heading']
        for at, (_mask, _rgb, body) in craft.craft(116, 46, q).items():
            if not body:
                r, c = divmod(at, 116)
                dx, dy = c + 0.5 - pose['x'], (r + 0.5 - pose['y']) * 2.0
                off = max(off, abs(-dx * math.sin(h) + dy * math.cos(h)))
                beam += 1
    report.check('approach: the riser burns a jet dead straight back along its axis',
                 rise and beam and off < 1.2, '%d cells, %.2f columns off its axis' % (beam, off))
    flown = [approach.flight(q / 4.0) for q in range(4 * 600)]
    banks = [fl['bank'] for fl in flown]
    level = [len(run) for run in ''.join('0' if b == 0.0 else '1' for b in banks).split('1')
             if len(run) >= 4 * approach.HOLD[0]]
    report.check('approach: the flight turns both ways and levels out between, holding each; '
                 'it banks BANK at full bend, into it',
                 max(banks) > 0.3 * approach.BANK and min(banks) < -0.3 * approach.BANK
                 and len(level) >= 10 and all(
                     abs(fl['bank'] - approach.BANK * fl['curve'] / approach.CURVE) < 1e-9
                     and abs(fl['bank']) <= approach.BANK + 1e-9 for fl in flown),
                 '%d level stretches, bank %.1f..%.1f' % (len(level), min(banks), max(banks)))
    steps = [abs((b['heading'] - a['heading'] + 180.0) % 360.0 - 180.0
                 - approach.TURN * (a['curve'] + b['curve']) / 2.0 / approach.CURVE * 0.25)
             for a, b in zip(flown, flown[1:])]
    report.check('approach: the heading turns TURN a second at full bend, not level',
                 max(steps) < 0.05, '%.4f deg off' % max(steps))
    fl = flown[banks.index(max(banks))]
    roll = approach.roller(fl, 60, 20, static)
    x, y = roll(50.0, 10.0)
    report.check('approach: banked right the scene rolls against it',
                 y < 10.0 and fl['curve'] > 0.0, '(%.2f, %.2f)' % (x, y))
    art = wireframe.render((0.0, 0.0, 0.0, 1.0), 90, 30, colour=False, scroll=12.5,
                           approach=True)
    heading = approach.flight(12.5)['heading']
    report.check('approach: the heading tape reads the flight, the clock the scroll',
                 '<%03d>' % (int(round(heading)) % 360) in art and 'T+00:12.5' in art,
                 art.splitlines()[2].strip())


def test_the_approach_at_its_edges(report):
    """What the approach and the craft do off their usual ground: a sky too low for a star,
    text outside the grid, a frame too small for the HUD, a corner with no room."""
    from coaxial.graphics import approach, craft
    report.check('no star under a sky that leaves no room over the horizon',
                 approach.stars({'sky': lambda x: 1.0}, 60, 20, 5.0) == {})
    grid, tone = [[' '] * 10 for _ in range(3)], [[None] * 10 for _ in range(3)]
    approach.put(grid, tone, 7, 0, 'text', None)
    approach.put(grid, tone, -1, 0, 'text', None)
    report.check('text off the grid is not written', all(c == ' ' for row in grid for c in row))
    small = [[' '] * 30 for _ in range(10)]
    approach.hud(small, [[None] * 30 for _ in range(10)], [0.0] * 300, 30, 10,
                 approach.flight(1.0), None, scroll=1.0, gates=0, box=None, colour=True)
    craft.draw(small, [[None] * 30 for _ in range(10)], [0.0] * 300, 30, 10, craft.FIRST + 1.0,
               True)
    report.check('a frame under 40 x 14 gets no HUD and no craft',
                 all(c == ' ' for row in small for c in row))
    filled = (58.0, 23.0, 80.0)
    report.check('a corner the bound leaves no room in has no pass drawn',
                 craft.arc_radius(116, 46, 1.0, filled) == 0.0
                 and craft.pose(116, 46, craft.FIRST + 1.0, filled) is None
                 and craft.craft(116, 46, craft.FIRST + 1.0, filled) == {})


def test_nothing_on_the_board(report):
    """At the view's own zoom (1.44 x 0.88, 116 x 46), over a tumbling board and the whole
    first craft pass, the HUD and the craft leave every cell of the board as it was drawn."""
    from coaxial.draw.orientation import normalise
    from coaxial.graphics import approach, craft
    touched, seen = [], []

    def spied(real, looks):
        def spy(grid, tone, buf, width, height, *rest, **named):
            before = [row[:] for row in grid]
            real(grid, tone, buf, width, height, *rest, **named)
            touched.extend((r, c) for r in range(height) for c in range(width)
                           if buf[r * width + c] and grid[r][c] != before[r][c])
            if looks:
                seen.append(any(ink == craft.GLASS for row in tone for ink in row))
        return spy
    real = approach.hud, craft.draw
    approach.hud, craft.draw = spied(real[0], False), spied(real[1], True)
    try:
        for n in range(28):
            q = normalise((0.25 * math.sin(n * 0.4), 0.2 * math.cos(n * 0.3),
                           0.15 * math.sin(n * 0.25), 1.0))
            wireframe.render(q, 116, 46, zoom=1.44 * 0.88, colour=True,
                             scroll=craft.FIRST + n * 0.15, approach=True)
    finally:
        approach.hud, craft.draw = real
    report.check('the craft flies its first pass in the view as the view draws it',
                 any(seen), '%d of %d frames' % (sum(seen), len(seen)))
    report.check('and neither it nor the HUD lands on the board, tumbling or not',
                 not touched, '%d cells, first %s' % (len(touched), touched[:3]))


def test_fan_lines(report):
    """A ground line is its supercover - every dot it passes through, a
    chain of touching dots.
    """
    lit = set()

    def dot(fx, fy, _depth, _k):
        lit.add((int(fx * 2.0), int(fy * 4.0)))
    # from dot (0, 0) to dot (6, 7), crossing six columns and seven rows, none
    # at a corner: 1 + 6 + 7 dots
    ground.segment(dot, (0.3, 0.1, 1.0), 3.2, 1.9, 2.0, 0)
    report.check('fan: a segment lights every dot it crosses',
                 len(lit) == 14, '%d dots' % len(lit))
    report.check('fan: no dot off the line',
                 all(0 <= a <= 6 and 0 <= b <= 7 for a, b in lit),
                 str(sorted(lit)))
    chained = all(any((a + da, b + db) in lit
                      for da, db in ((1, 0), (-1, 0), (0, 1), (0, -1)))
                  for a, b in lit)
    report.check('fan: every dot touches another along or across',
                 chained, str(sorted(lit)))
    lit.clear()
    ground.segment(dot, (0.3, 0.1, 1.0), 0.3, 0.1, 1.0, 0)
    report.check('fan: a segment of no length is one dot',
                 lit == {(0, 0)}, str(sorted(lit)))


def test_backdrop_cache(report):
    """The backdrop cache holds BACKDROPS_KEPT steps and then starts
    over - two window sizes' worth at 96 steps a spacing - so a session
    that resizes does not keep every size it ever had."""
    cam = engine.camera(60, 20, 1.5, distance=3.2, zoom=1.0,
                        tip=wireframe.CAMERA_TIP)
    kept = ground.BACKDROPS_KEPT
    ground.BACKDROPS_KEPT = 4
    ground.BACKDROP.clear()
    try:
        for s in range(4):
            ground.backdrop(60, 20, 3.2, cam['view'],
                             s / ground.RUNG_STEPS)
        full = len(ground.BACKDROP)
        ground.backdrop(60, 20, 3.2, cam['view'],
                         4.0 / ground.RUNG_STEPS)
        after = len(ground.BACKDROP)
    finally:
        ground.BACKDROPS_KEPT = kept
    report.check('backdrop: the cache fills to the cap', full == 4,
                 str(full))
    report.check('backdrop: the step past the cap starts it over',
                 after == 1, str(after))


def test_ladder(report):
    """The tone ladder: every pattern in U+2800, bucketed by dot count."""
    rows = raster.SHADE
    report.check('nine rungs, blank to all eight dots', len(rows) == 9,
                 str([len(r) for r in rows]))
    report.check('every pattern in the block, once',
                 len({c for r in rows for c in r}) == 256
                 and sum(len(r) for r in rows) == 256,
                 '%d distinct of %d'
                 % (len({c for r in rows for c in r}),
                    sum(len(r) for r in rows)))
    report.check('a rung holds the patterns with that many dots',
                 all(all(bin(ord(c) - raster.BRAILLE).count('1') == rung
                         for c in row) for rung, row in enumerate(rows)))
    report.check('each rung is ordered smoothest first',
                 raster.spread(ord(rows[4][0]) - raster.BRAILLE)
                 < raster.spread(ord(rows[4][-1]) - raster.BRAILLE),
                 '%s then %s' % (rows[4][0], rows[4][-1]))
    report.check('a drawn cell is never blank, however dark',
                 shading.pattern(0, 0.0) != rows[0][0]
                 and shading.pattern(-3, 0.9) != rows[0][0])
    report.check('and never past the top',
                 shading.pattern(99, 0.0) == rows[8][0])

    phases = {shading.pattern(6, i / 32.0) for i in range(32)}
    report.check('a rung is one pattern whatever the phase',
                 phases == {rows[6][0]}, ''.join(sorted(phases)))

    # The mono ladder is the class scale, spread and in the exporter's own
    # order: his ' ', '.' and ':' rank the same way, only further apart,
    # because one rung between the two glyphs a picture is made of is the
    # carpet this replaces.
    dots = [bin(ord(shading.mono(float(c))) - raster.BRAILLE).count('1')
            for c in (0, 1, 2)]
    # Two and four, near the exporter's own luma; six read as a slab.
    report.check('mono keeps the exporter\'s ordering at his weight',
                 dots == [1, 2, 4], str(dots))


def test_the_alphabet(report):
    """`coaxial.draw.braille`: the whole block, and the words to ask for one."""
    b = braille
    report.check('all 256 patterns, in order',
                 len(b.ALL) == 256 and len(set(b.ALL)) == 256
                 and b.ALL[0] == chr(0x2800) and b.ALL[255] == chr(0x28FF))
    report.check('what is read back is what was drawn',
                 all(b.glyph(b.lit(c)) == c for c in b.ALL))

    report.check('a run is a horizontal on its dot row',
                 b.RUN == ('\u2809', '\u2812', '\u2824', '\u28c0'),
                 ''.join(b.RUN))
    report.check('a fall is a column in its own lane',
                 b.FALL == ('\u2847', '\u28b8'), ''.join(b.FALL))

    # A corner the line ends at is a hook; one it falls through reaches the
    # cell's floor or it breaks against the row below.
    report.check('a hook stops two dots along',
                 (b.corner(1, 0), b.corner(1, 1)) == ('\u2816', '\u2832'),
                 b.corner(1, 0) + b.corner(1, 1))
    report.check('and carrying on reaches the floor',
                 (b.corner(1, 0, through=True),
                  b.corner(1, 1, through=True)) == ('\u2856', '\u28b2'),
                 b.corner(1, 0, through=True)
                 + b.corner(1, 1, through=True))
    # The same turn the other way: a run on dot row 2 climbing to the cell's
    # top in the far lane, for a leader that rises to what it names.
    report.check('a corner turning up mirrors one turning down',
                 b.corner(2, 1, up=True, through=True) == '\u283c',
                 b.corner(2, 1, up=True, through=True))
    report.check('a dot off the cell is not drawn',
                 b.glyph([(9, 9), (0, 0)]) == b.glyph([(0, 0)]))


def test_the_gynoid(report):
    """The robot stands on the floor at its height, a stride shows, and its dots are the same
    cells on the GPU as splatted here - where a card answers."""
    from coaxial.graphics import card, gpu, gynoid
    from machine.body import figure
    body = gynoid.body()
    stride = dict(figure.stand(), left_hip=-22.0, right_hip=16.0)   # the robot's left leg ahead
    still, _normals = body.pose(figure.stand())
    report.check('gynoid: its soles on the floor, 1.60 to 1.75 m tall',
                 abs(still[:, 1].min()) < 1e-9 and 1.60 < still[:, 1].max() < 1.75,
                 '%.3f m' % still[:, 1].max())
    feet = [i for i, part in enumerate(body.parts) if part[0] in ('left_foot', 'right_foot')]
    walking, _normals = body.pose(stride)
    reach = [walking[slice(*body.spans[i]), 2].mean() for i in feet]
    report.check('gynoid: as a foot lands the feet are a step apart, the left ahead',
                 reach[0] - reach[1] > 0.3, '%.2f m' % (reach[0] - reach[1]))
    here = gynoid.render(stride, 48, 22, colour=False)
    report.check('gynoid: drawn here, 22 lines of 48 cells, its dots in them',
                 len(here) == 22 and all(len(line) == 48 for line in here)
                 and sum(ch not in ' ' for line in here for ch in line) > 100,
                 sum(ch not in ' ' for line in here for ch in line))
    found = card.adapter()
    if found is None:
        report.skip('gynoid: the card lights the cells the splat does', 'no card here - drawn by this process alone')
        return
    with gpu.LitRaster(found=found) as lr:
        there = gynoid.render(stride, 48, 22, colour=False, lit=lr)
    a = {(r, c) for r, line in enumerate(here) for c, ch in enumerate(line) if ch != ' '}
    b = {(r, c) for r, line in enumerate(there) for c, ch in enumerate(line) if ch != ' '}
    report.check('gynoid: the card lights the cells the splat does (Jaccard over 0.8)',
                 len(a & b) > 0.8 * len(a | b), '%.2f of %d' % (len(a & b) / len(a | b),
                                                                len(a | b)))
