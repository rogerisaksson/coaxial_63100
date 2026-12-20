"""The picture in the viewport's corner: its frame, the eyes' labels, the quad's gimbal camera.

The atlas's leaves in panels on its viewport with it."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report, typed


def test_the_robots_eyes_picture_is_framed(report):
    """The picture in the viewport's corner (`coaxial.graphics.inset`): the instruments'
    frame whole round it - four corners, its title in the top edge, its note in the bottom one
    -, each hull's kind a label on it, none over another; nothing where the viewport has no
    room."""
    import numpy as np
    from coaxial.graphics import callouts, inset
    from machine.eyes import sight
    wide, rows = sight.VIEW
    thumb = np.full((rows, wide, 3), 90, np.uint8)
    # the robot's picture's pixels (`stereo.W` x `stereo.H`): the hulls laid on a 320 x 240 one, scaled to its
    # own
    s = sight.W / 320.0
    px = lambda pts: [(round(x * s), round(y * s)) for x, y in pts]
    box = px([(40, 60), (200, 60), (200, 200), (40, 200)])
    hulls = [('wall', sight.INK['wall'], [(0, 0), (sight.W - 1, 0), (sight.W - 1, sight.H - 1), (0, sight.H - 1)]),
             ('chair', sight.INK['chair'], box), ('table', sight.INK['table'], box),
             ('lamp', sight.INK['lamp'], px([(42, 62), (120, 62), (120, 120), (42, 120)]))]
    cells = inset.eyes((thumb, hulls), 120, 40)
    text = {at: chr(code) for at, (code, _key) in cells.items()}
    top, left = min(r for r, _c in cells), min(c for _r, c in cells)
    bottom, right = max(r for r, _c in cells), max(c for _r, c in cells)
    corners = ''.join(text[at] for at in ((top, left), (top, right), (bottom, left),
                                          (bottom, right)))
    edges = [''.join(text[(r, c)] for c in range(left, right + 1)) for r in (top, bottom)]
    sides = {text[(r, c)] for r in range(top + 1, bottom) for c in (left, right)}
    frame = callouts.packed(callouts.FRAME_INK)
    report.check('the instruments\' frame whole round the picture, in their ink',
                 corners == callouts.FRAME_CORNERS and sides == {'\u2502'}
                 and bottom - top == rows // 2 + 1 and right - left == wide + 1
                 and all(cells[at][1] == frame for at in ((top, left), (bottom, right),
                                                          (top + 1, left), (top + 1, right))),
                 '%s, %d by %d cells' % (corners, right - left + 1, bottom - top + 1))
    report.check('its title in the top edge, what the robot has told in the bottom one',
                 inset.EYES in edges[0] and '%d told' % len(hulls) in edges[1], ' | '.join(edges))
    inside = [''.join(text[(r, c)] if text[(r, c)] != '\u2580' else ' '
                      for c in range(left + 1, right)) for r in range(top + 1, bottom)]
    words = ' '.join(inside).split()
    report.check('each hull\'s kind a label on the picture, none over another',
                 sorted(words) == sorted(kind for kind, _ink, _hull in hulls), ' '.join(words))
    report.check('nothing where the viewport has no room for it',
                 not inset.eyes((thumb, hulls), wide + 1, 40)
                 and not inset.eyes((thumb, hulls), 120, rows // 2 + 1))


def test_its_camera_rides_a_gimbal(report):
    """The carried camera (`machine.aircraft.gimbal`, `coaxial.graphics.onboard`): its sight comes
    round to the way the frame goes; leant under way it looks into the lean and rolls a share
    of it, MOST at the most - at rest neither, on its back its own -, its tilt within its
    axis' ends; in the picture the horizon one row from edge to edge at rest and leant as the
    sight is rolled under way, the gate flown to next in its ink on the course and not off
    it; C takes the picture away and gives it back."""
    from coaxial.graphics import onboard, scenery, shapes
    from coaxial.graphics.lit import project
    from coaxial.graphics.raster import DOTS_Y
    from machine.aircraft import gimbal, grounds
    from terminal.views import show_quad
    from terminal.views.quad import keys
    level = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    rolled = shapes.turn_about('z', 80.0).tolist()
    over = shapes.turn_about('z', 180.0).tolist()

    def flown(turn, vel, aim=gimbal.REST, seconds=3.0):
        for _ in range(int(seconds / 0.01)):
            aim = gimbal.step(aim, turn, vel, 0.01)
        return aim
    along, across = (0.0, 0.0, 12.0), (12.0, 0.0, 0.0)
    flat, side = flown(level, along), flown(rolled, along)
    banked = [flown(shapes.turn_about('z', deg).tolist(), along) for deg in (30.0, -30.0)]
    lean = math.radians(30.0) * 12.0 / (12.0 + gimbal.LEAN_M_S)
    report.check('level on its way the sight is its way\'s, unrolled; leant 30 degrees it looks '
                 'into the lean and rolls a share of it, either way alike',
                 abs(flat[0]) < 1e-6 and flat[2] == 0.0
                 and abs(abs(banked[0][2]) - gimbal.LEAN * lean) < 1e-3
                 and banked[0][0] * banked[0][2] > 0.0 and abs(banked[0][0]) > math.radians(15.0)
                 and math.dist(banked[0], (-banked[1][0], banked[1][1], -banked[1][2])) < 1e-6,
                 'pan %+.1f and roll %+.1f deg, %+.1f and %+.1f the other way' % tuple(
                     math.degrees(a) for a in (banked[0][0], banked[0][2], banked[1][0],
                                               banked[1][2])))
    still = flown(rolled, (0.0, 0.0, 0.0))
    report.check('rolled 80 degrees: under way no further than its most, at rest not at all',
                 abs(abs(side[2]) - gimbal.LEAN * math.radians(80.0) * 0.8) < 1e-3
                 and abs(side[0]) <= gimbal.MOST + 1e-9 and still[2] == 0.0,
                 'pan %+.1f and roll %+.1f deg under way, roll %+.1f at rest' % tuple(
                     math.degrees(a) for a in (side[0], side[2], still[2])))
    turned = flown(level, across, flat)
    report.check('its way turned 90 degrees, the sight comes round to it',
                 abs(math.degrees(turned[0]) - 90.0) < 1.0, '%+.1f deg' % math.degrees(turned[0]))
    kept = flown(over, (0.0, 0.0, 0.0), turned)
    report.check('on its back at rest the pan keeps its own',
                 abs(kept[0] - turned[0]) < 1e-9, '%+.1f deg' % math.degrees(kept[0]))
    up, down = flown(level, (0.0, 30.0, 0.0)), flown(level, (0.0, -30.0, 0.0))
    report.check('straight up and straight down the tilt stands at its axis\' ends',
                 abs(up[1] - gimbal.TILTS[1]) < 1e-3 and abs(down[1] - gimbal.TILTS[0]) < 1e-3,
                 '%+.0f and %+.0f deg' % (math.degrees(up[1]), math.degrees(down[1])))
    eye = gimbal.lens((0.0, 6.0, 0.0), rolled)
    far = [(600.0 * math.sin(a), 0.0, 600.0 * math.cos(a)) for a in (-0.6, 0.0, 0.6)]
    _sx, sy, _w = project(far, *onboard.sight(eye, still)[:1], onboard.lens(),
                          onboard.sight(eye, still)[1])
    blue = [tone[2] for tone in onboard.air(still[1])[:, onboard.WIDE // 2].tolist()]
    sky = max(range(1, len(blue)), key=lambda k: blue[k - 1] - blue[k])
    report.check('at rest the horizon one row of the picture from edge to edge, the sky over it',
                 max(sy) - min(sy) < 0.5 and abs(sky - sum(sy) / len(sy) / DOTS_Y) <= 1.0,
                 'far ground at dot rows %s, the air turns to ground at row %d' % (
                     ' '.join('%.1f' % y for y in sy), sky))
    ahead = (0.0, still[1], side[2])
    lx, ly, _w = project(far, onboard.sight(eye, ahead)[0], onboard.lens(),
                         onboard.sight(eye, ahead)[1])
    slope = (ly[2] - ly[0]) / (lx[2] - lx[0])
    air = onboard.air(ahead[1], ahead[2])
    seen = [max(range(1, onboard.HIGH), key=lambda k: air[k - 1, c, 2] - air[k, c, 2])
            for c in (2, onboard.WIDE - 3)]
    report.check('rolled, the horizon leans as much across the picture, and its air with it',
                 abs(abs(slope) - math.tan(abs(side[2]))) < 0.02
                 and (seen[1] - seen[0]) * slope > 0.0,
                 'the far ground %.2f dot rows a column for a roll of %.1f deg; the air turns '
                 'to ground at rows %d and %d, left and right' % (
                     slope, math.degrees(side[2]), seen[0], seen[1]))
    gate = 1
    x, y, z = grounds.GATES[gate][:3]

    def inked(body, ink):
        want = (ink[0] << 16) | (ink[1] << 8) | ink[2]
        return sum(1 for row in body for _glyph, key in row if key & 0xFFFFFF == want)
    before = (x, y, z - 6.0)
    lit = inked(onboard.picture(before, (0.0, 0.0), gate), scenery.INKS['next'])
    none = inked(onboard.picture(before, (0.0, 0.0)), scenery.INKS['next'])
    report.check('the gate flown to next in its ink on the course, none of it off',
                 lit >= 8 and none == 0, '%d cells on, %d off' % (lit, none))
    held = {'carried': True}
    typed(keys.PAD, 'c', held)
    off = held['carried']
    typed(keys.PAD, 'C', held)
    report.check('C takes the picture away and gives it back', off is False and held['carried'])
    frame = {'at': (0.0, 6.0, 0.0), 'turn': rolled}
    cells = show_quad.carried(frame, side, gate, True, 110, 38)
    report.check('the picture is docked inside the viewport, its note the gate and how far',
                 cells and all(0 <= r < 38 and 0 <= c < 110 for r, c in cells)
                 and 'GATE 1' in ''.join(chr(cells[k][0]) for k in sorted(cells))
                 and not show_quad.carried(frame, side, gate, True, 30, 38)
                 and not show_quad.carried(frame, side, gate, True, 110, 10),
                 '%d cells' % len(cells))
    dots = lambda b: sum(bin(cp - 0x2800).count('1') for r in b for cp, _ in r if 0x2801 <= cp <= 0x28FF)
    pic = lambda p, a, c: onboard.picture(p, a, gate, field=grounds, clock=c)
    onboard.reset_blur()
    pic(before, (0.0, 0.0, 0.0), 1.0)
    b_slow = pic((x, y, z - 5.97), (0.005, 0.0, 0.0), 1.033)
    b_pan = pic((x, y, z - 5.97), (0.14, 0.0, 0.10), 1.066)
    onboard.reset_blur()
    pic(before, (0.0, 0.0, 0.0), 2.0)
    at_f, at_c = (x, y, z - 5.55), (x + 15.0, y, z)
    b_fast, b_ref = pic(at_f, (0.0, 0.0, 0.0), 2.033), pic(at_f, (0.0, 0.0, 0.0), None)
    b_cut, b_cref = pic(at_c, (0.0, 0.0, 0.0), 2.066), pic(at_c, (0.0, 0.0, 0.0), None)
    onboard.reset_blur()
    report.check('gimbal shutter motion blur fires on fast linear/angular motion and suppresses hover and cuts',
                 dots(b_fast) > dots(b_ref) and dots(b_pan) > dots(b_slow) and b_cut == b_cref,
                 f'slow={dots(b_slow)} pan={dots(b_pan)} fast={dots(b_fast)} ref={dots(b_ref)}')


def test_figures_are_watched_from_beside_the_field(report):
    """Through a craft's figures a spectator beside its field watches it - their eye where they
    stand, their gaze filtered onto it, their lens framing it with the horizon below it while it
    is low - and on its course (a lap held till `lapped`) the chase; the aerobat's opening, a
    line held till `passed`, is a figure: read as the course's, the page chased its routine."""
    import numpy as np
    from coaxial.graphics import (aerobat as aero_gfx, engine, helicopter as heli_gfx,
                                  ornithopter as orni_gfx, quadcopter, scenery, shapes)
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, course, helicopter, ornithopter, sweep
    from terminal.views import show_aerobat, show_helicopter, show_ornithopter, show_quad
    from terminal.views.aerobat import flight as aero_flown
    from terminal.views.helicopter import flight as heli_flown
    from terminal.views.ornithopter import flight as orni_flown
    from terminal.views.quad import flight as quad_flown
    report.check('all four aircraft run their own warm-ups before their course, the three on rotors '
                 'swept past the spectator first, each rotary craft on its own dedicated line',
                 quad_flown.CARD == sweep.opened(aerobatics.CARD) + course.CARD
                 and heli_flown.CARD == sweep.opened(helicopter.CARD, helicopter.COURSE_PITCH, 3, helicopter.PASSES, 3.0) + helicopter.COURSE_CARD
                 and orni_flown.CARD == sweep.opened(ornithopter.CARD) + ornithopter.COURSE_CARD
                 and aero_flown.CARD == aerobat.CARD + airfield.CARD)
    chased = {name: [quad_flown.lined({'card': card, 'row': k}) for k in range(len(card))] == [
        k >= n for k in range(len(card))] for name, card, n in (
        ('quad', quad_flown.CARD, len(aerobatics.CARD) + 1), ('helicopter', heli_flown.CARD, len(helicopter.CARD) + 1),
        ('ornithopter', orni_flown.CARD, len(ornithopter.CARD) + 1), ('aerobat', aero_flown.CARD, len(aerobat.CARD)))}
    report.check('each page chases its course alone, the aerobat its laps and not its opening',
                 all(chased.values()), '%s' % chased)
    from machine.aircraft import grounds
    q_line = scenery.asked(grounds, quad_flown.ways(quad_flown.CARD))[0]
    h_line = scenery.asked(grounds, quad_flown.ways(heli_flown.CARD))[0]
    o_line = scenery.asked(grounds, quad_flown.ways(orni_flown.CARD))[0]
    report.check('each page draws the distinct line its lap\'s giver flies',
                 quad_flown.ways(quad_flown.CARD) is True
                 and quad_flown.ways(heli_flown.CARD) == course.HELI_WAYS
                 and quad_flown.ways(orni_flown.CARD) == course.ORNI_WAYS
                 and np.array_equal(h_line, scenery.asked(grounds, course.HELI_WAYS)[0])
                 and np.array_equal(o_line, scenery.asked(grounds, course.ORNI_WAYS)[0])
                 and not np.array_equal(h_line, q_line)
                 and not np.array_equal(o_line, q_line)
                 and not np.array_equal(h_line, o_line))
    law, base = aerokin.fresh(), {'at': (0.0, 0.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'v': 0.0}
    eye = (show_quad.SPOT[0], show_quad.SPOT_Y, show_quad.SPOT[1])
    for mod, gfx, build in ((show_quad, quadcopter, quadcopter.mesh), (show_helicopter, heli_gfx, heli_gfx.heli_mesh),
                            (show_ornithopter, orni_gfx, orni_gfx.orni_mesh), (show_aerobat, aero_gfx, aero_gfx.aero_mesh)):
        cam = engine.camera(400, 100, 1.0, distance=gfx.SIGHT)
        half_tan, seen = cam['height'] / cam['scale'], []
        for at in ((0.0, 0.0, 0.0), (0.0, 1.5, 0.0), (40.0, 3.0, -30.0), (0.0, 30.0, 0.0)):
            camera = {'reach': 1.0, 'yaw': 0.0, 'pitch': 0.0, 'zoom': 1.0}
            for _ in range(200):
                reach, centre = mod.look(camera, law, aerobatics.HIGH, dict(base, at=at), False, 0.02)
            yaw, up = math.radians(camera['yaw']), -math.radians(camera['pitch'])
            axis = np.array([-math.cos(up) * math.sin(yaw), math.sin(up), -math.cos(up) * math.cos(yaw)])
            stood = np.asarray(centre) - axis * gfx.SIGHT * reach
            to = np.asarray(at) - stood
            half = math.atan(half_tan / camera['lens'])
            off = math.acos(max(-1.0, min(1.0, float(axis @ to) / np.linalg.norm(to))))
            share = math.atan2(show_quad.drawn_radius(build), np.linalg.norm(to)) / half
            fine = engine.fine(engine.camera(68, 38, reach, distance=gfx.SIGHT * reach, zoom=camera['lens']))
            rows = np.nonzero(scenery.ground(shapes.view(camera['yaw'], camera['pitch']), fine, centre).any(axis=1))[0]
            low = at[1] < 5.0
            seen.append(bool(np.allclose(stood, eye, atol=1e-6) and off < half
                             and share >= 0.99 * show_quad.FILL_MIN and (not low or len(rows) > 0)))
        camera = {'reach': 1.0, 'yaw': 0.0, 'pitch': 0.0, 'zoom': 1.0}
        mod.look(camera, law, aerobatics.HIGH, dict(base, at=(0.0, 5.0, 0.0)), False, 0.02)
        before = camera['yaw']
        mod.look(camera, law, aerobatics.HIGH, dict(base, at=(10.0, 5.0, 0.0)), False, 0.02)
        jumped = abs(camera['yaw'] - before)
        for _ in range(150):
            mod.look(camera, law, aerobatics.HIGH, dict(base, at=(10.0, 5.0, 0.0)), False, 0.02)
        settled = abs(camera['yaw'] - before)
        chase = {'reach': 1.0, 'yaw': 0.0, 'pitch': 0.0, 'zoom': 1.0, 'lens': 2.0}
        for _ in range(100):
            mod.look(chase, {'heading': (1.0, 0.0)}, aerobatics.HOVER, dict(base, at=(0.0, 1.5, 0.0)),
                     True, 0.1)
        report.check('%s watched from beside its field: the eye where it stands, the craft framed '
                     'with the horizon below it while low, its gaze filtered; chased on its course'
                     % mod.TITLE,
                     all(seen) and jumped < 0.3 * settled and chase['lens'] == 1.0
                     and abs((chase['yaw'] - 180.0 + 180.0) % 360.0 - 180.0) < 1.0,
                     '%s, the gaze %.1f of %.1f deg on a step, chased lens %.1f yaw %.1f' % (
                         seen, jumped, settled, chase['lens'], chase['yaw']))


def test_balloons_stand_on_what_the_robot_sees(report):
    """Balloons on the robot's drawing (`coaxial.graphics.balloons`): a point's cell (`gynoid.cells`) the
    one `render` marks it in; each balloon framed over its thing, its key in the key's ink, its tip
    on the thing; a second meeting the first risen over it, its tail down behind it; one off the
    drawing or behind the eye none; lit, framed in the key's ink."""
    import math
    from coaxial.graphics import balloons, callouts, gynoid, inset
    point, travel, pan = (1.5, 0.45, 0.8), (0.4, 0.3), (0.22, 0.0)
    drawn = gynoid.render({}, 110, 36, yaw=200.0, colour=False, travel=travel, pan=pan,
                          mark=(point, (255, 255, 255)))
    marked = [(r, line.index('\u253c')) for r, line in enumerate(drawn) if '\u253c' in line]
    behind = (0.4 + 20.0 * math.sin(math.radians(200.0)), 0.9, 0.3 + 20.0 * math.cos(math.radians(200.0)))
    report.check('a point falls in the cell render marks it in, one behind the eye in none',
                 gynoid.cells([point, behind], 110, 36, yaw=200.0, travel=travel, pan=pan) == marked + [None]
                 and len(marked) == 1, marked)
    cells = balloons.laid([((20, 40), 'F1', 'sit'), ((21, 42), 'F2', 'go out'), ((1, 40), 'F3', 'lie down')],
                          110, 36)
    text = {at: chr(code) for at, (code, _key) in cells.items()}
    rows = {r: ''.join(text.get((r, c), ' ') for c in range(110)).strip() for r in range(36)}
    key, frame = callouts.packed(inset.NOTE_INK, inset.PLATE), callouts.packed(callouts.FRAME_INK)
    report.check("framed over its thing, its key in the key's ink, its tip on the thing",
                 rows[18] == '\u2502 F1 sit \u2502' and rows[17] == '\u256d\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u256e' and text[(20, 40)] == balloons.TIP
                 and text[(19, 40)] == balloons.NOTCH and cells[(18, 37)][1] == key and cells[(17, 36)][1] == frame,
                 rows)
    report.check('the second risen over the first, its tail down behind it to its tip; one with no room none',
                 rows[15] == '\u2502 F2 go out \u2502' and text[(21, 42)] == balloons.TIP and text[(17, 42)] == '\u2500'
                 and text[(16, 42)] == balloons.NOTCH and 'F3' not in ''.join(rows.values()), rows)
    shut = frozenset((r, c) for r in range(30) for c in range(70, 110))
    out = balloons.laid([((20, 90), 'F1', 'sit'), ((20, 130), 'F2', 'sit')], 110, 36, lit=True, shut=shut)
    tips = sorted((at, chr(code)) for at, (code, _key) in out.items() if chr(code) in balloons.TIPS.values())
    report.check("behind a docked picture or off the drawing, its balloon beside it, its tip pointing on; "
                 "lit, framed in the key's ink",
                 tips == [((20, 69), '\u25b8')] and not set(out) & shut
                 and out[(20, 69)][1] == callouts.packed(inset.NOTE_INK), tips)


def test_the_atlas_leaves_are_panels(report):
    """The atlas's leaves in panels on its viewport, framed as the robot's eyes' picture
    (terminal/views/atlas/ leaves.py): the executive chosen, the tree names every key and no leaf; the branch
    nearest the viewport - the least depth - the active panel, its key the one the panel beside marks - its
    key and name its title, its heaviest leaf first -, the rest idle in a dim frame, the drawing's foot free;
    turned a quarter round, the branches ranked anew."""
    import re
    from terminal.views import show_atlas
    from terminal.views.atlas import leaves, panel, scene
    from tools.dev import atlas_tree
    tree = atlas_tree.build()
    state = show_atlas.opened(tree)
    show_atlas.focused(state, next(i for i, row in enumerate(atlas_tree.LAYERS) if row[0] == 'executive'))
    state['cam'].update(target=state['goal']['target'], distance=state['goal']['distance'])
    placing, keyed, cells = show_atlas.placed(state), show_atlas.keyed(state), {}

    def over(fell, cols, rows, taken):
        cells.update(leaves.panels(tree, placing['rings'], fell, keyed, cols, rows, taken))
        return cells
    lines, fell, v = scene.picture(placing, state['cam'], 100, 36, keyed, set(), over)
    drawn = '\n'.join(''.join(' ' if (c, r) in cells else ch for c, ch in enumerate(row[0]))
                      for r, row in enumerate(lines))
    named = [k for n, k in keyed.items() if '%s %s' % (k, scene.short(tree, n)[:5]) in drawn]
    leafed = [n for n in placing['at'] if tree.up[n] in keyed
              and re.search(r'(?<![\w.])%s(?!\w)' % re.escape(scene.short(tree, n)), drawn)]
    report.check('the tree names every key and no leaf', len(named) == len(keyed) == 12 and not leafed,
                 '%d keys named, leaves named: %s' % (len(named), [scene.short(tree, n) for n in leafed[:3]]))
    first = leaves.ranked(fell, keyed, placing['rings'], 100, 36)
    near, shown = first[0][1], [n for n in keyed if n in fell and 0 <= fell[n][0] < 200 and 0 <= fell[n][1] < 144]
    front = min(shown, key=lambda n: fell[n][2])
    report.check('the active branch the key with leaves nearest the viewport, the one the panel beside marks',
                 near == min((n for n in shown if placing['rings'].get(n)), key=lambda n: fell[n][2])
                 and panel.middle(fell, v, keyed) == front == near, '%s, %s marked' % (keyed[near], keyed[front]))
    title = ''.join(ch for (_c, _r), (ch, ink) in sorted(cells.items(), key=lambda kv: kv[0][::-1]) if ink == scene.TITLE)
    rows = {r: ''.join(cells.get((c, r), (' ', 0))[0] for c in range(100)) for r in range(36)}
    heaviest = scene.short(tree, placing['rings'][near][0])
    inks = {ink for _ch, ink in cells.values()}
    report.check('the nearest branch the active panel, its heaviest leaf first; the rest idle, dim; the foot free',
                 title.strip() == scene.short(tree, near) and any(heaviest in row for row in rows.values())
                 and {scene.FRAME, scene.FRAME_DIM} <= inks and sum(ch == '\u256d' for ch, _ink in cells.values()) > 1
                 and not any(r >= 36 - leaves.FOOT for _c, r in cells), '%r, %r first' % (title.strip(), heaviest))
    state['cam']['yaw'] += 90.0
    turned = leaves.ranked(scene.picture(placing, state['cam'], 100, 36, keyed, set())[1], keyed, placing['rings'], 100, 36)
    report.check('turned a quarter round, the branches ranked anew', [n for _d, n in turned] != [n for _d, n in first],
                 '%s -> %s' % (keyed[near], keyed[turned[0][1]]))


ROSTER = (test_the_robots_eyes_picture_is_framed, test_its_camera_rides_a_gimbal,
          test_figures_are_watched_from_beside_the_field, test_balloons_stand_on_what_the_robot_sees,
          test_the_atlas_leaves_are_panels)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
