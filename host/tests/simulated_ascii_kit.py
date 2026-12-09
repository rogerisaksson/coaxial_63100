"""Quaternion orientation maths, protractor dial and AsciiEffect 3D canvas checks."""
import math

from coaxial.draw import ascii3d, orientation
from machine.rig import ansi


def test_orientation(report):
    """The quaternion maths and the picture it draws."""
    from coaxial.draw import orientation as o

    roll, pitch, yaw = o.euler_degrees((0, 0, 0, 1))
    report.check('the identity quaternion is level in all three angles',
                 (round(roll), round(pitch), round(yaw)) == (0, 0, 0),
                 '%.1f %.1f %.1f' % (roll, pitch, yaw))

    # Thirty degrees, not ninety: at pitch +-90 the Euler decomposition is
    # singular and roll and yaw trade places, so a quarter turn about Y
    # legitimately reads 180/90/180.
    third = math.radians(30)
    for axis, name, want in ((0, 'roll', 0), (1, 'pitch', 1), (2, 'yaw', 2)):
        q = [0.0, 0.0, 0.0, math.cos(third / 2)]
        q[axis] = math.sin(third / 2)
        angles = o.euler_degrees(tuple(q))
        others = [a for i, a in enumerate(angles) if i != want]
        report.check('thirty degrees about %s reads there and nowhere else'
                     % name,
                     abs(angles[want] - 30) < 0.01
                     and all(abs(a) < 0.01 for a in others),
                     ' '.join('%.3f' % a for a in angles))

    # The attitude view's deadband asks this: how far did the board turn.
    rest = (0.0, 0.0, 0.0, 1.0)
    tilt = (math.sin(third / 2), 0.0, 0.0, math.cos(third / 2))
    report.check('angle_between: an attitude is zero degrees from itself',
                 o.angle_between(rest, rest) < 1e-9,
                 '%.6f' % o.angle_between(rest, rest))
    report.check('angle_between: thirty degrees about X is thirty',
                 abs(o.angle_between(rest, tilt) - 30.0) < 1e-6,
                 '%.6f' % o.angle_between(rest, tilt))
    report.check('angle_between: q and -q are the same attitude',
                 o.angle_between(tilt, tuple(-v for v in tilt)) < 1e-9,
                 '%.6f' % o.angle_between(tilt, tuple(-v for v in tilt)))

    # The clamp in euler_degrees: asin of anything past 1.0 is a domain error,
    # and floating point gets there on a legitimate quarter turn.
    straight_up = o.euler_degrees((0.0, math.sin(math.radians(45)), 0.0,
                                   math.cos(math.radians(45))))
    report.check('pitch is clamped at ninety rather than raising on a '
                 'rounding error past 1.0',
                 abs(abs(straight_up[1]) - 90) < 0.01, '%.4f' % straight_up[1])

    report.check('an all-zero rotation vector is taken as the identity '
                 'rather than divided by, which would put a NaN on screen',
                 o.normalise((0, 0, 0, 0)) == (0.0, 0.0, 0.0, 1.0))
    report.check('and a quaternion that is not unit length is made one',
                 abs(sum(v * v for v in o.normalise((0, 0, 0, 7))) - 1) < 1e-9)

    quarter = math.sin(math.radians(45))
    turned = o.rotate((0, 0, quarter, math.cos(math.radians(45))),
                      (1.0, 0.0, 0.0))
    report.check('a quarter turn about Z takes +X to +Y',
                 abs(turned[0]) < 1e-6 and abs(turned[1] - 1) < 1e-6,
                 '%.4f %.4f %.4f' % turned)
    length = math.sqrt(sum(v * v for v in o.rotate((0.5, 0.5, 0.5, 0.5),
                                                   (1.0, 2.0, 3.0))))
    report.check('and a rotation does not change a length',
                 abs(length - math.sqrt(14)) < 1e-6, '%.6f' % length)

    drawn = o.render((0, 0, 0, 1))
    lines = drawn.split(chr(10))
    report.check('the drawing is the height it was asked for',
                 len(lines) == 19, '%d lines' % len(lines))
    report.check('and no line runs past the width',
                 all(len(l) <= 44 for l in lines), max(len(l) for l in lines))

    report.check('the surface is shaded, not outlined',
                 len(set(drawn) & set(o.SHADES)) > 3,
                 ''.join(sorted(set(drawn) & set(o.SHADES))))

    # Turned edge on the board flattens: it occupies fewer rows than it does
    # face on.
    quarter = math.sin(math.radians(45))
    edge = o.render((quarter, 0.0, 0.0, math.cos(math.radians(45))))
    drawn_rows = sum(1 for l in lines if l.strip())
    edge_rows = sum(1 for l in edge.split(chr(10)) if l.strip())
    report.check('edge on it flattens - fewer rows than face on',
                 edge_rows < drawn_rows, '%d rows against %d'
                 % (edge_rows, drawn_rows))

    # facing() answers against where the camera stands, which is 13 degrees
    # above the board's plane, so a board at rest shows the component side by
    # sin(13.15) and not by 1.0.
    up = o.facing((0, 0, 0, 1))
    over = o.facing((0.0, 1.0, 0.0, 0.0))
    report.check('the component side faces the reader, and the solder side '
                 'does when the board is turned over',
                 up > 0.0 and over < 0.0, '%.3f then %.3f' % (up, over))
    report.check('and by exactly how far the camera is above the board',
                 abs(up - math.sin(math.radians(o.VIEW_ELEVATION))) < 1e-9,
                 '%.3f at %.2f degrees' % (up, o.VIEW_ELEVATION))

    # render() turns points through matrix() rather than rotate(), because
    # 45,000 sandwich products a frame do not fit in a frame.
    q = o.normalise((0.3, -0.5, 0.2, 0.78))
    m = o.matrix(q)
    v = (0.4, -0.9, 0.25)
    by_matrix = (m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
                 m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
                 m[6] * v[0] + m[7] * v[1] + m[8] * v[2])
    by_quaternion = o.rotate(q, v)
    report.check('the matrix render() uses agrees with rotate()',
                 all(abs(a - b) < 1e-9
                     for a, b in zip(by_matrix, by_quaternion)),
                 '%s against %s' % (by_matrix, by_quaternion))

    # Whatever the mesh came from - the CAD export or the parametric board
    # behind it - the renderer is handed one shape: nine floats of triangle and
    # three of unit normal, scaled to the board's radius.
    verts, faces, normals = o.MODEL_MESH
    report.check('the mesh is indexed: three corners and one normal a face',
                 len(verts) % 3 == 0 and len(faces) % 3 == 0
                 and len(faces) // 3 == len(normals) // 3
                 and max(faces) < len(verts) // 3,
                 '%d triangles over %d vertices'
                 % (len(normals) // 3, len(verts) // 3))
    unit = [abs(math.sqrt(normals[i] ** 2 + normals[i + 1] ** 2
                          + normals[i + 2] ** 2) - 1.0)
            for i in range(0, min(len(normals), 1500), 3)]
    report.check('and every normal is a unit vector',
                 max(unit) < 1e-5, '%.2e worst' % max(unit))
    reach = max(max(abs(verts[i]), abs(verts[i + 1]))
                for i in range(0, len(verts), 3))
    report.check('the surface is scaled to the board radius, so a model in '
                 'millimetres draws the same size as one in inches',
                 0.9 <= reach <= 1.01, '%.4f' % reach)

    # The dial: the same rules, on a different picture.
    from coaxial.draw import dial

    turned = dial.render(90.0, field=380).split(chr(10))
    report.check('the dial is the height it was asked for',
                 len(turned) == 23, '%d rows' % len(turned))

    # A protractor: degree labels every 30 all the way round,
    # like the reference face.
    face = chr(10).join(turned)
    marks = [str(deg) for deg in range(0, 360, 30)]
    missing = [m for m in marks if m not in face]
    report.check('every 30-degree graduation is labelled',
                 not missing, 'missing %s' % ', '.join(marks and missing))

    # Positions come off the owner grid, not off the glyphs.
    def owners(deg, kind, field=380):
        weak = field < dial.WEAK_GAUSS
        _, owner, _, geom, _ = dial._raster(deg, 64, 23, weak, 2.0)
        return ([row for row in range(23)
                 if any(owner[row][col] == kind for col in range(64))], geom)

    hub, geom = owners(0.0, dial.HUB)
    # Three rows, not one: the hub is a disc of 2.6 dots and a row is four, so
    # a disc centred on a row boundary reaches into the rows either side.
    axis = [int(geom.cy) // dial.DOTS_Y]
    report.check('the hub straddles the row the axis is in',
                 axis[0] in hub and len(hub) <= 3, '%s, axis %d' % (hub, axis[0]))

    # The needle at 90 degrees goes up from the axis and at 270 down.
    up = owners(90.0, dial.NEEDLE)[0]
    down = owners(270.0, dial.NEEDLE)[0]
    report.check('the needle goes up at 90 degrees and down at 270',
                 min(up) < axis[0] <= max(down),
                 'up %s, axis %d, down %s' % (up[:2], axis[0], down[-2:]))

    flat, _ = owners(0.0, dial.NEEDLE)
    report.check('and at zero it lies flat along that row and no other',
                 flat == axis, '%s against %s' % (flat, axis))

    # The needle ends in its own line - no ball - short of the graduations.
    shaft, geom = owners(0.0, dial.NEEDLE)
    report.check('the needle ends in its own line, no ball, inside the graduations',
                 bool(shaft) and not hasattr(dial, 'BEAD')
                 and geom.needle < geom.rim - dial.MAJOR_TICK + 1e-9,
                 'needle %.1f, rim %.1f dots' % (geom.needle, geom.rim))

    report.check('a weak field draws no needle at all',
                 not owners(90.0, dial.NEEDLE, field=3)[0], 'field 3 gauss')
    report.check('and no tail behind it',
                 not any(owners(90.0, step, field=3)[0]
                         for step in dial.SWEEP), 'field 3 gauss')
    report.check('but the instrument is still drawn - a face with no '
                 'reading on it, which is what there is',
                 bool(owners(90.0, dial.FACE, field=3)[0]))

    # The trace is the last SWEEP_FADE of the reading: more angle, more trace, to that.
    def swept(deg):
        _, owner, _, _, _ = dial._raster(deg, 64, 23, False, 2.0)
        return sum(cls in dial.SWEEP for row in owner for cls in row)

    little, most = swept(20.0), swept(340.0)
    report.check('the tail grows with the reading',
                 little < most / 4.0, '%d cells at 20 deg, %d at 340'
                 % (little, most))

    # The trace fades to black behind the needle: past SWEEP_FADE, nothing.
    far, near = swept(340.0), swept(100.0)
    report.check('and fades to black behind the needle - a long reading no more trace '
                 'than SWEEP_FADE of it',
                 abs(far - near) <= 0.15 * near, '%d cells at 340 deg, %d at 100' % (far, near))

    # Dials in the dial: the field above the hub, the die below.
    _, owner, text, geom, inks = dial._raster(40.0, 88, 39, False, 2.0, 380, 298.15)
    said = [''.join(ch or ' ' for ch in row) for row in text]
    at = {what: next((r for r, line in enumerate(said) if what in line), -1)
          for what in ('380 G', '25.0 C')}
    axis = int(geom.cy) // dial.DOTS_Y
    classes = {cls for row in owner for cls in row}
    report.check('dials in the dial: the field above the hub, the die below, each LED '
                 'segments lit to its reading in its band, the lead white-hot, notches at '
                 "its band edges, its reading in its band's ink under its kana name",
                 0 <= at['380 G'] < axis < at['25.0 C']
                 and {dial.SEG_OFF, dial.SEG_OK, dial.SEG_LEAD, dial.NOTCH_MARK} <= classes
                 and dial.SEG_LOW not in classes
                 and set(inks.values()) == {dial.field_ink(380), dial.die_ink(25.0),
                                            dial.NAME_INK},
                 '%s, axis row %d' % (at, axis))
    _, owner, _, geom, _ = dial._raster(90.0, 88, 39, False, 2.0, 380, 298.15)
    middle = dial.cell((geom.cy - geom.subs[0][0] / 1.0) / dial.DOTS_Y - 0.5)
    report.check('the needle passes under the sub-dial it points through',
                 dial.NEEDLE in {c for row in owner for c in row}
                 and dial.NEEDLE not in owner[middle], 'row %d' % middle)

    report.check('one colour per step of the fade, and none the needle own',
                 (len(dial.SWEEP_RAMP) == dial.SWEEP_STEPS
                  and ansi.AMBER not in dial.SWEEP_RAMP
                  and len(set(dial.SWEEP_RAMP)) == dial.SWEEP_STEPS),
                 '%s against needle %d' % (dial.SWEEP_RAMP, ansi.AMBER))

    report.check('and the caption says why there is no reading',
                 'no magnet' in dial.picture({'value': 20, 'degrees': 1.8,
                                              'loop': 'running', 'updates': 1,
                                              'errors': 0, 'field': 3}))

    # The sensor box is in the view's HUD panel: on the face
    # it made four voices (rim, sweep, sensor, pointer).
    report.check('the face carries no sensor box - the HUD names the part',
                 not any('A1335' in row for row in turned))

    report.check('a reading the board never took prints as one, not as zero '
                 'degrees',
                 'no reading' in dial.picture({'value': None, 'loop': 'off',
                                               'error': 'lost AFE_ON'}))

    counts = dial.picture({'value': 0x5000 | 2048, 'degrees': 180.0,
                           'loop': 'running', 'updates': 9, 'errors': 0})
    report.check('the counts lead the degrees - the counts are what the part '
                 'said and the degrees are this host arithmetic',
                 '2048 of 4096 counts' in counts, counts.splitlines()[0])

    plain = o.picture((0, 0, 0, 1))
    report.check('the picture carries the angles and the quaternion both - '
                 'the drawing is a reading, and the numbers are what it is '
                 'a reading of',
                 'rpy' in plain and 'real +1.0000' in plain,
                 plain.splitlines()[0])
    report.check('the quaternion leads it, because it is what moves when '
                 'the board does',
                 plain.splitlines()[0].startswith('q   i '),
                 plain.splitlines()[0])


def test_ascii3d(report):
    """The AsciiEffect port: its ramp, its mapping, and a stable canvas."""
    report.check("the ramp is AsciiEffect's own, darkest first",
                 ascii3d.CHARACTERS == ' .:-+*=%@#', ascii3d.CHARACTERS)

    # floor((1 - brightness) * (len - 1)), then inverted for dark mode.
    ramp = ascii3d.CHARACTERS
    for brightness in (0.0, 0.25, 0.5, 0.75, 1.0):
        want = ramp[len(ramp) - 1 - int((1.0 - brightness) * (len(ramp) - 1))]
        report.check('brightness %.2f maps the way AsciiEffect maps it'
                     % brightness,
                     ascii3d.brightness_char(brightness) == want, want)

    report.check('lit is heavy ink and unlit is a space, with invert on',
                 ascii3d.brightness_char(1.0) == '#'
                 and ascii3d.brightness_char(0.0) == ' ')
    report.check('and the other way round with it off, which is the '
                 "reference's light mode",
                 ascii3d.brightness_char(1.0, invert=False) == ' '
                 and ascii3d.brightness_char(0.0, invert=False) == '#')

    # The reference's light, not a closer one forcing modelling onto a flat
    # board seen face-on.
    report.check('the light sits where the reference actually puts it',
                 ascii3d.LIGHT_DISTANCE == 4.12
                 and ascii3d.LIGHT_DIRECTION == (35.9, -35.9, 200.0),
                 '%.2f radii along %s' % (ascii3d.LIGHT_DISTANCE,
                                          ascii3d.LIGHT_DIRECTION))

    # A canvas that changes height as the board turns leaves the last row of
    # the previous frame on screen.
    heights = set()
    for degrees in (0, 5, 15, 30, 60, 90):
        radians = math.radians(degrees) / 2.0
        turned = (math.sin(radians), 0.0, 0.0, math.cos(radians))
        heights.add(len(orientation.render(turned, 34, 15).split('\n')))
    report.check('the canvas is the same height at every rotation',
                 heights == {15}, 'heights %s' % sorted(heights))

    flat = orientation.render((0.0, 0.0, 0.0, 1.0), 34, 15)
    edge = orientation.render((math.sin(math.pi / 4), 0.0, 0.0,
                               math.cos(math.pi / 4)), 34, 15)
    report.check('and the drawing answers the rotation it was given',
                 flat != edge)
    # Zoom moves the camera rather than scaling the projection, so the
    # perspective stays honest: a nearer board is one seen from nearer.
    near = orientation.render((0.0, 0.0, 0.0, 1.0), 60, 20, zoom=2.0)
    fit = orientation.render((0.0, 0.0, 0.0, 1.0), 60, 20, zoom=1.0)
    far = orientation.render((0.0, 0.0, 0.0, 1.0), 60, 20, zoom=0.5)

    def drawn(picture):
        return sum(1 for c in picture if c not in ' \n')

    report.check('zoom in draws more board, zoom out less',
                 drawn(far) < drawn(fit) < drawn(near),
                 '%d < %d < %d cells' % (drawn(far), drawn(fit), drawn(near)))
    report.check('and the fit is what fills the shorter axis',
                 max(len(line) for line in fit.split('\n')) <= 60)

    face = ([-0.6, -0.6, 0.0, 0.6, -0.6, 0.0, 0.0, 0.6, 0.0],
            [0, 1, 2], [0.0, 0.0, 1.0])
    square = (1, 0, 0, 0, 1, 0, 0, 0, 1)
    edgewise = (1, 0, 0, 0, 0, -1, 0, 1, 0)

    def inked(picture):
        return sum(1 for c in picture if c.strip())

    # Projected area, which is the whole difference between rasterising a mesh
    # and splatting points sampled off it.
    report.check('a face-on triangle covers cells',
                 inked(ascii3d.render(face, square, 30, 10, distance=3.0)) > 0,
                 '%d cells' % inked(ascii3d.render(face, square, 30, 10,
                                                   distance=3.0)))
    report.check('and the same triangle seen edge-on covers none',
                 inked(ascii3d.render(face, edgewise, 30, 10,
                                      distance=3.0)) == 0)

    # The light belongs to the world, not to the camera.
    lamp = (0.7, -0.7, 4.0)

    def glyphs(elevation):
        turn = orientation.viewpoint(0.0, elevation)
        moved = tuple(sum(turn[r * 3 + k] * lamp[k] for k in range(3))
                      for r in range(3))
        drawn = ascii3d.render(face, turn, 30, 10, distance=3.0, light=moved)
        return set(c for c in drawn if c.strip())

    report.check('the same face lit the same way from two camera angles',
                 glyphs(90.0) == glyphs(60.0),
                 '%s against %s' % (sorted(glyphs(90.0)), sorted(glyphs(60.0))))

    # The font's shape is the only thing the projection does not work in.
    for aspect in (1.0, 2.0):
        cols, rows, cell_rows = ascii3d.grid(60, 20, 2, aspect)
        report.check('a cell %.1f times as tall as wide is %d rows deep'
                     % (aspect, cell_rows),
                     cell_rows == int(round(aspect * 2)) and cols == 120,
                     '%dx%d framebuffer' % (cols, rows))

    # Straight down at a board that is round, the drawing has to come out round
    # too - in the font's units, not the framebuffer's.
    flat_on = orientation.viewpoint(0.0, 90.0)
    cols, rows, cell_rows = ascii3d.grid(80, 24)
    distance, off_x, off_y = ascii3d.fit(orientation.MODEL_MESH[0], flat_on,
                                         cols, rows)
    picture = ascii3d.render(orientation.MODEL_MESH, flat_on, 80, 24,
                             distance=distance, centre=(off_x, off_y))
    rows = [line for line in picture.split(chr(10)) if line.strip()]

    # The true span, not the right edge: the renderer strips trailing spaces
    # and not leading ones, so len(line) counts the left margin too.
    left = min(len(line) - len(line.lstrip()) for line in rows)
    wide = max(len(line) for line in rows) - left
    tall = len(rows) * (cell_rows / float(ascii3d.SUPERSAMPLE))
    report.check('a round board rows face-on comes out round',
                 0.85 <= wide / tall <= 1.18,
                 '%.2f wide to tall' % (wide / tall))

    report.check('a board seen face-on uses more than one character',
                 len(set(flat.replace(' ', '').replace('\n', ''))) > 3,
                 'glyphs %s' % ''.join(sorted(
                     set(flat.replace(' ', '').replace('\n', '')))))
