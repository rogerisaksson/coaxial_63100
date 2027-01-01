"""A leg's printed pieces, each turned onto its bed face and laid out on the printer's plates.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/prints.py [OUT.png] [--group back] [--stl FOLDER]

A print's strength means nothing unless the drives sit clamped in it: a piece here is drawn, and laid on its bed, empty (`fe_prints` reads it).

PIECES names each printed piece of one leg - its hip, its knee, its shank and foot -: the sketch's parts it is made
of, the way it grows off its bed in that sketch's frame (None: the way its section is roundest about, its wider
end down; a tube's foot or head up its tube, its flange down) and how many a leg takes; the seats between a clamp
and a tube's foot are pieces of their own (INKS). `laid` turns a piece onto its bed; `plates` packs their
footprints - the least rectangle round each, AIR_M apart, the deepest first - on plates the printer's size (PLATE_M
square and TALL_M high, its front left corner CORNER_M kept free); `fitted` tells what the suite holds: every piece
within a plate and under its height. `cut` lists the leg's carbon tubes, cut to length, not printed. The other
leg's are these mirrored. A piece is what the sketches draw of it - a drawing; `solids` fills it. The trunk's
printed parts are pieces too (`trunk`: `trunk_clamped.PRINTS`, a first draft's), each 'trunk ' and its part's name, and
so are the plates and the blades down the back (`back`), each standing on its foot. `--stl` writes the pieces as they
lie on their beds for a slicer, each one solid with the corners of its layers rounded (`softened`) and its edges chamfered (`chamfered`).
"""
import argparse
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.body import mechatronics  # noqa: E402
from tools.render import chain, chamfered  # noqa: E402
from tools.render import covered as cv  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import mounting as m, primitives, upper_printed  # noqa: E402

#: The printer's plate: 256 mm square, 250 mm tall with filament cutter active, front-left cutter
#: exclusion corner (across, deep), and clearance between pieces and off the plate's edges, m.
PLATE_M, TALL_M, CORNER_M, AIR_M = 0.256, 0.250, (0.018, 0.028), 0.005
#: The inks printed: the frame's, the guards' and their first layers'; the bed's.
PRINTED, BED = (em.FRAME, cv.BLACK, chain.ACCENT), (70, 74, 84)
#: The share of a piece's height either end is measured over to tell its wider; the bed's drawn thickness, m.
END_SHARE, BED_M = 0.2, 0.003
X, Y, Z, IN = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)
#: (name, the sketch it is drawn in, its parts there, the way it grows off its bed or None, how many a leg takes).
#: A rod's two prints lie in the rod's own frame: back from its line, up it, out across it.
_ALL_PIECES = (
    ('yaw band', 'pelvis', ('yaw band',), Y, 1), ('yaw guard', 'pelvis', ('yaw guard',), (0.0, -1.0, 0.0), 1),
    ('yaw lid', 'pelvis', ('yaw lid',), (0.0, -1.0, 0.0), 1), ('yoke', 'yaw', ('yoke',), Y, 1),
    ('block', 'yaw', ('block',), (0.0, 0.0, -1.0), 1),
    ('roll guard', 'yaw', ('roll guard',), Z, 1), ('roll lid', 'yaw', ('roll lid',), Z, 1),
    ('cradle', 'roll', ('cradle band', 'saddle'), X, 1), ('pitch guard', 'roll', ('pitch guard',), X, 1),
    ('pitch lid', 'roll', ('pitch lid',), X, 1), ('thigh arm', 'thigh', ('neck',), IN, 1),
    ('thigh knuckle', 'thigh', ('knuckle',), None, 1), ('stator clamp', 'still', ('thigh link',), IN, 1),
    ('knee guard', 'still', ('board cover',), X, 1), ('knee lid', 'still', ('board lid',), X, 1),
    ('multi-clamp', 'turning', ('link',), IN, 1),
    ('collar', 'turning', ('collar',), IN, 1), ('fork', 'shank', ('fork',), (0.0, -1.0, 0.0), 1),
    ('pitch lever', 'shank', ('lever ankle',), X, 1), ('roll lever', 'shank', ('lever ankle_roll',), IN, 1),
    ('pitch cover', 'shank', ('cover ankle',), IN, 1), ('roll cover', 'shank', ('cover ankle_roll',), X, 1),
    ('pitch leaf head', 'rods', ('head ankle',), IN, 1), ('roll leaf head', 'rods', ('head ankle_roll',), IN, 1),
    # laid on its front, where its block is flush with its leaves: behind them that stands 4 mm out for its pins
    ('pitch leaf', 'rods', ('leaf ankle',), X, 1), ('roll leaf', 'rods', ('leaf ankle_roll',), X, 1),
    ('foot half', 'shank', ('foot half',), X, 2))
#: The yaw's shell a carbon ring where the frame's shell is a tube: bought, sawn, no band printed.
PIECES = (tuple(row for row in _ALL_PIECES if row[0] != 'yaw band')
          if mechatronics.robot().get('frame', {}).get('shell') == 'tube' else _ALL_PIECES)
#: The pieces told by other inks than PRINTED: the seats' own, and the clamps' without their seats.
INKS = {**{name: (em.PLATE,) for name in ('trunk tube shim', 'upper elbow shim', 'upper forearm shim', 'upper arm shim', 'upper spine shim')},
        'upper bay puck': (em.FRAME,)}
#: The tubes' heads, each stood on its tube's mouth: (the sketch, the part its tube is drawn in).
ON_TUBE = {'thigh knuckle': ('thigh', 'thigh tube')}


def trunk():
    """The trunk's printed pieces, rows as PIECES': `trunk_clamped.PRINTS`, each grown the way stated there - one a
    side where it is drawn on the left."""
    from tools.render import trunk_clamped as tc
    rows, counts = tc.printed()
    return tuple(('trunk ' + name, 'trunk', (name,), way, counts.get(name, 2 if link.startswith('left ') else 1))
                 for name, (link, way) in rows.items())


@functools.lru_cache(maxsize=None)
def _trunk():
    """{part: tris}: the trunk's printed parts as its sketch draws them."""
    from tools.render import trunk_clamped as tc
    return {name: tc.links()[link][name] for name, (link, _way) in tc.printed()[0].items()}


def back():
    """The plates down the robot's back and its shoulder blades (`machine.body.lapped`), rows as PIECES', each grown from its foot up:
    those alike one print, as many times."""
    from machine.body import lapped
    alike = {}
    for row in lapped.ROWS:
        alike.setdefault((row.wide, row.tall, row.round, row.taper), []).append(row.name)
    return tuple(('back ' + names[0], 'back', (names[0],), Y, len(names)) for names in alike.values())


@functools.lru_cache(maxsize=None)
def _back():
    """{part: tris}: those plates and blades, each the one solid it is printed as (`back_solids`)."""
    from machine.body import lapped
    from tools.render import back_solids
    return {row.name: [(tri, PRINTED[0]) for tri in back_solids.plate(row.tall, row.wide, row.round, row.taper)] for row in lapped.ROWS}


@functools.lru_cache(maxsize=None)
def drawn_parts():
    """{sketch: {part: tris}}: the leg's sketches' parts - the knee's two sides, the shank's (each lever and each
    drive's cover apart, the foot's one half), each rod's two prints and its rod end in the rod's own frame, the hip's four
    links."""
    from tools.render import foot, hip_clamped as hc
    from tools.render import ankle_covered, ankle_levered as al, knee_clamped as kc
    from tools.render import leaves
    from tools.render import leg_clamped as lc
    _p, _c, still, turning = kc.bodies(ahead=lc.stated())
    shank, rods = dict(lc.shank()), {}
    for kind in leaves.KINDS:
        shank['lever ' + kind], faces = al.lever(kind)
        way = math.copysign(1.0, faces[1])
        shank['cover ' + kind] = [(tri, c) for tri, c in ankle_covered.covers() if way * tri[:, 0].mean() > 0.0]
        at, axes, _span = leaves.frame(kind)
        for word, part in zip(('leaf ', 'stem ', 'head '), leaves.laid(kind, 0.0, 0.0, faces)):
            rods[word + kind] = [((tri - at) @ axes.T, c) for tri, c in part]
    shank['foot half'] = foot.printed(0.0)
    return dict(hc.links(), still=still, turning=turning, shank=shank, rods=rods)


def _way(points, way=None):
    """The way a piece grows off its bed, a unit vector, its wider end down: along `way` where that is given, else
    of the three axes its own spread names the one its section across is roundest about - a guard's or a lid's
    face, a seat's."""
    import numpy as np
    centre = points.mean(axis=0)
    if way is None:
        _w, axes = np.linalg.eigh(np.cov((points - centre).T))
        size = np.ptp((points - centre) @ axes, axis=0)
        round_ = [min(size[i - 1], size[i - 2]) / max(size[i - 1], size[i - 2]) for i in range(3)]
        way = axes[:, int(np.argmax(round_))]
    along = (points - centre) @ way
    fifth = END_SHARE * np.ptp(along)
    wide = [np.linalg.norm((points - centre - np.outer(along, way))[pick], axis=1).max(initial=0.0)
            for pick in (along < along.min() + fifth, along > along.max() - fifth)]
    return way if wide[0] >= wide[1] else -way


def _tube(sketch, part):
    """(a tube's middle, its way, its points): the carbon tube a piece of ON_TUBE stands on, or one of `cut`'s - of
    its corners each once, so that no cut of a face weights them: a corner stands in as many triangles as the kernel
    cut round it, and two hosts' kernels cut one end's disc along other diagonals."""
    import numpy as np
    points = np.unique(np.concatenate([tri for tri, c in drawn_parts()[sketch][part] if tuple(c) == em.CARBON]), axis=0)
    middle = points.mean(axis=0)
    return middle, np.linalg.svd(points - middle, full_matrices=False)[2][0], points


def cut():
    """[(name, its diameter, its length, m)]: the leg's carbon tubes, cut to length - not printed."""
    import numpy as np
    out = []
    for sketch, name in (('thigh', 'thigh tube'), ('shank', 'shank tube')):
        middle, way, points = _tube(sketch, name)
        along = (points - middle) @ way
        out.append((name, 2.0 * float(np.linalg.norm(points - middle - np.outer(along, way), axis=1).max()),
                    float(np.ptp(along))))
    return out


@functools.lru_cache(maxsize=None)
def piece(name):
    """(tris, the way it grows off its bed): a piece as its sketch draws it, that sketch's frame, its printed inks."""
    import numpy as np
    rows = {'trunk': trunk, 'upper': upper_printed.rows, 'back': back}.get(name.split(' ')[0], lambda: PIECES)()
    _name, sketch, parts, way, _count = next(p for p in rows if p[0] == name)
    inks = INKS.get(name, PRINTED)
    drawn = {'trunk': _trunk, 'upper': upper_printed.drawn, 'back': _back}.get(sketch, lambda: drawn_parts()[sketch])()
    tris = [(tri, c) for part in parts for tri, c in drawn[part] if tuple(c) in inks]
    points = np.unique(np.concatenate([tri for tri, _c in tris]), axis=0)          # each corner once (`_tube`)
    if name in ON_TUBE:
        middle, along, _points = _tube(*ON_TUBE[name])
        return tris, along * math.copysign(1.0, float((points.mean(axis=0) - middle) @ along))
    return tris, np.asarray(way, float) if way else _way(points)


@functools.lru_cache(maxsize=None)
def laid(name):
    """(tris, (across, deep, tall) m): a piece on its bed - the plane y = 0, the piece grown up it -, its footprint
    the least rectangle round it that a plate takes - a long one lies across it -, its sides along x and z, a corner at their zero."""
    import numpy as np
    tris, up = piece(name)
    points = np.concatenate([tri for tri, _c in tris])
    side = np.cross(up, X if abs(up[0]) < primitives.ALONG else Y)
    side /= np.linalg.norm(side)
    turn = np.array([side, up, np.cross(side, up)])
    flat, best = points @ turn.T, ((True, math.inf), turn, np.zeros(3))
    for deg in range(0, 90, 3):                            # the least rectangle round its footprint a plate takes, else the least
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        spin = np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])
        size = np.ptp(flat @ spin.T, axis=0)
        by = (bool(max(size[0], size[2]) > PLATE_M - 2.0 * AIR_M), float(size[0] * size[2]))
        if by < best[0]:
            best = (by, spin @ turn, size)
    _area, turn, size = best
    if min(size[0], size[2]) > PLATE_M - 2.0 * AIR_M - min(CORNER_M):           # no room beside the corner kept free nor behind it: over that, a quarter turned till its own outline leaves it
        quarter = np.array(((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)))
        ways = [np.linalg.matrix_power(quarter, k) @ turn for k in range(4)]
        sides = [np.ptp(points @ way.T, axis=0) for way in ways]
        turn, size = next(((way, side) for way, side in zip(ways, sides) if side[0] >= side[2] and not _cornered(points @ way.T)), (turn, size))
    low = (points @ turn.T).min(axis=0)
    return [(tri @ turn.T - low, c) for tri, c in tris], (float(size[0]), float(size[2]), float(size[1]))


def _cornered(points):
    """Whether what has its corners at `points` (n, 3) m, up y, laid AIR_M off the plate's front and its left edge, comes over the corner CORNER_M: its outline drawn tight round them from above."""
    import numpy as np
    from scipy.spatial import ConvexHull
    flat = (points - points.min(axis=0))[:, (0, 2)] + AIR_M
    (across, deep), sides = CORNER_M, ConvexHull(flat).equations
    off = sides[:, :2] @ np.array(((0.0, across, across, 0.0), (0.0, 0.0, deep, deep))) + sides[:, 2:]
    return not bool((off > 0.0).all(axis=1).any())       # known(two that bulge nowhere in are apart where a line along a side of one has the other beyond it)


def _corners(name):
    """(n, 3) m: the corners of a piece as it lies on its bed."""
    import numpy as np
    return np.concatenate([tri for tri, _c in laid(name)[0]])


def _first(name, a, d):
    """(x, z) m: where a plate's first piece lies: beside the corner kept free, behind it, or over it where its outline leaves that free."""
    behind = CORNER_M[1] + AIR_M
    if CORNER_M[0] + a <= PLATE_M - 2.0 * AIR_M:
        return CORNER_M[0] + AIR_M, AIR_M
    return AIR_M, AIR_M if behind + d > PLATE_M - AIR_M and not _cornered(_corners(name)) else behind


def plates(rows=PIECES):
    """[[(name, x, z, across, deep)]], a plate each: every piece of a leg (PIECES, as many as it takes) - or of
    `rows` -, its longer side along a row, laid the deepest first in the first row of the first plate with room for
    it - rows from the plate's front, AIR_M apart and off its edges, clear of its front left corner."""
    todo = sorted(((sorted(laid(name)[1][:2], reverse=True), name) for name, _s, _p, _w, count in rows
                   for _k in range(count)), key=lambda piece: (-piece[0][1], -piece[0][0]))
    out, rows = [], []                                     # rows: a plate's [[z, deep, the next x]]
    for (a, d), name in todo:
        for plate, lines in zip(out, rows):
            for line in lines:
                x = max(line[2], CORNER_M[0] + AIR_M) if line[0] < CORNER_M[1] + AIR_M else line[2]
                if d <= line[1] + 1e-9 and x + a <= PLATE_M - AIR_M:
                    break
            else:
                z = lines[-1][0] + lines[-1][1] + AIR_M
                if z + d > PLATE_M - AIR_M:
                    continue                               # no row with room, no room for a row: the next plate
                lines.append([z, d, AIR_M])
                line, x = lines[-1], AIR_M
            plate.append((name, x, line[0], a, d))
            line[2] = x + a + AIR_M
            break
        else:
            x, z = _first(name, a, d)
            out.append([(name, x, z, a, d)])
            rows.append([[z, d, x + a + AIR_M]])
    return out


def fitted(rows=PIECES):
    """{'pieces': how many a leg - or `rows` - prints, 'plates': how many plates they take, 'over': [the pieces
    that lie past a plate's edges or its height]}."""
    got = plates(rows)
    over = [name for name, _s, _p, _w, _c in rows if laid(name)[1][2] > TALL_M]
    over += [name for plate in got for name, x, z, a, d in plate if x + a > PLATE_M - AIR_M + 1e-9
             or z + d > PLATE_M - AIR_M + 1e-9]
    return {'pieces': sum(len(plate) for plate in got), 'plates': len(got), 'over': sorted(set(over))}


def drawn(plate):
    """[(tri, colour)]: a plate and the pieces on it (`plates`), each where it lies."""
    import numpy as np
    square = np.array([(0.0, 0.0), (PLATE_M, 0.0), (PLATE_M, PLATE_M), (0.0, PLATE_M)])
    out = em.rounded(square, -BED_M, 0.0, BED, r=0.001, steps=1)
    for name, x, z, a, _d in plate:
        tris, (across, _deep, _tall) = laid(name)
        if abs(a - across) > 1e-9:                         # turned a quarter: its depth along the row
            tris = [(tri[:, (2, 1, 0)] * (1.0, 1.0, -1.0) + (0.0, 0.0, across), c) for tri, c in tris]
        out += [(tri + (x, 0.0, z), c) for tri, c in tris]
    return out


def main(argv=None):
    """The plates told and drawn: known(form: its tiles, px, its views, deg and m, and its inks)."""
    from PIL import Image, ImageDraw
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out', nargs='?')
    parser.add_argument('--group', choices=('leg', 'trunk', 'upper', 'back', 'all'), default='leg')
    parser.add_argument('--stl', metavar='FOLDER', help='write the pieces there as they print: corners rounded, a STEP and an STL file each')
    args = parser.parse_args(argv)
    groups: dict[str, Any] = {'leg': PIECES, 'trunk': trunk(), 'upper': upper_printed.rows(), 'back': back(),
              'all': tuple((n, s, p, w, 2 * c) for n, s, p, w, c in PIECES) + trunk() + upper_printed.rows() + back()}
    chosen_rows = groups[args.group]
    got = plates(chosen_rows)
    for k, plate in enumerate(got):
        for name, x, z, a, d in plate:
            print('plate %d  %-24s %5.0f x %5.0f mm, %5.0f high, at %5.0f, %5.0f' % (
                k + 1, name, 1e3 * a, 1e3 * d, 1e3 * laid(name)[1][2], 1e3 * x, 1e3 * z))
    print(fitted(chosen_rows))
    if args.group == 'leg':
        for name, wide, long in cut():
            print('cut, not printed: %-12s %.0f mm round, %.0f mm long' % (name, 1e3 * wide, 1e3 * long))
    if args.stl:
        os.makedirs(args.stl, exist_ok=True)
        for name, *_row in chosen_rows:
            files, left = chamfered.written(name, args.stl)
            print('%s%s' % (', '.join(files), ', %d corners sharp' % left if left else ''))
    if args.out:
        px, wide = 760, min(4 if len(got) > 6 else 3, len(got))
        sheet = Image.new('RGB', (px * wide, (px + 30) * -(-len(got) // wide)), m.PAPER)
        pen = ImageDraw.Draw(sheet)
        for k, plate in enumerate(got):
            view = m.draw(drawn(plate), yaw=25.0, pitch=50.0, px=px, half=0.62 * PLATE_M,
                          centre=(0.5 * PLATE_M, 0.02, 0.5 * PLATE_M))
            at = (px * (k % wide), (px + 30) * (k // wide))
            sheet.paste(view, (at[0], at[1] + 30))
            label = ', '.join(n.removeprefix('upper ').removeprefix('trunk ').removeprefix('back coaxplate_') for n, *_at in plate)
            pen.text((at[0] + 12, at[1] + 8), 'plate %d (%d pcs): %s' % (k + 1, len(plate), label[:78]),
                     fill=(220, 220, 220))
        sheet.save(args.out)
        print(args.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
