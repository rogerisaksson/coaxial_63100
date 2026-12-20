"""A coupon to print before the robot's pieces: their fits, each a step tight and a step loose.

    python -X utf8 tools/render/coupon.py [OUT.png [OUT.step]]   # the coupon told, drawn and laid as a solid

A print's bores come out a little under their drawing and its walls a little over, by the printer, the nozzle and
the roll of filament on it: a fit drawn to the tenth is right on one desk and wrong on the next. The coupon is the
fits of the robot's pieces laid side by side on one small bar, each as drawn and STEP mm tighter and looser
(`fits`): a pocket for every heat-set insert and a clearance bore for every tie rod and screw of the library's
threads (`materials.toml`'s [fasteners]), a socket for every carbon tube the build bonds a print on (its stock
sizes, `[tubes]`, from the bone's 40 mm down to SOCKETS of them, the bond's line `knee_loads.BOND` round the
tube), fins of two, three and four lines of the nozzle - the ribs' and the walls' depths (`ribbed.LINE`) - and a
ramp at 45 degrees with a steeper one beside it. What fits on the coupon is what the pieces are printed with: the
step that took the insert, passed the rod and slid on the tube is told to the slicer as its hole and its wall
compensation before a single piece is laid - no piece is the first test of a fit.
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render.ribbed import LINE  # noqa: E402

#: How far a fit is drawn tighter and looser than its drawing, mm; how many of the stock tubes, the widest first
#: from the bones', get a socket; the bar's depth, the wall left between two bores, a row's width, a socket's
#: height, mm.
STEP, SOCKETS, DEEP, GAP, ACROSS, TALL = 0.1, 4, 10.0, 3.0, 14.0, 8.0
#: The widest tube a socket is laid for, the bones', mm.
BONE_MM = 40.0


def fits():
    """[(what, its size, mm as drawn, [mm as laid: tighter, as drawn, looser])]: the fits the coupon holds - an
    'insert' pocket and a 'bore' for each thread, a 'socket' for each tube bonded in, a 'fin' for each wall."""
    from machine.body import mechatronics
    from tools.render import knee_loads as kl
    mat = mechatronics.materials()
    out = []
    for size, (clear, bore, _length) in sorted(mat['fasteners'].items()):
        out += [('insert', size, float(bore)), ('bore', size, float(clear))]
    wide = sorted({float(d) for d, _wall in mat['tubes']['stock'] if float(d) <= BONE_MM}, reverse=True)[:SOCKETS]
    out += [('socket', '%g' % d, d + 2.0 * kl.BOND) for d in wide]
    out += [('fin', '%d lines' % n, n * LINE) for n in (2, 3, 4)]
    return [(what, size, drawn, [round(drawn + k * STEP, 3) for k in (-1, 0, 1)]) for what, size, drawn in out]


def _bar(rows, long):
    """The bar `long` mm with its `rows` of `fits`: the pockets in the near one, the bores in the far one."""
    import cadquery as cq
    from machine.body import mechatronics
    lengths = {size: float(v[2]) for size, v in mechatronics.materials()['fasteners'].items()}
    part: Any = cq.Workplane('XY').box(long, 2.0 * ACROSS, DEEP, centered=False).edges('|Z').fillet(2.0)
    for k, row in enumerate(rows):
        x = GAP
        for what, size, _drawn, laid in row:
            low = DEEP - lengths[size] - LINE if what == 'insert' and lengths[size] + LINE < DEEP else 0.0
            for width in laid:
                part = part.cut(cq.Workplane('XY').workplane(offset=low).center(x + 0.5 * laid[-1], (k + 0.5) * ACROSS)
                                .circle(0.5 * width).extrude(DEEP - low))
                x += laid[-1] + GAP
    return part


def _socketed(part, sockets):
    """`part` with a ring for each of the `sockets` of `fits`, on a foot that joins them to the bar."""
    import cadquery as cq
    y = 2.0 * ACROSS + 2.0
    for _what, _size, drawn, laid in sockets:
        x = 0.0
        for width in laid:
            outer = 0.5 * width + 4.0 * LINE
            ring = (cq.Workplane('XY').center(x + outer, y + outer).circle(outer).circle(0.5 * width).extrude(TALL))
            foot = cq.Workplane('XY').center(x + outer, y - 1.0).rect(2.0 * outer, 4.0).extrude(2.0 * LINE)
            part, x = part.union(ring).union(foot), x + 2.0 * outer + 2.0
        y += drawn + 8.0 * LINE + 2.0
    return part


def _finned(part, fins, x):
    """(`part` with the `fins` of `fits` stood from `x` on, where they end): known(form: a fin's length and its foot's,
    shares of ACROSS)."""
    import cadquery as cq
    for _what, _size, _drawn, laid in fins:
        fin = cq.Workplane('XY').center(x + 0.5 * laid[1], ACROSS).rect(laid[1], 1.6 * ACROSS).extrude(2.0 * DEEP)
        foot = cq.Workplane('XY').center(x - 1.0, ACROSS).rect(4.0 + laid[1], 1.6 * ACROSS).extrude(2.0 * LINE)
        part, x = part.union(fin).union(foot), x + laid[1] + 4.0
    return part, x


def solid():
    """The coupon as a CadQuery solid, mm, its print's way up z: a bar with a row of pockets and a row of bores,
    the sockets' rings beside it on a common foot, the fins and the two ramps at its end: known(form: the ramps' leans,
    deg)."""
    import cadquery as cq
    of = {what: [f for f in fits() if f[0] == what] for what in ('insert', 'bore', 'socket', 'fin')}
    rows = [of['insert'], of['bore']]
    long = max(sum(3.0 * (f[3][-1] + GAP) for f in row) for row in rows) + GAP
    part, x = _finned(_socketed(_bar(rows, long), of['socket']), of['fin'], long + 2.0)
    for steep in (45.0, 55.0):                           # a ramp leaning out over nothing: 45 degrees, and past it
        reach = DEEP * math.tan(math.radians(steep))
        ramp = (cq.Workplane('XZ').polyline([(0.0, 0.0), (4.0, 0.0), (4.0 + reach, DEEP), (reach, DEEP)]).close()
                .extrude(-ACROSS).translate((x, 0.0, 0.0)))
        foot = cq.Workplane('XY').center(x - 1.0, 0.5 * ACROSS).rect(6.0, ACROSS).extrude(2.0 * LINE)
        part, x = part.union(ramp).union(foot), x + reach + 8.0
    return part


def told():
    """The coupon's lines: each fit, as drawn and as laid, in the order it stands on the bar."""
    return ['%-7s %-8s drawn %6.2f mm, laid %s' % (what, size, drawn, ' / '.join('%.2f' % v for v in laid))
            for what, size, drawn, laid in fits()]


def main(argv=None):
    """The coupon told, drawn and laid as a solid: known(form: the picture's side, px, and its half width, mm to m)."""
    import cadquery as cq
    from tools.render import elbow_mount as em, mounting, ribbed_solid, solids
    paths = (sys.argv[1:] if argv is None else argv)[:2]
    part = solid()
    tris, shape = ribbed_solid.faces(part), part.val()
    low, high = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
    print('\n'.join(told()))
    print('%.0f x %.0f x %.0f mm, %.1f cm3, %.2f cm2 hung past 45 degrees (the steeper ramp is meant to)' % (
        *(high - low)[[0, 2, 1]], float(getattr(shape, 'Volume')()) * 1e-3, solids.printable(tris)['over_cm2']))
    for k, path in enumerate(paths):
        if k:
            cq.exporters.export(part, path)
        else:
            mounting.draw([(1e-3 * t, em.FRAME) for t in tris], yaw=30.0, pitch=45.0, px=1100,
                          half=0.6e-3 * float((high - low).max()), centre=tuple(0.5e-3 * (low + high))).save(path)
        print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
