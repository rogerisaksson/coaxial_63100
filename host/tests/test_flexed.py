"""A frame that gives: its elements against theory, its few modes in real time against them all.

The elements are `tools.render.shells`', held to plate, strip and tube theory; the modes `machine.aircraft.flexed`'s."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: A sheet of (E, nu), Pa, THICK m; a strip LONG by WIDE m of it, laid in cells a third of its width.
E, NU, THICK, LONG, WIDE = 70e9, 0.3, 0.0025, 0.2, 0.05
G = 0.5 * E / (1.0 + NU)


def _grid(wide, long, n, m):
    """(points, triangles, the nodes' numbers (n + 1, m + 1)) of a flat sheet, its cells cut either way in turn."""
    import numpy as np
    x, z = np.meshgrid(np.linspace(0.0, wide, n + 1), np.linspace(0.0, long, m + 1), indexing='ij')
    at, cells = np.arange(x.size).reshape(n + 1, m + 1), []
    for i in range(n):
        for j in range(m):
            a, b, c, d = at[i, j], at[i + 1, j], at[i + 1, j + 1], at[i, j + 1]
            cells += [(a, b, c), (a, c, d)] if (i + j) % 2 else [(a, b, d), (b, c, d)]
    return np.stack([x.ravel(), 0.0 * x.ravel(), z.ravel()], 1), np.array(cells), at


def _strip(n=6, m=24):
    """(a strip as a `shells.Frame`, its nodes' numbers)."""
    from tools.render import shells
    points, cells, at = _grid(WIDE, LONG, n, m)
    frame = shells.Frame(points)
    frame.shell(cells, THICK, (E, G, NU))
    return frame, at


def _held(frame, fixed, load):
    """The moves (n, 6) of a `frame` clamped at the nodes `fixed`, under `load` {node: six}."""
    import numpy as np
    from scipy.sparse.linalg import splu
    stiff, _mass = frame.laid()
    f, moved = np.zeros(stiff.shape[0]), np.zeros(stiff.shape[0])
    for node, six in load.items():
        f[6 * node:6 * node + 6] += six
    free = np.setdiff1d(np.arange(len(f)), (6 * np.asarray(fixed)[:, None] + np.arange(6)).ravel())
    moved[free] = splu(stiff[free][:, free].tocsc()).solve(f[free])
    return moved.reshape(-1, 6)


def test_a_strip_bends_and_twists_as_theory_has_it(report):
    """A cantilever's tip between a beam's and a wide plate's, its root's stress, its twist a thin strip's."""
    frame, at = _strip()
    moved = _held(frame, at[:, 0], {int(k): (0.0, 10.0 / 7.0, 0.0, 0.0, 0.0, 0.0) for k in at[:, -1]})
    bent = 10.0 * LONG ** 3 / (3.0 * E * WIDE * THICK ** 3 / 12.0)
    tip, root = float(moved[at[3, -1], 1]), float(frame.stress(moved)[0].max())
    report.check('a strip\'s tip gives between a beam\'s and a wide plate\'s', (1.0 - NU * NU) * bent < tip < 1.01 * bent,
                 '%.3f mm, %.3f to %.3f' % (1e3 * tip, 1e3 * (1.0 - NU * NU) * bent, 1e3 * bent))
    told = 6.0 * 10.0 * LONG / (WIDE * THICK ** 2)
    report.check('its root is stressed as a beam\'s to a twentieth', abs(root / told - 1.0) < 0.05, '%.1f of %.1f MPa' % (1e-6 * root, 1e-6 * told))
    moved = _held(frame, at[:, 0], {int(at[0, -1]): (0.0, -10.0, 0.0, 0.0, 0.0, 0.0), int(at[-1, -1]): (0.0, 10.0, 0.0, 0.0, 0.0, 0.0)})
    twist = float(moved[at[-1, -1], 1] - moved[at[0, -1], 1]) / WIDE
    thin = 10.0 * WIDE * LONG / (G * WIDE * THICK ** 3 / 3.0 * (1.0 - 0.63 * THICK / WIDE))
    report.check('it twists as a thin strip does, less what its clamped end holds', 0.85 < twist / thin < 1.0, '%.4f of %.4f rad' % (twist, thin))


#: A square tube, m: its side, its length, its wall, how wide it is slit; the film over its far end that holds its shape and lets it
#: warp; the moment about it, N m.
SIDE, TUBE, WALL, SLIT, FILM, MOMENT = 0.04, 0.3, 0.001, 2e-5, 0.0002, 20.0


def _turned(slit, n=6, rows=24):
    """The turn, rad, of the tube's far end under MOMENT, its near end clamped; `slit` along one edge: that edge two."""
    import numpy as np
    from tools.render import shells
    way = [(k * SIDE / n, 0.0) for k in range(n)] + [(SIDE, k * SIDE / n) for k in range(n)]
    ring = np.array(way + [(SIDE - x, SIDE - y) for x, y in way] + [(0.0, SLIT)] * slit)
    m, last, middle = len(ring), rows * len(ring), np.array([0.5 * SIDE, 0.5 * SIDE])
    points = [(x, y, z) for z in np.linspace(0.0, TUBE, rows + 1) for x, y in ring] + [(*middle, TUBE)]
    cells = [cell for i in range(rows) for j in range(4 * n) for a, b in [(i * m + j, i * m + (j + 1) % m)]
             for cell in ((a, b, b + m), (a, b + m, a + m))]
    frame = shells.Frame(np.array(points))
    frame.shell(np.array(cells), WALL, (E, G, NU))
    frame.shell(np.array([(last + j, last + (j + 1) % m, len(points) - 1) for j in range(4 * n)]), FILM, (E, G, NU))
    arm = ring - middle
    push = MOMENT / float((arm ** 2).sum())
    moved = _held(frame, range(m), {last + j: (-push * y, push * x, 0.0, 0.0, 0.0, 0.0) for j, (x, y) in enumerate(arm)})[last:last + m, :2]
    arm, moved = arm - arm.mean(axis=0), moved - moved.mean(axis=0)
    return float((arm[:, 0] * moved[:, 1] - arm[:, 1] * moved[:, 0]).sum() / (arm ** 2).sum())


def _warped():
    """The slit tube's turn, rad, by Vlasov: its section free to warp at its far end and none at the clamped one."""
    import numpy as np
    s = np.linspace(0.0, 4.0 * SIDE, 1601)
    x, y = np.interp(s, SIDE * np.arange(5), SIDE * np.array([0, 1, 1, 0, 0])), np.interp(s, SIDE * np.arange(5), SIDE * np.array([0, 0, 1, 1, 0]))
    swept = np.r_[0.0, np.cumsum(x[:-1] * y[1:] - x[1:] * y[:-1])]
    plane = np.stack([np.ones_like(x), x, y], 1)
    warp = swept - plane @ np.linalg.lstsq(plane, swept, rcond=None)[0]         # about its shear centre
    warping, still = WALL * float(np.trapezoid(warp ** 2, s)), 4.0 * SIDE * WALL ** 3 / 3.0
    rate = math.sqrt(G * still / (E * warping))
    return MOMENT / (G * still) * (TUBE - math.tanh(rate * TUBE) / rate)


def test_a_closed_section_holds_a_twist_and_an_open_one_does_not(report):
    """A square tube against Bredt's, and the same slit along an edge against Vlasov's: twelve times as far."""
    closed, slit, bredt, vlasov = _turned(False), _turned(True), MOMENT * TUBE / (G * SIDE ** 3 * WALL), _warped()
    report.check('a closed tube twists as Bredt has it to a fiftieth', abs(closed / bredt - 1.0) < 0.02, '%.5f of %.5f rad' % (closed, bredt))
    report.check('slit along an edge it twists as Vlasov has it to a tenth', abs(slit / vlasov - 1.0) < 0.1, '%.4f of %.4f rad' % (slit, vlasov))


def test_a_free_strip_swings_as_a_beam(report):
    """The strip's first two bending modes free, against the free beam's."""
    frame, _at = _strip()
    hz = frame.modes(4)[0]
    told = [k * k / (2.0 * math.pi) * math.sqrt(E * THICK ** 2 / (12.0 * 1550.0)) / LONG ** 2 for k in (4.7300, 7.8532)]
    near = [min(abs(float(f) / t - 1.0) for f in hz) for t in told]
    report.check('a free strip swings at a free beam\'s first two rates to a fiftieth', max(near) < 0.02, '%s of %s Hz' % (
        [round(float(f)) for f in hz], [round(t) for t in told]))


def _folded():
    """(two strips bonded along an edge at a right angle, a rod from one's end to the other's; the nodes of its two far corners)."""
    import numpy as np
    from tools.render import shells
    points, cells, at = _grid(WIDE, LONG, 4, 16)
    up = np.stack([points[:, 1], points[:, 0], points[:, 2]], 1)                       # the same strip stood on its first edge
    new = {int(n): (int(at[0, j]) if i == 0 else len(points) + k) for k, (i, j, n) in enumerate((i, j, at[i, j]) for i in range(5) for j in range(17))}
    whole = np.concatenate([points, np.zeros((len(new), 3))])
    for n, k in new.items():
        whole[k] = up[n]
    used = sorted({*map(int, cells.ravel()), *(new[int(n)] for n in cells.ravel())})
    row = {n: k for k, n in enumerate(used)}
    frame = shells.Frame(whole[used])
    frame.shell(np.vectorize(row.get)(cells), THICK, (E, G, NU))
    frame.shell(np.vectorize(lambda n: row[new[int(n)]])(cells), THICK, (E, G, NU))
    corners = row[int(at[-1, -1])], row[new[int(at[-1, 0])]]
    frame.beam([corners], (1e-10, 2e-10, 1e-5), (E, G))
    return frame, corners


def test_a_frame_turned_as_one_body_costs_nothing_and_free_gives_what_its_modes_do(report):
    """No spring of a folded frame's elements holds it to the ground: a plate's turn about its own normal was held so, and a frame of plates and
    rods swung on that. Free, its loads in balance, it gives what its modes in all do."""
    import numpy as np
    frame, (a, b) = _folded()
    stiff, _mass = frame.laid()
    moves = frame.six_moves()
    cost = max(float(moves[:, k] @ (stiff @ moves[:, k])) for k in range(6)) / float(stiff.diagonal().max())
    report.check('moved or turned as one body it costs nothing', cost < 1e-12, '%.1e of its stiffest' % cost)
    load = {a: np.array([0.0, 3.0, 0.0, 0.0, 0.0, 0.0]), b: np.array([4.0, 0.0, 0.0, 0.0, 0.0, 0.0])}
    moved = frame.freely(load)
    given = sum(float(six @ moved[n]) for n, six in load.items())
    hz, shapes = frame.modes(60)
    summed = float(sum((sum(six @ shapes[n, :, m] for n, six in load.items()) / (2.0 * math.pi * hz[m])) ** 2 for m in range(60)))
    report.check('and it gives what its first sixty modes do, to a twentieth and no less', 0.95 < summed / given <= 1.0 + 1e-6, '%.3e of %.3e J' % (summed, given))


def test_its_few_modes_stand_where_the_whole_of_it_does(report):
    """`Flexed` of the strip at its four corners under a lasting load: where the elements have them, whatever it steps; stepped
    at half the tick, the same to the bit's few last; let go, it dies at its own rate."""
    import numpy as np
    from machine.aircraft import flexed
    from tools.render import shells
    frame, at = _strip()
    hubs = [int(at[i, j]) for i in (0, -1) for j in (0, -1)]
    rows = shells.reduced(frame, hubs, many=12)
    loads = np.zeros((4, 6))
    loads[:, 1], loads[1, 4] = (2.0, -1.0, 1.5, 0.5), 0.02
    whole = frame.freely({hub: six for hub, six in zip(hubs, loads)})[hubs]
    for many in (3, 8):
        flex = flexed.Flexed(rows, 2e-3, stepped=many, name='strip')
        for _ in range(4000):
            flex.step(loads)
        off = float(np.abs(np.concatenate([flex.move, flex.turn], 1) - whole).max())
        report.check('%d modes stepped stand where the elements do under a lasting load' % many, off < 1e-9 + 1e-6 * float(np.abs(whole).max()),
                     'off %.1e of %.1e' % (off, float(np.abs(whole).max())))
    one, two = flexed.Flexed(rows, 2e-3, name='strip'), flexed.Flexed(rows, 1e-3, name='strip')
    for k in range(50):
        push = loads * math.sin(0.3 * k)
        one.step(push)
        two.step(push)
        two.step(push)
    off = float(np.abs(one.turn - two.turn).max() / np.abs(one.turn).max())
    report.check('a tick is its motion solved, not stepped: two halves come where one whole does', off < 1e-9, '%.1e' % off)
    first = flexed.Flexed(rows, 1e-4, stepped=1, name='strip')
    first.step(loads)
    begun = float(np.abs(first.modes[0]))
    for _ in range(int(round(1e4 / rows['hz'][0]))):
        first.step(np.zeros((4, 6)))
    want = math.exp(-2.0 * math.pi * float(rows['damping'][0]))
    report.check('let go, a mode is down by its own damping a swing on', abs(float(np.abs(first.modes[0])) / begun - want) < 0.05,
                 '%.3f of %.3f' % (float(np.abs(first.modes[0])) / begun, want))


def test_what_a_skin_shows_to_the_air_is_its_normal_move_over_its_face(report):
    """`Frame.skinned` of a sheet moved whole across itself, along itself and tilted; of a rod the same."""
    import numpy as np
    from tools.render import shells
    frame, _at = _strip(4, 12)
    n = len(frame.points)
    shapes = np.zeros((n, 6, 3))
    shapes[:, 1, 0], shapes[:, 0, 1] = 1.0, 1.0
    shapes[:, 1, 2] = frame.points[:, 2] / LONG
    got, face = frame.skinned(shapes), WIDE * LONG
    report.check('a sheet moved across itself shows its whole face, along itself none, tilted a third',
                 abs(got[0] / face - 1.0) < 1e-9 and got[1] < 1e-12 and abs(got[2] / face - 1.0 / 3.0) < 2e-3, str(got / face))
    rod = shells.Frame([(0.0, 0.0, 0.0), (0.0, 0.0, 0.1), (0.0, 0.0, 0.2)])
    rod.beam([(0, 1), (1, 2)], (1e-9, 2e-9, math.pi * 0.005 ** 2), (E, G))
    moves = np.zeros((3, 6, 2))
    moves[:, 0, 0], moves[:, 2, 1] = 1.0, 1.0
    got = rod.skinned(moves)
    report.check('a rod moved across itself shows its length by its width, along itself none', abs(got[0] - 0.2 * 0.01) < 1e-9 and got[1] < 1e-12, str(got))


ROSTER = (test_a_strip_bends_and_twists_as_theory_has_it, test_a_closed_section_holds_a_twist_and_an_open_one_does_not,
          test_a_free_strip_swings_as_a_beam, test_a_frame_turned_as_one_body_costs_nothing_and_free_gives_what_its_modes_do,
          test_its_few_modes_stand_where_the_whole_of_it_does,
          test_what_a_skin_shows_to_the_air_is_its_normal_move_over_its_face)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
