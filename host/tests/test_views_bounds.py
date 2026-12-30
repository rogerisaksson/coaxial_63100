"""What a division by nothing throws far off asks for no memory: crossings, points, voxels, the FE."""
import subprocess
import sys
import tracemalloc

from machine import sown
from machine.errors import MachineError
from tools.dev.focus import chosen
from views_kit import Report

#: The most memory what refuses may have asked for on the way, MB, and what a crossing of a few hundred triangles may, whatever their size; the
#: most the knee's spigot may hold solved at 2 mm, its python and its numpy with it, GB: factorised it held 4.3.
REFUSED_MB, CROSSED_MB, SOLVED_GB = 1.0, 64.0, 1.5
#: The spigot's margins at 2 mm as a factorised matrix read them, under the loads the build states its knee bears, and how near the steps read
#: them.
SPIGOT, WITHIN = {'mouth': 1.5408, 'flange': 2.6684, 'collar': 1.2196}, 1e-3


def _asked(ask, *given):
    """(what `ask` answers what is `given`, or how it is refused, the most memory it held on the way, MB)."""
    import numpy as np
    tracemalloc.start()
    try:
        with np.errstate(divide='ignore', invalid='ignore'):
            got = ask(*given)
    except MachineError as refused:
        got = str(refused)
    most = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    return got, round(most / 2 ** 20, 2)


def _thrown(far):
    """A small piece [(tri, colour)], a corner of it `far` m off."""
    import numpy as np
    return [(np.array(((0.0, 0.0, 0.0), (0.04, 0.0, 0.0), (0.0, 0.03, 0.01))), 0),
            (np.array(((0.0, 0.0, 0.0), (far, 0.0, 0.0), (0.0, 0.01, 0.0))), 0)]


def test_what_is_thrown_far_off_is_refused_before_it_is_laid(report):
    """A corner a division by nearly nothing threw 100 km off, one thrown without end and one that is no number: whoever lays points, voxels, a mesh or
    a finer cut of it, or draws it, refuses in words before any memory is asked, as each does a step of nought; a voxelled piece of too many is too."""
    import types
    import numpy as np
    from coaxial.graphics import shapes
    from tools.render import clips, knee_mount, knee_topo, roomed, topo

    def drawn(tris):
        """A body of `tris` told by its points, as the page draws a garment."""
        n = 3 * len(tris)
        return shapes.sampled(types.SimpleNamespace(corners=np.concatenate([t for t, _c in tris]), normals=np.zeros((n, 3)), uv=np.zeros((n, 2)),
                                                    materials=np.zeros(n, int), index=np.arange(n).reshape(-1, 3), parts=[0]), np.zeros(len(tris), int))
    box = lambda tris: (np.min([t for t, _c in tris], axis=(0, 1)), np.max([t for t, _c in tris], axis=(0, 1)))
    asks = {'points': knee_mount.points, "a print's room": lambda tris: topo.filled(tris, (0.0, 1.0, 0.0), 3.0),
            'a finer cut': lambda tris: clips.finer(tris, 0.004), 'a grid': lambda tris: roomed.Grid(*box(tris), 0.003),
            'a mesh': lambda tris: knee_topo.grid(*box(tris), 0.003, None), 'a drawn body': drawn}
    for name, ask in asks.items():
        _asked(ask, _thrown(np.nan))                     # the modules it reads as it is first asked: no memory of the piece's
        got = [_asked(ask, _thrown(far)) for far in (1e5, np.inf, np.nan)]
        report.check('%s of a corner far off, endless or none: refused, nothing asked for' % name,
                     all(isinstance(said, str) and said.startswith('refused: ') and mb < REFUSED_MB for said, mb in got), got)
    nought = [_asked(knee_mount.points, _thrown(0.02), 0.0), _asked(roomed.Grid, (0.0,) * 3, (0.1,) * 3, 0.0)]
    report.check('a step of nought: refused', all(isinstance(said, str) and mb < REFUSED_MB for said, mb in nought), nought)
    report.check('the small piece itself is drawn', len(drawn(_thrown(0.02))[0][0]) > 6)
    many = _asked(roomed.crossed, np.zeros((1, 3, 3)), 1.0, (4000, 4000, 4000))
    report.check('a room of 64 000 million cells: refused', isinstance(many[0], str) and many[1] < REFUSED_MB, many)


def test_triangles_of_every_size_are_tried_alike(report):
    """`clips.crossed` over triangles from 2 mm to 3 m across counts what every pair tried counts, and asks for no more where they are large: on one
    grid of 6 mm one 5 m across marked 580 million cells. One that is no number is refused."""
    import numpy as np
    from tools.render import clips

    def soup(rng, n, sizes):
        return [(t, 0) for t in sown.uniform(rng, 0.0, 0.25, (n, 1, 3)) + rng.normal(0.0, 1.0, (n, 3, 3)) * rng.choice(sizes, (n, 1, 1))]

    def every(a, b):
        i, j = np.divmod(np.arange(len(a) * len(b)), len(b))
        one, other = np.array([t for t, _c in a])[i], np.array([t for t, _c in b])[j]
        return int(np.any([clips._pierced(p[:, k], p[:, (k + 1) % 3], q[:, 0], q[:, 1], q[:, 2])
                           for p, q in ((one, other), (other, one)) for k in range(3)], axis=0).sum())
    rows = []
    for seed, sizes in enumerate(((0.002, 0.01), (0.002, 0.05, 0.3), (0.01, 3.0))):
        rng = np.random.default_rng(seed)
        a, b = soup(rng, 200, sizes), soup(rng, 240, sizes)
        rows.append((*_asked(clips.crossed, a, b), every(a, b)))
    report.check('as many as every pair tried, small and large among one another', all(got == want > 0 for got, _mb, want in rows), rows)
    report.check('and no more memory where they are large', max(mb for _got, mb, _want in rows) < CROSSED_MB, rows)
    far, none = _asked(clips.crossed, _thrown(1e5), _thrown(0.02)), _asked(clips.crossed, _thrown(np.nan), _thrown(0.02))
    report.check('a corner 100 km off is tried like any, one that is no number refused',
                 isinstance(far[0], int) and far[1] < REFUSED_MB and isinstance(none[0], str), (far, none))


def test_the_spigots_elements_are_solved_in_little(report):
    """`knee_loads.fem` at 2 mm by conjugate gradients (`topo_solve.moved`): the margins a factorised matrix read, in a process that holds
    under SOLVED_GB by the system's own count. Factorised it filled, 4.3 GB of it here and 9.9 at 1.5 mm, a desk's all at 1."""
    import json
    from tools.dev import background
    code = 'import json; from tools.render import knee_loads as kl; print(json.dumps(kl.judged(kl.fem(kl.sizes(), 2.0))[1]))'
    with background.Counted([sys.executable, '-X', 'utf8', '-c', code], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as run:
        out, fault = run.communicate()
        held = run.most_gb()
    got = json.loads(out) if run.returncode == 0 else {}
    report.check('the margins of a factorised matrix, within a thousandth',
                 got.keys() == SPIGOT.keys() and all(abs(got[k] / SPIGOT[k] - 1.0) < WITHIN for k in SPIGOT), got or fault[-400:])
    if held is None:
        report.skip('and little held', 'nothing counts a process here')
    else:
        report.check('and little held', held < SOLVED_GB, '%.2f GB' % held)


def test_what_no_step_solves_is_refused(report):
    """`topo_solve.moved`: a voxel of no modulus leaves freedoms nothing stiffens, and Jacobi's step divides by them; a load that is no number and a
    piece that nothing holds have no answer. Each is refused in words, where a last step short of an answer was read as one."""
    import numpy as np
    from tools.render import knee_topo as kt, topo, topo_solve
    c = topo.trial()
    _mesh, basis, cells, fixed, loads = topo.meshed(c)
    every, young, k0 = np.arange(basis.N), np.full(len(cells), 7e3), kt.unit(c['h'])
    solved = lambda moduli, asked, free: _asked(topo_solve.moved, basis, k0, moduli, asked, free, [None])[0]
    held = np.setdiff1d(every, fixed)
    got = {'a voxel of no modulus': solved(np.where(np.arange(len(cells)) == len(cells) - 1, 0.0, young), loads, held),
           'a load that is no number': solved(young, [loads[0] * np.nan], held), 'a piece nothing holds': solved(young, loads, every)}
    report.check('each refused in words', all(isinstance(said, str) and said.startswith('refused: ') for said in got.values()), got)
    sound = solved(young, loads, held)
    report.check('the same piece, held and loaded, answers', not isinstance(sound, str) and np.isfinite(sound[0]).all(), type(sound).__name__)


ROSTER = [test_what_is_thrown_far_off_is_refused_before_it_is_laid, test_triangles_of_every_size_are_tried_alike,
          test_the_spigots_elements_are_solved_in_little, test_what_no_step_solves_is_refused]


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
