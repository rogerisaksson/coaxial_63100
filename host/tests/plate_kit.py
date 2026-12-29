"""A guard is one even plate over what it covers (`coaxial.graphics.guard_slab`, `thin_plate`)."""
import numpy as np


def _slab(shell, hard, half=20.0):
    """A guard 100 mm tall over a trunk's side told by `shell` and `hard`, rows of (height, deg round, how far out), m: its slab."""
    from coaxial.graphics.guard_slab import Slab
    lies, stands = (np.stack([r * np.cos(np.radians(w)), y, r * np.sin(np.radians(w))], 1) for y, w, r in (np.asarray(rows, float).T for rows in (shell, hard)))
    return Slab((lies, stands, 0.0075), 1.0, (0.1, 0.0), 0.0, half, (6.0, 0.0, 0.0))


def test_a_guard_is_one_even_plate(report):
    """A guard over what it covers (`guard_slab.Slab`, `thin_plate`): over a gap 30 mm long and 40 deep between two parts the plate
    runs on, over a rod's end it rises without a step, a part that stands beside its rim it passes by."""
    y, way = (grid.ravel() for grid in np.meshgrid(np.linspace(0.0, 0.1, 41), np.linspace(-30.0, 30.0, 61)))
    round_, gapped = np.full(len(y), 0.08), np.where(np.abs(y - 0.05) < 0.015, 0.04, 0.08)
    none, up = np.zeros((0, 3)), np.linspace(0.005, 0.095, 91)
    rod = np.array([(0.05 + 0.004 * np.sin(t), 5.0 + 3.0 * np.cos(t), 0.095) for t in np.linspace(0.0, 6.0, 40)])
    horn = np.array([(h, w, 0.16) for h in np.linspace(0.0, 0.1, 21) for w in np.linspace(17.0, 30.0, 27)])
    middle = {name: _slab(np.stack([y, way, r], 1), hard).reached(up, np.zeros(len(up)))
              for name, r, hard in (('bare', round_, none), ('gap', gapped, none), ('rod', round_, rod), ('horn', round_, horn))}
    over_rod = _slab(np.stack([y, way, round_], 1), rod).reached(rod[:, 0], np.radians(rod[:, 1]))
    told = {name: (1e3 * float(at.min()), 1e3 * float(at.max())) for name, at in middle.items()}
    report.check('over a shell alone a plate lies on it, within a millimetre', all(abs(v - 80.0) < 1.0 for v in told['bare']), told['bare'])
    report.check('over a gap 40 mm deep between two parts the plate sinks a quarter of it at the most', told['gap'][0] > 70.0, told['gap'])
    report.check("a rod's end 15 mm proud is passed a guard's air over it, on a slope no steeper than 1 in 1",
                 float(over_rod.min()) > 0.095 + 0.0075 - 3e-4 and float(np.abs(np.diff(middle['rod']) / np.diff(up)).max()) < 1.0,
                 '%.1f mm over, slope %.2f' % (1e3 * float(over_rod.min()) - 95.0, float(np.abs(np.diff(middle['rod']) / np.diff(up)).max())))
    report.check('a horn beside its rim leaves it where it lay', abs(told['horn'][1] - told['bare'][1]) < 1.0, told['horn'])
