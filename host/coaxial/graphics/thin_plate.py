"""A thin plate laid over an obstacle: bent the least, drawn in lightly, nowhere under what it covers.

    lain = thin_plate.over(v, u, reach, half)     # over points `reach` m out at the shares (v, u) of its `half` sizes, m
    lain = thin_plate.through(v, u, reach)        # through them, where they are a plane's or a round's
    out = thin_plate.at(lain, v, u)               # how far out it lies there, m

The plate is a sheet of cubic splines, SPLINES down it and as many across. Of all sheets nowhere under the points it is the one
that bends the least, with PULL a light pull inward: a least distance under inequalities, solved exactly by non-negative least
squares (Lawson and Hanson, Solving Least Squares Problems, chapter 23). So the sheet rests on a few points and runs evenly
between them, where a surface read a cell at a time lies in lumps.
"""
import math

#: The sheet's splines each way, the cells each way in which the furthest point alone is held clear of, and how many steps a
#: cell the search for the points it rests on may take.
SPLINES, CELLS, STEPS = 9, 33, 20
#: The pull inward against the bending: with a quarter of it a cup is a flat disc, with three times as much it lies in lumps.
PULL = 20.0


def _cubic(share):
    """(n, SPLINES): each spline's share at the places `share`, -1 to 1 along the sheet."""
    from coaxial.model.blocks import numpy as np
    x = np.abs((share[:, None] + 1.0) * (0.5 * (SPLINES - 3)) + 1.0 - np.arange(SPLINES))
    return np.where(x < 1.0, 2.0 / 3.0 - x * x + 0.5 * x ** 3, np.clip(2.0 - x, 0.0, None) ** 3 / 6.0)


def _terms(v, u):
    """(n, SPLINES^2): the sheet's splines at the places (`v`, `u`)."""
    return (_cubic(v)[:, :, None] * _cubic(u)[:, None, :]).reshape(len(v), -1)


def _furthest(v, u, reach):
    """The numbers of the points that reach furthest out, one of each cell of the sheet."""
    from coaxial.model.blocks import numpy as np
    order = np.argsort(reach, kind='stable')[::-1]
    row, column = (np.rint(0.5 * CELLS * share[order]).astype(np.int64) for share in (v, u))
    return order[np.unique(row * 2 * CELLS + column, return_index=True)[1]]


def spread():
    """(v, u): places evenly over a sheet, shares of its half sizes down it and across."""
    from coaxial.model.blocks import numpy as np
    return tuple(grid.ravel() for grid in np.meshgrid(*[np.linspace(-1.0, 1.0, 2 * SPLINES)] * 2))


def _stiff(half):
    """(m, SPLINES^2): what a sheet of the `half` sizes costs - its bending down, across and twisted, and PULL its distance
    out - as rows whose squares are summed."""
    from coaxial.model.blocks import numpy as np
    one, (down, across) = np.eye(SPLINES), (2.0 * size / (SPLINES - 3) for size in half)
    first, second = np.diff(one, axis=0), np.diff(one, 2, axis=0)
    bent = np.vstack([np.kron(second, one) / down ** 2, np.kron(one, second) / across ** 2,
                      math.sqrt(2.0) * np.kron(first, first) / (down * across)]) * math.sqrt(down * across)
    v, u = spread()
    return np.vstack([bent, _terms(v, u) * (PULL / math.sqrt(4.0 * half[0] * half[1] * len(v)))])


def over(v, u, reach, half):
    """The sheet over the points that stand `reach` m out at the shares (`v`, `u`), -1 to 1, of its `half` sizes, m (down,
    across): its splines' weights."""
    from scipy.linalg import qr, solve_triangular
    from scipy.optimize import nnls
    from coaxial.model.blocks import numpy as np
    kept = _furthest(v, u, reach)
    v, u, reach, far = v[kept], u[kept], reach[kept], float(reach.max())
    whole = qr(_stiff(half), mode='r')[0][:SPLINES ** 2]
    held = np.vstack([solve_triangular(whole, _terms(v, u).T, trans=1), reach / far])
    most = np.r_[np.zeros(SPLINES ** 2), 1.0]
    left = held @ nnls(held, most, maxiter=STEPS * len(kept))[0] - most
    return solve_triangular(whole, -far * left[:-1] / left[-1])


def through(v, u, reach):
    """The sheet nearest the points that stand `reach` m out at the shares (`v`, `u`): its splines' weights by least squares."""
    from coaxial.model.blocks import numpy as np
    return np.linalg.lstsq(_terms(v, u), reach, rcond=None)[0]


def at(lain, v, u):
    """How far out the sheet `lain` (`over`, `through`) lies at the shares (`v`, `u`) of its half sizes, m."""
    return _terms(v, u) @ lain
