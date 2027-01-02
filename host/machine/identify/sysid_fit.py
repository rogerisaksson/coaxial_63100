"""Gautier base-parameter Cholesky reduction, Huber identification, and single-drive fit (`sysid`)."""
import math
from typing import Any

from machine import blas, libm
from machine.body import peripherals

_sys = peripherals.identify()['sysid']
INDEPENDENT, NONE, TIE, TRUST = _sys['independent'], _sys['none'], _sys['tie'], _sys['trust']


def read(Y):
    """(driven,) the rows of `Y` (N, driven, P) each drive is read on: those not zeroed."""
    import numpy as np
    return (np.abs(Y).sum(axis=2) > 0.0).sum(axis=0)


def misfit(Y, tau, theta):
    """(driven,) N m rms a drive over its rows read: `tau` less Y theta."""
    import numpy as np
    left = tau - blas.mm(Y, theta)
    return np.sqrt((left * left).sum(axis=0) / np.maximum(read(Y), 1))


def base(lay, Y) -> dict[str, Any]:
    """The base parameters of a campaign: {ind, dep, K, names}: theta_b = theta[ind] +
    K theta[dep], the columns of `ind` what its torques tell apart (Gautier, numerically),
    each of `dep` a combination of them - `Y` (N, driven, P) its regressor (`rows`). Pivoted
    Cholesky on the scaled Gram matrix: the column standing clearest of the base so far taken
    next, down to INDEPENDENT of itself; of columns standing alike (TIE), the first - a sum
    lands on the parent, the robot's pelvis's own first."""
    import numpy as np
    flat = Y.reshape(-1, Y.shape[-1])
    gram = blas.mm(flat.T, flat)
    scale = np.sqrt(np.maximum(gram.diagonal(), 0.0))
    none = scale <= NONE * scale.max()
    scale[none] = 1.0
    gram = gram / np.outer(scale, scale)
    gram[none], gram[:, none] = 0.0, 0.0
    left, ind, P = gram.diagonal().copy(), [], len(scale)
    chol = np.zeros((P, 0))
    while True:
        k = int(np.argmax(left >= (1.0 - TIE) * left.max()))
        if left[k] <= INDEPENDENT * INDEPENDENT:
            break
        col = (gram[:, k] - blas.mm(chol, chol[k])) / math.sqrt(left[k])
        chol = np.column_stack([chol, col])
        left = np.maximum(left - col * col, 0.0)
        left[k] = 0.0
        ind.append(k)
    ind.sort()
    dep = [k for k in range(P) if k not in ind]
    if not ind:
        return {'ind': np.array(ind, int), 'dep': np.array(dep, int), 'K': np.zeros((0, len(dep))),
                'names': []}
    combo = blas.solve(gram[np.ix_(ind, ind)], gram[np.ix_(ind, dep)])
    combo = combo * scale[dep][None, :] / scale[ind][:, None]
    combo[np.abs(combo) < 1e-9] = 0.0
    return {'ind': np.array(ind, int), 'dep': np.array(dep, int), 'K': combo,
            'names': [lay['names'][k] for k in ind]}


def projected(b, theta):
    """A full theta as the base parameters have it."""
    return theta[b['ind']] + blas.mm(b['K'], theta[b['dep']])


def identify(b, Y, tau, min_condition=1e-9) -> dict[str, Any]:
    """The base parameters fitted to `Y` (N, driven, P) and `tau` (N, driven) by Huber's estimate,
    each drive's rows against their own residual's scale (`robust.fitted`): {theta, names,
    uncertainty (relative, each, of the rows as weighed), trusted, condition, residual (N m rms a
    drive over its rows read), read (rows a drive), samples}. Refused where the campaign cannot
    tell them apart."""
    import numpy as np
    from machine.identify import robust
    ind, on = b['ind'], np.abs(Y).sum(axis=2) > 0.0
    A, target = Y[:, :, ind][on], tau[on]
    G0 = blas.mm(A.T, A)
    scale = np.sqrt(np.maximum(G0.diagonal(), 0.0))
    scale[scale == 0.0] = 1.0
    singular = np.sqrt(np.maximum(blas.eigh(G0 / np.outer(scale, scale))[0][::-1], 0.0))
    condition = float(singular[-1] / singular[0]) if singular[0] else 0.0
    if condition < min_condition:
        raise ValueError('this campaign cannot separate the base parameters - condition %.2e '
                         'against a floor of %.0e: every drive has to move, each at tones of '
                         'its own' % (condition, min_condition))
    x, w = robust.fitted(A / scale, target, np.nonzero(on)[1])
    theta, weighed = x / scale, A / scale * np.sqrt(w)[:, None]
    eig, v = blas.eigh(blas.mm(weighed.T, weighed))
    singular, v = np.sqrt(np.maximum(eig[::-1], 0.0)), v[:, ::-1]
    left, seen = tau - blas.mm(Y[:, :, ind], theta), read(Y)
    spent = float((w * libm.sq(target - blas.mm(A, theta))).sum())
    safe_s = np.maximum(singular, 1e-12)
    err = np.sqrt(spent / max(1, on.size - len(ind)) * (libm.sq(v / safe_s)).sum(axis=1)) / scale
    unc = err / np.maximum(np.abs(theta), 1e-12)
    return {'theta': theta, 'names': b['names'], 'uncertainty': unc, 'trusted': unc < TRUST,
            'condition': condition, 'residual': np.sqrt((left * left).sum(axis=0) / np.maximum(seen, 1)),
            'read': seen, 'samples': int(len(tau))}


def motor(t, q, tau, gear=1.0, hz=None):
    """{J, b, f, gravity, offset, residual, rms, gaps} of one drive off its own rows: `t` s, `q` rad,
    `tau` N m fitted by least squares, low-passed at `hz` (`campaign.SMOOTH_HZ`) both ways, the first
    and last second and rows beside a gap in `t` left out."""
    import numpy as np
    from machine.identify import campaign
    if len(t) < 2:
        raise ValueError('motor fit needs at least 2 samples')
    dt, hz = float(np.median(np.diff(t))), hz or campaign.SMOOTH_HZ
    if not dt > 0.0:
        raise ValueError('motor fit needs strictly increasing time samples')
    qs, taus = campaign.lowpass(q, dt, hz), campaign.lowpass(tau, dt, hz)
    w = np.gradient(qs, t)
    A = np.column_stack([np.gradient(w, t), w, np.sign(w), libm.sin(qs / gear), np.ones(len(t))])
    keep = (t > t[0] + 1.0) & (t < t[-1] - 1.0)
    near = np.unique(np.clip(np.flatnonzero(np.diff(t) > 1.5 * dt)[:, None] + np.arange(-2, 4), 0, len(t) - 1))
    gaps = int(keep[near].sum())
    keep[near] = False
    if not keep.any():
        raise ValueError('no usable samples left after trimming margins and gaps')
    x, *_ = blas.lstsq(A[keep], taus[keep])
    left = taus[keep] - blas.mm(A[keep], x)
    return dict(zip(('J', 'b', 'f', 'gravity', 'offset'), map(float, x)),
                residual=float(np.sqrt(np.mean(left * left))), rms=float(np.sqrt(np.mean(taus[keep] * taus[keep]))), gaps=gaps)
