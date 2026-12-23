"""The robot's corrections as identified over its build: the least move fitting a campaign, kept, laid.

    deltas = identified.correction(lay, body, Y, tau)   # {name: correction} on body's model
    deltas = identified.correction(lay, body, Y, tau, (Yw, tw))  # the walk's rows too, each share held out
    identified.save(path, deltas, got)                  # kept as TOML; IDENTIFIED the robot's law's
    identified.correct(body, identified.load(path))     # laid over its law's model, whole

Each link's mass, first moment and centred inertia tensor and each drive's armature and
friction move; each link's centred inertia is projected onto the convex rigid-body cone
(positive principal moments and triangle inequalities) and its origin inertia follows its mass
and centre exactly, so every link stays a body. Each link's `(m, h)`, its centred tensor and
each drive's share of the move is laid as far as it improves held-out campaigns (`shares`),
one campaign's halves two (`halves`). `wbc.Body` lays IDENTIFIED
over the robot's law's model when the file is there.
"""
import os
import tomllib
from typing import Any

from machine import blas
from machine.body import mechatronics, peripherals
from machine.errors import MachineError
from machine.identify.campaign import STAGES
from machine.identify.sysid import FRICTION, INERTIAL, following, laid, shifted, truth

#: A correction's unit move a kind (kg, kg m; kg m^2, N m s/rad, N m), ridge regularization and
#: minimum retained link mass share (`peripherals.identify()['identified']`).
_ident = peripherals.identify()['identified']
UNITS, RIDGE, KEPT = dict(_ident['units']), _ident['ridge'], _ident['kept']
#: The robot's corrections as identified, over its build (`save`, `load`, `correct`): its law's model
#: reads them when the file is there (`wbc.Body`).
IDENTIFIED = os.path.join(mechatronics.ROBOTS, mechatronics.ROBOT + '.identified.toml')


def links_of(lay, m, theta):
    """[(body, mass, centre, principal moments, axes, a body's)] of `theta`, every link: a
    body's where its mass, its centred inertia's principal moments and their triangle
    inequalities (`eig[0] + eig[1] > eig[2]`) are positive."""
    import numpy as np
    out = []
    for k, b in enumerate(lay['bodies']):
        mass, h = float(theta[10 * k]), theta[10 * k + 1:10 * k + 4]
        about = np.zeros((3, 3))
        about[np.triu_indices(3)] = theta[10 * k + 4:10 * k + 10] - shifted(mass, h)
        eig, axes = blas.eigh(about + np.triu(about, 1).T)
        ok = bool(mass > 0.0 and eig[0] > 0.0 and float(eig[0] + eig[1]) > float(eig[2]))
        out.append((b, mass, h / mass if mass > 0.0 else np.zeros(3), eig, axes, ok))
    return out


def _project_inertia(about, eig0):
    """Upper triangle (6,) of centred inertia `about` projected onto the convex rigid-body
    cone about `eig0`: principal moments >= KEPT * eig0[0] and triangle margin
    eig[0] + eig[1] - eig[2] >= KEPT * (eig0[0] + eig0[1] - eig0[2])."""
    import numpy as np
    up = np.triu_indices(3)
    mat = np.zeros((3, 3))
    mat[up] = about
    eig, axes = blas.eigh(mat + np.triu(mat, 1).T)
    floor = KEPT * float(eig0[0])
    margin = KEPT * max(0.0, float(eig0[0] + eig0[1] - eig0[2]))
    eig = np.maximum(eig, floor)
    gap = margin - float(eig[0] + eig[1] - eig[2])
    if gap > 0.0:
        step = gap / 3.0
        eig = np.array([eig[0] + step, eig[1] + step, eig[2] - step])
    return blas.mm(axes * eig, axes.T)[up]


def _combine(lay, nominal, d_base, d_ten, share):
    """Origin-parameter delta (P,) from `(d_base, d_ten)` and per-group `share`, applying the
    exact parallel-axis shift so every link stays strictly inside the rigid-body cone."""
    import numpy as np
    delta = np.zeros(len(nominal))
    delta[lay['drive']:] = d_base[lay['drive']:] * share[lay['drive']:]
    for k in range(len(lay['bodies'])):
        s = 10 * k
        m0, h0 = float(nominal[s]), nominal[s + 1:s + 4]
        am, ai = float(share[s]), float(share[s + 4])
        dm, dh = am * float(d_base[s]), am * d_base[s + 1:s + 4]
        delta[s], delta[s + 1:s + 4] = dm, dh
        delta[s + 4:s + 10] = ai * d_ten[s + 4:s + 10] + shifted(m0 + dm, h0 + dh) - shifted(m0, h0)
    return delta


def correction(lay, body, Y, tau, *campaigns, ridge=RIDGE):
    """The correction on `body`'s model that fits `Y` (N, driven, P) to `tau` (N, driven) with
    every parameter moved as little as the fit allows: each link's mass, first moment and
    centred inertia tensor and each drive's armature and friction, least squares on their moves
    in UNITS, `ridge` of the regressor's mean base column against each; each link's centred
    inertia is projected onto the convex rigid-body cone and its origin inertia follows its
    mass and centre exactly, so every link stays a body; no mass under KEPT of itself, no drive
    parameter under none. {name: correction}. Given further `campaigns` ((Y, tau) each) it fits
    them all, and each link's `(m, h)`, its centred tensor and each drive's share of the move
    is laid as far as it improves held-out campaigns (`shares`); given none, the campaign's own
    `halves` are held out against each other."""
    import numpy as np
    rows = [(Y, tau)] + list(campaigns)
    nominal = truth(lay, body.m)
    d_base, d_ten = _fit_parts(lay, body, np.concatenate([r[0] for r in rows]),
                               np.concatenate([r[1] for r in rows]), ridge)
    share = shares(lay, body, rows if campaigns else halves(Y, tau), ridge)
    delta = _combine(lay, nominal, d_base, d_ten, share)
    return {n: float(d) for n, d in zip(lay['names'], delta) if d != 0.0}


def halves(Y, tau, stages=len(STAGES)):
    """[(Y, tau)] two of a campaign's rows: the first half of each of its `stages` equal spans
    (`campaign.setpoints`, a limb a span), then the second - each half swinging every limb."""
    import numpy as np
    edges = np.linspace(0, len(Y), stages + 1).round().astype(int)
    first = np.concatenate([np.arange(a, (a + b) // 2) for a, b in zip(edges[:-1], edges[1:])])
    second = np.concatenate([np.arange((a + b) // 2, b) for a, b in zip(edges[:-1], edges[1:])])
    return [(Y[first], tau[first]), (Y[second], tau[second])]


def _borne_out(part, off, Yh, drives):
    """How much of the move `part` the held-out rows `Yh` bear out, 0 to 1: over the `drives`' rows, what it would
    explain of `off` (a drive's misfit) to what it lays; None where it lays nothing there."""
    rp = pp = 0.0
    for k in drives:
        r0, p = off(k), blas.mm(Yh[:, k], part)
        rp, pp = rp + float(blas.mm(r0, p)), pp + float(blas.mm(p, p))
    return min(1.0, max(0.0, rp / pp)) if pp > 0.0 else None


def shares(lay, body, rows, ridge=RIDGE):
    """(P,) each column's share of a correction laid, 0 to 1: each link's `(m, h)` (columns
    0..3), each link's projected centred tensor (columns 4..9, judged on the residual left
    after the held-out base move) and each drive's `(J, b, f)` as separate groups; each group
    takes the least over held-out campaigns of min(1, max(0, r.p / p.p))."""
    import numpy as np
    nominal = truth(lay, body.m)
    n_b, n_d, P = len(lay['bodies']), len(lay['driven']), len(lay['names'])
    # (the columns of a move, the columns its share is, the drives it is judged on)
    mh_groups = [(np.arange(10 * k, 10 * k + 10), np.arange(10 * k, 10 * k + 4), np.flatnonzero(lay['above'][k, lay['driven']]))
                 for k in range(n_b)]
    dr_groups = [(lay['drive'] + 3 * i + np.arange(3),) * 2 + (np.array([i]),) for i in range(n_d)]
    ten_groups = [(cols[4:], cols[4:], drives) for cols, _mh, drives in mh_groups]
    share = np.ones(P)
    fits = [_fit_parts(lay, body, Yi, ti, ridge) for Yi, ti in rows]
    others = [(i, Yh, th) for i in range(len(fits)) for j, (Yh, th) in enumerate(rows) if j != i]

    def judged(move, groups, Yh, off):
        for cols, shared, drives in groups:
            part = np.zeros(P)
            part[cols] = move[cols]
            got = _borne_out(part, off, Yh, drives)
            if got is not None:
                share[shared] = np.minimum(share[shared], got)
    for i, Yh, th in others:
        judged(fits[i][0], mh_groups + dr_groups, Yh, lambda k: th[:, k] - blas.mm(Yh[:, k], nominal))
    for i, (d_base, d_ten) in enumerate(fits):
        base_i = _combine(lay, nominal, d_base, np.zeros(P), share)
        for Yh, th in [(Yh, th) for of, Yh, th in others if of == i]:
            res_i = th - blas.mm(Yh, nominal + base_i)
            judged(d_ten, ten_groups, Yh, lambda k: res_i[:, k])
    return share


def _fit_parts(lay, body, Y, tau, ridge):
    """(d_base, d_ten) of the correction fitted to `Y` and `tau`: `d_base` (P,) holds each
    link's mass, first moment and parallel-axis origin shift plus each drive's armature and
    friction; `d_ten` (P,) holds each link's rigid-body-projected centred inertia move."""
    import numpy as np
    nominal = truth(lay, body.m)
    n_b, n_d, P = len(lay['bodies']), len(lay['driven']), len(nominal)
    rows_ = Y.reshape(-1, P)
    left = tau.reshape(-1) - blas.mm(rows_, nominal)
    kinds = np.array(INERTIAL * n_b + FRICTION * n_d)
    unit = np.array([UNITS[k] for k in kinds])
    # D: column j moves parameter j by unit[j]; a link's (m, h) columns carry the linearised
    # parallel-axis shift into its origin inertia while its (Ixx..Izz) columns move its centred
    # inertia directly.
    d = np.eye(P)
    for k in range(n_b):
        d[10 * k + 4:10 * k + 10, 10 * k:10 * k + 4] = following(
            float(nominal[10 * k]), nominal[10 * k + 1:10 * k + 4]).T
    d *= unit
    g = blas.mm(blas.mm(d.T, blas.mm(rows_.T, rows_)), d)
    base_cols = np.r_[(10 * np.arange(n_b)[:, None] + np.arange(4)).ravel(),
                      lay['drive'] + np.arange(3 * n_d)]
    lam = ridge * float(np.sqrt(np.diag(g)[base_cols].mean()))
    g += (lam * lam) * np.eye(P)
    rhs = blas.mm(d.T, blas.mm(rows_.T, left))
    # No mass under KEPT of itself, no drive parameter under none: a bound met is held there
    # and the rest fitted again.
    low = np.where(kinds == 'm', -(1.0 - KEPT) * nominal / unit,
                   np.where(np.isin(kinds, FRICTION), -nominal / unit, -np.inf))
    held = np.zeros(P, bool)
    z = np.zeros(P)
    for _ in range(P):
        free = np.flatnonzero(~held)
        z[free] = blas.solve(g[np.ix_(free, free)], rhs[free] - blas.mm(g[np.ix_(free, held)], z[held]))
        under = (z < low) & ~held
        if not under.any():
            break
        held[under], z[under] = True, low[under]
    dz = z * unit
    d_base, d_ten = np.zeros(P), np.zeros(P)
    d_base[lay['drive']:] = dz[lay['drive']:]
    up = np.triu_indices(3)
    for k in range(n_b):
        s = 10 * k
        m0, h0 = float(nominal[s]), nominal[s + 1:s + 4]
        dm, dh = float(dz[s]), dz[s + 1:s + 4]
        d_base[s], d_base[s + 1:s + 4] = dm, dh
        d_base[s + 4:s + 10] = shifted(m0 + dm, h0 + dh) - shifted(m0, h0)
        ic0 = nominal[s + 4:s + 10] - shifted(m0, h0)
        mat0 = np.zeros((3, 3))
        mat0[up] = ic0
        eig0 = blas.eigh(mat0 + np.triu(mat0, 1).T)[0]
        d_ten[s + 4:s + 10] = _project_inertia(ic0 + dz[s + 4:s + 10], eig0) - ic0
    return d_base, d_ten


def fit(lay, body, Y, tau, ridge):
    """theta less the build's of the correction fitted to `Y` and `tau` (`correction`), (P,)."""
    d_base, d_ten = _fit_parts(lay, body, Y, tau, ridge)
    return d_base + d_ten


def save(path, deltas, got):
    """`deltas` {name: correction} to `path` (TOML), each link's and each drive's under its name,
    the campaign's residual a drive (`got`, `identify`) above; `deltas`."""
    lines = ['# %s as identified on the stand (machine.identify.sysid): each parameter\'s correction on the'
             % mechatronics.ROBOT,
             '# build\'s value, what its campaign told (`sysid.correction`).',
             '# residual N m rms a drive: %s' % ' '.join('%.3f' % r for r in got['residual']),
             '# rows read a drive: %s' % ' '.join('%d' % r for r in got['read']), '']
    tables = {}
    for name, delta in deltas.items():
        who, p = name.rsplit('.', 1)
        tables.setdefault(('drives' if p in FRICTION else 'links', who), []).append('%s = %.6g' % (p, delta))
    for (kind_, who), rows_ in sorted(tables.items()):
        lines += ['[%s.%s]' % (kind_, who)] + rows_ + ['']
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines))
    return deltas


def load(path):
    """{name: correction} of a file `save` wrote; {} where there is none."""
    if not os.path.exists(path):
        return {}
    with open(path, 'rb') as f:
        read = tomllib.load(f)
    return {'%s.%s' % (who, p): float(v) for kind_ in ('links', 'drives')
            for who, table in read.get(kind_, {}).items() for p, v in table.items()}


def _refuse(m, links, drives_):
    """Raised by name where one of `links` (`links_of`) is no body's, or one of `drives_` [(dof, its armature, damping and
    friction, its name)] has one under none."""
    import numpy as np
    refused = ['%s (mass %.3f, moments %s)' % (m.body(b).name, mass, np.round(eig, 4))
               for b, mass, _c, eig, _axes, ok in links if not ok]
    refused += ['%s (J %.3f, b %.3f, f %.3f)' % (name, arm, damp, fric) for _dof, arm, damp, fric, name in drives_
                if min(arm, damp, fric) < 0.0]
    if refused:
        raise MachineError('corrections refused, none laid: %s' % '; '.join(refused))


def _turned(mj, axes):
    """The quaternion of a link's principal `axes`, columns, the third turned where they are no turn."""
    import numpy as np
    if blas.dot(np.cross(axes[:, 0], axes[:, 1]), axes[:, 2]) < 0.0:
        axes[:, 2] *= -1.0
    quat = np.zeros(4)
    mj.mju_mat2Quat(quat, axes.ravel())
    return quat


def correct(body, deltas):
    """`deltas` {name: correction} laid over `body`'s model, whole: each link touched its mass,
    centre and inertia again, each drive touched its armature, damping and friction; the names
    corrected. Refused by name, nothing laid, where a link would be no body's (`links_of`) or a
    drive would have a friction or an armature under none."""
    if not deltas:
        return []
    m, mj = body.m, body.mj
    lay: dict[str, Any] = laid(body)
    theta = truth(lay, m)
    for name, delta in deltas.items():
        if name not in lay['names']:
            raise MachineError('no parameter %s of the robot\'s own to correct' % name)
        theta[lay['names'].index(name)] += delta
    touched = {name.rsplit('.', 1)[0] for name in deltas}
    links = [row for row in links_of(lay, m, theta) if m.body(row[0]).name in touched]
    k = lay['drive']
    drives_ = [(dof, *theta[k + 3 * i:k + 3 * i + 3], name) for i, (name, dof) in enumerate(zip(lay['drives'], lay['dof']))
               if name in touched]
    _refuse(m, links, drives_)
    for b, mass, c, eig, axes, _ok in links:
        m.body_mass[b], m.body_ipos[b], m.body_inertia[b], m.body_iquat[b] = mass, c, eig, _turned(mj, axes)
    for dof, arm, damp, fric, _name in drives_:
        m.dof_armature[dof], m.dof_damping[dof], m.dof_frictionloss[dof] = arm, damp, fric
    mj.mj_setConst(m, body.d)
    if hasattr(body, 'mass'):
        body.mass = float(m.body_subtreemass[body.pelvis])
    return sorted(touched)
