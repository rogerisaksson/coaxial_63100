"""On-line identification under a load: the robot's drift from its build read live, a load told apart.

    w = wear.laid(body)                                  # what may move: a load a site, a drive's f, b, kt
    got = wear.window(w, ys, taus, dt)                   # a window's rows where the robot's model holds
    wear.step(w, got)                                    # the filter walked the window on and corrected
    wear.boxed(w, ys, taus, dt)                          # its boxes' play, wind-up and zero off the window
    wear.loaded(w, g)                                    # the load laid onto its law's model and frame
    wear.landed(w, wear.deltas(w), g)                    # the same apart: read, then laid (`worn`)
    wear.told(w)                                         # the load, each drift, the alarms, the service

A drive's `kt` is told of itself, k - 1 at k of its torque an amp (`_itself`), as its [service]'s band is stated.

A load rides a SITE as a mass and where it hangs (a first moment), or the robot's torso as its insoles
bear it (`torso_load`); a drive's Coulomb and viscous friction move and its torque an amp
scales: the movers, each in its UNIT, walking PACE of it a root second - a load comes and goes
in seconds, a drift over hours. Each window's rows are read where the robot's model holds (`sysid.rows`,
`sysid.free`) against its build's prediction, each drive's rows weighed by their misfit the
window before, and a Kalman filter on that random walk keeps every mover with its doubt. The robot's
build's [service] (`mechatronics`) says the bands: an alarm names a drift past its band by
SIGMAS of its doubt, a friction's where the whole of it moved (`drag`); service is due at the interval's hours or where a drift's trend from the
last service meets its band. The same rows off a robot's boards, its currents its torques.
"""
import math
from typing import Any

from machine import blas, libm
from machine.senses import borne
from machine.identify import campaign, drag, identified, robust, stance, sysid
from machine.body import drives, mechatronics, peripherals
from machine.senses import edge
from machine.moves import leap
from machine.law import modal, statics
from machine.errors import MachineError

#: Where a load may ride on the robot's limbs: its hands. The robot's back's load is seen by its
#: drives only when it leans: its insoles' rows (`sysid.borne`, `torso_load`) read it while the
#: robot stands on both.
SITES = ('left_hand', 'right_hand')
#: The movers, in this order: each site's mass and first moment, kg and kg m; each drive's
#: Coulomb friction, N m, and viscous, N m s/rad; each drive's torque an amp, of itself. Each
#: kind's unit, random-walk pace, prior doubt, torque noise floor, sigma gate, sample decimation,
#: window length and gearbox smoothing come from `peripherals.identify()['wear']`.
LOAD, DRIFT, SCALE = ('m', 'hx', 'hy', 'hz'), ('f', 'b'), ('kt',)
_wear = peripherals.identify()['wear']
UNIT, PACE = dict(_wear['unit']), dict(_wear['pace'])
PRIOR, NOISE, SIGMAS = _wear['prior'], _wear['noise'], _wear['sigmas']
EVERY, WINDOW_S = _wear['every'], _wear['window_s']
BOX_WINDOWS, HUNG_KG, ALONE_SHARE = _wear['box_windows'], _wear['hung_kg'], _wear['alone_share']
#: The windows a box is read in before its play and its wind-up alarm: shoved over, a hip roll's wind-up was read once,
#: in the fall, 94 % off.
BOX_TOLD = {'play': 1, 'wind_up': 2}
MIN_ROWS, RING_RAD, SMOOTH_GUARD_S = _wear['min_rows'], _wear['ring_rad'], _wear['smooth_guard_s']
PLAY, WIND, ZERO = campaign.BOX.index('play'), campaign.BOX.index('k'), campaign.BOX.index('zero')


def service(build=None):
    """The bands and the interval of a build's [service]: friction (of its own, and at least N m),
    viscous (of its own, N m s/rad), torque (of itself), play (of its own, up), wind_up (of its
    own, down), zero (rad), load_kg, hours, trend_h (a drift's trend from the last service counts
    from)."""
    return peripherals.service((build or mechatronics.robot()).get('service'))


def laid(body, build=None) -> dict[str, Any]:
    """What may move on `body`'s model, and the filter at rest on it: {lay, body, nominal, names,
    unit, pace, D (P, the movers but the kt's: theta's move a unit of each), band, z, P, hours,
    serviced_at, residual, read, armature, boxes, box_n, zero, torso, nominal_boxes, service}."""
    import numpy as np
    lay = sysid.laid(body)
    built = sysid.truth(lay, body.m)
    nominal, table = sysid.stepped(lay, built), service(build)
    sites = lay['col'][[body.m.body(site).id for site in SITES]]
    if (sites < 0).any():
        raise MachineError('%s is no link of the robot\'s own to load' % SITES[int(np.argmin(sites))])
    at, names_d = lay['drive'], lay['drives']
    n_d, n_s = len(names_d), len(SITES)
    names = (['%s.%s' % (site, kind) for site in SITES for kind in LOAD]
             + ['%s.%s' % (name, kind) for name in names_d for kind in DRIFT]
             + ['%s.kt' % name for name in names_d])
    kinds = LOAD * n_s + DRIFT * n_d + SCALE * n_d
    unit = np.array([UNIT[k] for k in kinds])
    D = np.zeros((len(nominal), 4 * n_s + 2 * n_d))
    for s, k in enumerate(sites):
        D[k:k + 4, 4 * s:4 * s + 4] = np.eye(4)
        D[k + 4:k + 10, 4 * s:4 * s + 4] = sysid.following(float(nominal[k]), nominal[k + 1:k + 4]).T
    friction = nominal[at:].reshape(n_d, 3)
    for i in range(n_d):
        D[at + 3 * i + 2, 4 * n_s + 2 * i], D[at + 3 * i + 1, 4 * n_s + 2 * i + 1] = 1.0, 1.0
    band = np.concatenate([
        np.tile([float(table['load_kg']), math.inf, math.inf, math.inf], n_s),
        np.column_stack([np.maximum(table['friction'][0] * np.abs(friction[:, 2]), table['friction'][1]),
                         np.maximum(table['viscous'][0] * np.abs(friction[:, 1]), table['viscous'][1])]).ravel(),
        np.full(n_d, float(table['torque']))])
    hems, hem_limb = sysid.pendulums(lay['hinge'], lay['span'], lay['above'][:, lay['driven']], lay['limb'], lay['vadr'])
    return {'lay': lay, 'body': body, 'nominal': nominal, 'nominal_boxed': sysid.stepped(lay, built, boxed=True),
            'names': names, 'unit': unit,
            'pace': np.array([PACE[k] for k in kinds]), 'D': D * unit[:D.shape[1]], 'band': band,
            'z': np.zeros(len(names)), 'P': (PRIOR * PRIOR) * np.eye(len(names)), 'hours': 0.0, 'serviced_at': 0.0,
            'residual': np.zeros(2 * n_d), 'read': np.zeros(2 * n_d, int), 'rate': np.zeros(n_d),
            'pick': drag.laid(lay['drive'], n_d, len(lay['names'])), 'armature': built[at:].reshape(n_d, 3)[:, 0].copy(),
            'boxes': np.zeros((n_d, len(campaign.BOX))), 'box_n': np.zeros(n_d, int),
            'box_on': np.array([drives.series(j) == 0.0 for j in names_d], bool),
            'zero': np.zeros(n_d), 'torso': (0.0, (0.0, 0.0, 0.0)), 'hems': hems, 'hem_limb': hem_limb,
            'nominal_boxes': np.array([(drives.play(j), 1.0 / (1.0 / drives.wind(j) + (
                1.0 / drives.series(j) if drives.series(j) else 0.0))) for j in names_d]), 'service': table}


def _hemming(w, ys, dt, every):
    """((qadr, vadr, q, qd, qdd), free) the robot's limb pendulums (`w['hems']`) integrated a hem at a time
    at `dt` over `ys` as 2-DoF pendulums with their stops, sampled every `every`th (`campaign.hemming`)."""
    import numpy as np
    return (yield from campaign.hemming(w['lay'], w['body'], np.asarray(ys), dt, every, w))


def window(w, ys, taus, dt):
    """A window's rows against the robot's build: {A (R, movers), left (R,) N m, drive (R,) each row's
    drive, zero (driven,) rad, seconds} - its edge arrays `ys` (N + 1, SENSED) and its drives'
    torques `taus` (N, JOINTS) a step `dt` apart, every EVERYth step read where its model holds,
    a torque's misfit the target and each mover's column its share of it: a kt's its drive's
    predicted torque short of its friction, less - whole, it told nothing from the friction's own
    columns. While both soles bear weight through the window, the robot's back's load is read off its
    insoles (`torso_load`)."""
    return sysid.done(windowing(w, ys, taus, dt))


def windowing(w, ys, taus, dt):
    """`window` a part at a time, yielding between its parts - the robot's hems, its rows a part at a
    time (`sysid.rowing`), what the model holds, its movers' columns, the load riding the robot's
    torso: its result its return."""
    import numpy as np
    lay = w['lay']
    ys_arr = np.asarray(ys)
    wu = (ys_arr[:, edge.QM] - ys_arr[:, edge.Q])[:, lay['joint']][:, w['box_on']]
    ringing = len(wu) > 1 and wu.size > 0 and float(np.median(np.ptp(wu, axis=0))) > RING_RAD
    ys_id, taus_id = campaign.smoothed(ys_arr, taus, dt) if ringing else (ys_arr, taus)
    pad = int(round(SMOOTH_GUARD_S / dt)) if ringing else EVERY
    yield
    extra, hem_free = yield from _hemming(w, ys_id, dt, EVERY)
    under = {}
    y, tau = yield from sysid.rowing(lay, w['body'], ys_id, taus_id, dt, EVERY, extra, boxed=ringing, under=under)
    hemmed = blas.mm((~hem_free).astype(int), w['hem_limb']) == 0
    held = sysid.free(lay, ys_arr, EVERY, pad=pad) & hemmed
    # a leg on its sole alone: its drives' rows less what the floor's push turns them by (`stance`)
    stood = stance.stood(lay, ys_arr, sysid.STOP_DEG, EVERY, pad) & hemmed & ~held
    y = y * (held | stood)[:, :, None] - under['rows'] * stood[:, :, None]
    tau = tau * (held | stood)
    yield
    n, n_d, p = y.shape
    rows_ = y.reshape(-1, p)
    keep = np.any(rows_ != 0.0, axis=1)
    movers, drive = w['D'].shape[1], np.tile(np.arange(n_d), n)
    if keep.any():
        w['rate'] = drag.rates(y, keep.reshape(n, n_d) * 1.0, w['pick'], w['rate'])
        nom = w['nominal_boxed'] if ringing else w['nominal']
        pred = blas.mm(rows_, nom)
        fric = nom[lay['drive']:].copy()
        fric[0::3] = 0.0
        sliding = blas.mm(rows_[:, lay['drive']:], fric)
        A = np.zeros((n * n_d, movers + n_d))
        A[:, :movers] = blas.mm(rows_, w['D'])
        # a stance row tells the loads and its drive's torque, no friction: a leg bearing the robot turns slowly one
        # way, its friction its torque's twin there; and it is a kind of its own to the filter (`step`), a drive's
        # rows past the swing's - weighed with them, their misfit blunted the swing's
        on_sole = stood.reshape(-1)
        A[on_sole, 4 * len(SITES):movers] = 0.0
        A[np.arange(n * n_d), movers + drive] = (sliding - pred) * UNIT['kt']
        a_out, left_out, drive_out = A[keep], (tau.reshape(-1) - pred)[keep], (drive + n_d * on_sole)[keep]
    else:
        a_out = np.zeros((0, movers + n_d))
        left_out = np.zeros(0)
        drive_out = np.zeros(0, dtype=drive.dtype)
    yield
    comp = np.where(w['box_on'], 0.0, 1.0 / w['nominal_boxes'][:, 1])
    zero = (ys_arr[-1, edge.QM] - ys_arr[-1, edge.Q])[lay['joint']] - np.asarray(taus[-1], float)[lay['joint']] * comp
    alone = (ys_arr[:, edge.LOAD] >= leap.TOUCH_N).all(axis=1) & ~ys_arr[:, edge.TOUCH].reshape(len(ys_arr), -1, 3)[:, borne.ABOVE].any(axis=(1, 2))
    if alone.mean() > ALONE_SHARE:
        yield
        yield from torso_loading(w, ys_arr, dt)
    return {'A': a_out, 'left': left_out, 'drive': drive_out,
            'zero': zero, 'seconds': (len(ys_arr) - 1) * dt}


def wearing(w, ys, taus, dt, g=None):
    """A window's whole wear a part a pass (`worker.stepped`): `window`, the filter's `step`, the robot's
    `boxed` gearboxes and the load laid over it (`loaded`, onto `g`) - the arithmetic of the four
    in one pass, the load laid as its last part; the links touched its return. In one pass the
    window held the robot's world 0.12 s."""
    got = yield from windowing(w, ys, taus, dt)
    step(w, got)
    yield
    boxed(w, ys, taus, dt)
    yield
    return loaded(w, g)


def step(w, got):
    """The filter `got`'s seconds on - each mover walked its PACE - and corrected by its rows,
    each drive's weighed by its misfit the window before (NOISE at least): z and P (units), the
    hours run, the residual and the rows read a drive."""
    import numpy as np
    regress, left, drive = got['A'], got['left'], got['drive']
    n_d = len(w['residual'])
    w['P'] = w['P'] + np.diag(libm.sq(w['pace']) * got['seconds'])
    if len(left):
        enough = np.bincount(drive, minlength=n_d)[drive] >= MIN_ROWS
        regress, left, drive = regress[enough], left[enough], drive[enough]
    if len(left):
        sigma = np.maximum(NOISE, w['residual'])[drive]
        regress, left = regress / sigma[:, None], left / sigma
        # A' A by numpy's own loop, not OpenBLAS's: over a window's thousands of rows its product is blocked by
        # the processor's table - 256 rows a pass, 512 on a runner whose table its cache sizes reset - and its
        # sums parted there in their last bits, the walk after them: test_wear named an ankle's kt on those alone
        # each row weighed by Huber's rule against its drive's scale this window (`robust.fitted`'s, the filter's prior
        # its first rows): a window's few rows the model cannot place, on a drive that fitted to 0.02 N m the window
        # before, moved a load in the robot's left hand from 0.50 to 0.63 kg and named its elbow's torque an amp
        prior, was, c, gate, side = blas.inv(w['P']), w['z'], robust.huber(), np.ones(len(left)), None
        groups = [np.flatnonzero(drive == k) for k in np.unique(drive)]
        for _ in range(regress.shape[1]):
            w['P'] = blas.inv(prior + blas.einsum('ri,rj->ij', regress * gate[:, None], regress))
            w['z'] = was + blas.mm(w['P'], blas.mm(regress.T, gate * (left - blas.mm(regress, was))))
            r, s = left - blas.mm(regress, w['z']), np.zeros(len(left))
            for at in groups:
                s[at] = robust.SPREAD * np.median(np.abs(r[at]))
            gate = np.where(s > 0.0, np.minimum(1.0, c * s / np.maximum(np.abs(r), np.finfo(float).tiny)), 1.0)
            now = np.sign(r) * (gate < 1.0)
            if side is not None and np.array_equal(now, side):
                break
            side = now
        r = (left - blas.mm(regress, w['z'])) * sigma
        w['read'] = np.bincount(drive, minlength=n_d)
        w['residual'] = np.sqrt(np.bincount(drive, r * r, minlength=n_d) / np.maximum(w['read'], 1))
    if 'zero' in got:
        w['zero'] = np.asarray(got['zero'], float)
    w['hours'] += got['seconds'] / 3600.0


def boxed(w, ys, taus, dt):
    """The robot's boxes off the window (`campaign.boxes`, its build's armature the rotors'): each read
    eased into `boxes` over BOX_WINDOWS where a box without a series spring wound up, and each
    encoder's zero read; rigid, only `zero`."""
    import numpy as np
    read = campaign.boxes(w['body'], ys, taus, dt, w['armature'])
    w['zero'] = read[:, ZERO].copy()
    got = (read[:, WIND] > 0.0) & w['box_on']
    n = np.minimum(w['box_n'][got] + 1, BOX_WINDOWS)
    w['boxes'][got] += (read[got] - w['boxes'][got]) / n[:, None]
    w['box_n'][got] += 1


def loaded(w, g=None):
    """The load identified in `w` (`deltas`) laid over the robot (`landed`): the links touched."""
    return landed(w, deltas(w), g)


def deltas(w):
    """{name: correction} of the load identified in `w` - the robot's hands' where past SIGMAS of their doubt,
    its torso's where past HUNG_KG - over `w['body']` as it stands, from the robot's build: what
    `landed` lays."""
    import numpy as np
    lay, body, nominal = w['lay'], w['body'], w['nominal']
    theta = w['z'] * w['unit']
    doubt = np.sqrt(np.maximum(np.diag(w['P']), 0.0)) * w['unit']
    current = sysid.truth(lay, body.m)
    loads = {}
    for s, site in enumerate(SITES):
        mass, h = float(theta[4 * s]), theta[4 * s + 1:4 * s + 4]
        loads[site] = (mass, h) if mass > max(HUNG_KG, SIGMAS * float(doubt[4 * s])) else (0.0, np.zeros(3))
    t_mass, t_where = w['torso']
    loads['torso'] = (float(t_mass), float(t_mass) * np.asarray(t_where, float)) if t_mass > HUNG_KG else (0.0, np.zeros(3))
    out = {}
    for site, (dm, dh) in loads.items():
        k = int(lay['col'][body.m.body(site).id])
        was = nominal[k:k + 10]
        target = was.copy()
        target[0] += dm
        target[1:4] += dh
        target[4:] += sysid.shifted(float(target[0]), target[1:4]) - sysid.shifted(float(was[0]), was[1:4])
        diff = target - current[k:k + 10]
        if float(np.max(np.abs(diff))) > 1e-12:
            for p, d in enumerate(diff):
                if abs(float(d)) > 1e-12:
                    out[lay['names'][k + p]] = float(d)
    return out


def landed(w, moved, g=None):
    """`moved` ({name: correction}, `deltas`) laid over `w['body']` (`identified.correct`), and onto
    `g['fr']` (the robot's weight, its hips' share and its modal masses) when `g` is given; the links
    touched."""
    body = w['body']
    touched = identified.correct(body, moved)
    if g is not None and moved:
        m = body.m
        mass = float(m.body_subtreemass[body.pelvis])
        limb = float(m.body_subtreemass[m.body('left_hip_yaw').id])
        trunk = float(m.body_subtreemass[body.torso])
        arm = 0.5 * sum(float(m.body_subtreemass[m.body(s + 'upper_arm').id]) for s in ('left_', 'right_'))
        forearm = 0.5 * sum(float(m.body_subtreemass[m.body(s + 'forearm').id]) for s in ('left_', 'right_'))
        fr = g['fr']
        fr[modal.WEIGHT] = mass * modal.G
        fr[modal.HIPS_BY] = mass / (mass - limb)
        fr[modal.MASS] = statics.masses(mass, limb, trunk, arm, forearm)
    return touched


def trimmed(said, joints, trim):
    """`trim` (`physics.World.trim`, a joint's place in `joints` its own) as `said` (`told`) has the robot's
    drives' torques: a drive whose torque an amp is named (an alarm, past its band by SIGMAS of its doubt) is
    told what is asked over 1 and its drift from then on, its torque at the joint the robot's law's again; a
    drive never named is told all of it. The filter reads the boards' currents, so its drift stays the
    drive's own whatever is laid here."""
    named = {name.rsplit('.', 1)[0] for name, _value, _band in said['alarms'] if name.endswith('.kt')}
    for name, drift in said['drift'].items():
        at = joints.index(name)
        if name in named or trim[at] != 1.0:
            trim[at] = 1.0 / (1.0 + drift['kt'])
    return trim


def _itself(theta, doubt, first):
    """`theta` and `doubt` with each drive's torque an amp, from `first` on, told of itself. The filter's mover is what
    a drive is asked over what it gives, 1 - 1 / k at k of its torque an amp: a hip at 0.80 read -0.250 in 12 walks
    of 12 (`tools/sim/wearing.py`, spread 0.001), and the band's 0.15 of itself was met at 0.870 and 1.176. Told
    k - 1, its doubt by the slope; a drive read past a hundredfold is held there."""
    theta, doubt = theta.copy(), doubt.copy()
    short = 1.0 - theta[first:]
    short = short * (short > UNIT['kt']) + UNIT['kt'] * (short <= UNIT['kt'])
    theta[first:], doubt[first:] = theta[first:] / short, doubt[first:] / (short * short)
    return theta, doubt


def _left(w, theta, doubt, first, since):
    """(the hours left to a service, what asks for it) `since` hours from the last: the interval's, or sooner a drift's
    - the names from `first` on - whose trend, past its `doubt`, meets its band."""
    left_h, nxt = float(w['service']['hours']) - since, 'interval'
    for k in range(first, len(w['names'])) if since >= float(w['service']['trend_h']) else ():
        if abs(theta[k]) > SIGMAS * doubt[k]:
            eta = (w['band'][k] - abs(theta[k])) / abs(theta[k]) * since
            if eta < left_h:
                left_h, nxt = eta, w['names'][k]
    return left_h, nxt


def _zeros(w):
    """[(name, rad, its band)] of the drives whose zero is off past the service's band, a box's own play more."""
    table, names_d = w['service'], w['lay']['drives']
    zero_band, out = float(table.get('zero', math.inf)), []
    for i, name in enumerate(names_d):
        play0, k0 = w['nominal_boxes'][i]
        zb = zero_band if w['box_on'][i] else max(zero_band, float(play0) + drives.mesh(name) / float(k0))
        if abs(float(w['zero'][i])) > zb:
            out.append(('%s.zero' % name, float(w['zero'][i]), zb))
    return out


def told(w):
    """What the filter has: {load {site: (kg, where it hangs, m, its doubt kg)}, drift {drive: {f
    N m, b N m s/rad, kt of itself, zero rad}}, doubt {name: its}, boxes {drive: (play of its own,
    wind-up of its own)}, alarms [(name, value, band)], hours, since, left_h, next, residual,
    read}."""
    import numpy as np
    names, names_d, table = w['names'], w['lay']['drives'], w['service']
    first, n_d = 4 * len(SITES), len(names_d)
    theta, doubt = _itself(w['z'] * w['unit'], np.sqrt(np.maximum(np.diag(w['P']), 0.0)) * w['unit'], first + 2 * n_d)
    load = {}
    for s, site in enumerate(SITES):
        mass, h = float(theta[4 * s]), theta[4 * s + 1:4 * s + 4]
        load[site] = (mass, tuple((h / mass).tolist()) if mass > HUNG_KG else (0.0, 0.0, 0.0),
                      float(doubt[4 * s]))
    t_mass, t_where = w['torso']
    load['torso'] = (float(t_mass), tuple(t_where), 0.0)
    drift = {name: {'f': float(theta[first + 2 * i]), 'b': float(theta[first + 2 * i + 1]),
                    'kt': float(theta[first + 2 * n_d + i]), 'zero': float(w['zero'][i])}
             for i, name in enumerate(names_d)}
    over = drag.named(np.abs(theta) - SIGMAS * doubt > w['band'], theta, w['band'], w['rate'], first)
    alarms = [(names[k], float(theta[k]), float(w['band'][k])) for k in np.flatnonzero(over)]
    if abs(float(t_mass)) > float(table['load_kg']):
        alarms.append(('torso.m', float(t_mass), float(table['load_kg'])))
    alarms += _zeros(w)
    boxes = {}
    for i, name in enumerate(names_d):
        if w['box_n'][i] == 0:
            continue
        play0, k0 = w['nominal_boxes'][i]
        play, k = w['boxes'][i, PLAY] / play0 - 1.0, 1.0 - w['boxes'][i, WIND] / k0
        boxes[name] = (float(play), float(k))
        for kind, value in (('play', play), ('wind_up', k)):
            if value > table[kind] and w['box_n'][i] >= BOX_TOLD[kind]:
                alarms.append(('%s.%s' % (name, kind), float(value), float(table[kind])))
    since = w['hours'] - w['serviced_at']
    left_h, nxt = _left(w, theta, doubt, first, since)
    if alarms and left_h > 0.0:
        left_h, nxt = 0.0, alarms[0][0]
    return {'load': load, 'drift': drift, 'doubt': dict(zip(names, doubt.tolist())), 'boxes': boxes,
            'alarms': alarms, 'hours': w['hours'], 'since': since, 'left_h': max(0.0, left_h), 'next': nxt,
            'residual': w['residual'][:n_d].tolist(), 'read': w['read'][:n_d].tolist()}


def torso_load(w, ys, dt):
    """(mass kg, (hx, hy, hz) m) of a load riding the robot's torso, read off its insoles' rows
    (`sysid.borne`) against its build's prediction on the samples its insoles bear it."""
    return sysid.done(torso_loading(w, ys, dt))


def torso_loading(w, ys, dt):
    """`torso_load` a part at a time (`sysid.borning`)."""
    import numpy as np
    lay, body = w['lay'], w['body']
    ys_arr = np.asarray(ys)
    Yb, fb = yield from sysid.borning(lay, body, ys_arr, dt, EVERY)
    at = np.arange(0, len(ys_arr) - 1, EVERY)
    alone = ~ys_arr[at, edge.TOUCH].reshape(len(at), -1, 3)[:, borne.ABOVE].any(axis=(1, 2))
    on = (fb[:, 0] > 2.0 * leap.TOUCH_N * sysid.LEVER_M) & alone
    Yb, fb = Yb[on], fb[on]
    b = body.m.body('torso').id
    k = lay['col'][b]
    A = Yb[:, :, k:k + 4].reshape(-1, 4)
    left = (fb - blas.mm(Yb, w['nominal'])).reshape(-1)
    theta, *_ = blas.lstsq(A, left)
    mass = float(theta[0])
    where = tuple((theta[1:4] / mass).tolist()) if abs(mass) > HUNG_KG else (0.0, 0.0, 0.0)
    w['torso'] = (mass, where)
    return mass, where

