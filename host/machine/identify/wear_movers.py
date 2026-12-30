"""What may move of the robot's build: a load a site, a drive's friction and torque an amp."""
import math
from typing import Any

from machine.identify import campaign, drag, sysid
from machine.body import drives, mechatronics, peripherals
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
