"""What the robot's wear comes to: the load, the drifts past their bands, the service due."""
import math

from machine.identify import drag
from machine.body import drives
from machine.identify.wear_movers import BOX_TOLD, HUNG_KG, PLAY, SIGMAS, SITES, UNIT, WIND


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
        if not abs(theta[k]) > SIGMAS * doubt[k]:
            continue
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
