"""Scaled board thermal network, NTC element follower, and die/thermistor observer anchor."""
import math

from coaxial.model import thermal

#: How many scale multipliers the calibration record carries (air, capacity, spread, ntc).
RECORD = 4

#: The observer's anchor - `thermal.c`'s THERMAL_ANCHOR_HZ and the
#: thermistor's two rules.
ANCHOR_HZ = 0.05
NTC_INVERT_MAX_S = 90.0
NTC_AT_LEG_K = 2.0

#: The nodes that are the board - everything but the motor - and the two
#: dies that read their own node.
BOARD_NODES = tuple(n for n in thermal.ALL_NODES if n not in thermal.MOTOR)
DIES = ('mcu', 'afe')
LEG_PATCHES = ('patch_u', 'patch_v', 'patch_w')


def apply(scale, base):
    """`base` with the scales on it: the air path and the capacity of every
    laminate node, the sources' ten edges, the thermistor's share.
    """
    cfg = dict(base)
    air, cap, spread, ntc = scale[:RECORD]
    cfg['board_to_ambient'] = base['board_to_ambient'] * air
    to_ambient, capacity = dict(base['to_ambient']), dict(base['capacity'])
    for node in thermal.LAMINATE:
        if base['area_share'].get(node, 0.0) > 0.0:
            to_ambient[node] = base['to_ambient'][node] * air
            capacity[node] = base['capacity'][node] * cap
    cfg['to_ambient'], cfg['capacity'] = to_ambient, capacity
    edges = list(base['edges'])
    for e in range(10):
        edges[e] = base['edges'][e] * spread
    cfg['edges'] = edges
    cfg['ntc_sees'] = base.get('ntc_sees', thermal.NTC_SEES_DRIVERS) * ntc
    cfg['ntc_tau_s'] = base.get('ntc_tau_s', thermal.NTC_TAU_S)
    return cfg


def rates(temps, cfg, power, speed_rpm, ambient=thermal.AMBIENT):
    """K/s per node: the net flows over the capacities."""
    net = thermal.net_flows(temps, power, cfg, ambient, speed_rpm)
    out = {}
    for node in thermal.ALL_NODES:
        cap = cfg['capacity'].get(node, 0.0)
        out[node] = net[node] / cap if cap > 0.0 else 0.0
    return out


def ntc_follow(temps, ntc, cfg, dt):
    """One step of the thermistor's element - `thermal_ntc_follow`: first
    order toward the weighted average of its two patches, and never past
    either.
    """
    f = min(1.0, max(0.0, cfg.get('ntc_sees', thermal.NTC_SEES_DRIVERS)))
    tau = cfg.get('ntc_tau_s', thermal.NTC_TAU_S)
    centre, leg = temps['board'], temps[thermal.NTC_PATCH]
    target = centre + f * (leg - centre)
    if tau > 0.0 and dt > 0.0:
        ntc += (target - ntc) * min(1.0, dt / tau)
    elif tau <= 0.0:
        ntc = target
    low_at, high_at = (('board', thermal.NTC_PATCH) if centre < leg
                       else (thermal.NTC_PATCH, 'board'))
    if ntc < temps[low_at]:
        return temps[low_at], low_at
    if ntc > temps[high_at]:
        return temps[high_at], high_at
    return ntc, None


def anchor(temps, ntc, cfg, power, seen, speed_rpm, since_s, *,
           ambient=thermal.AMBIENT):
    """Fold the thermometers into the observer - `thermal.c`'s `anchor`."""
    k = 1.0 - math.exp(-ANCHOR_HZ * since_s)
    net = thermal.net_flows(temps, power, cfg, ambient, speed_rpm)
    held, common, dies = set(), 0.0, 0
    for node in DIES:
        reading = seen.get(node)
        if reading is None:
            continue
        watt = power.get(node, 0.0)
        at = reading - watt * cfg['rth_die'].get(node, 0.0)
        temps[node] += k * (at - temps[node])
        held.add(node)
        edge = thermal.sink_edge(node)
        if edge is not None:
            # The node lags its patch: patch = node - P R + C R dT/dt.
            patch, r = thermal.EDGES[edge][1], cfg['edges'][edge]
            cap = cfg['capacity'].get(node, 0.0)
            rate = net[node] / cap if cap > 0.0 else 0.0
            implied = at - watt * r + cap * r * rate
            common += implied - temps[patch]
            temps[patch] += k * (implied - temps[patch])
            held.add(patch)
        dies += 1
    reading = seen.get('ntc')
    if not dies:
        return _anchor_degraded(temps, ntc, cfg, reading, k), False
    # The rest of the laminate moves with the dies.
    _pull_laminate(temps, cfg, held, k * common / dies)
    f = cfg.get('ntc_sees', thermal.NTC_SEES_DRIVERS)
    if reading is not None and f > 0.01:
        ntc = _anchor_ntc(temps, ntc, cfg, reading, f, held, k, since_s=since_s)
    return ntc, True


def _pull_laminate(temps, cfg, held, pull):
    """Every laminate node nothing anchored, pulled by the dies' common miss.
    """
    for node in BOARD_NODES:
        if node not in held and cfg['capacity'].get(node, 0.0) > 0.0:
            temps[node] += pull


def _lag_gain(cfg, since_s):
    """How much of a fresh miss the thermistor's lag hides, 1 to 8."""
    tau = cfg.get('ntc_tau_s', thermal.NTC_TAU_S)
    if tau > 0.0 and since_s > 0.0:
        return min(8.0, max(1.0, 0.5 * tau / since_s))
    return 1.0


def _anchor_ntc(temps, ntc, cfg, reading, f, held, k, *, since_s):
    """The thermistor against the element as modelled; the miss through the
    share and the lag, one for one at the leg.
    """
    miss = reading - ntc
    leg, centre = temps[thermal.NTC_PATCH], temps['board']
    at_leg = leg >= centre and (reading >= leg - NTC_AT_LEG_K
                                or ntc >= leg - NTC_AT_LEG_K)
    fresh = since_s <= NTC_INVERT_MAX_S
    through = (1.0 if at_leg else
               ((_lag_gain(cfg, since_s) / f) if fresh else 0.0))
    move = k * miss * through
    for patch in LEG_PATCHES:          # one layout, mirrored
        if patch not in held:
            temps[patch] += move
    return ntc + k * miss


def _anchor_degraded(temps, ntc, cfg, reading, k):
    """Degraded: no die, the whole laminate on the thermistor's miss."""
    if reading is None:
        return ntc
    miss = reading - ntc
    for node in BOARD_NODES:
        if cfg['capacity'].get(node, 0.0) > 0.0:
            temps[node] += k * miss
    return ntc + k * miss
