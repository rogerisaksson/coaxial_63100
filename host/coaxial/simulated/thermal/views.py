"""The rows between `world_stand.c` and the stand-in's thermal observer: its load, its views decoded."""
import math

from coaxial.comm.wire import BYTE_FRACTION, CENTI, MICRO, MILLI, centi, micro, milli
from coaxial.model import inverter, thermal

#: Where each reply's registers stand, as comms/src/cmd_thermal.c lays them: the state's, the budget's, the network's and the
#: truth's.
MS_PER_S = 1000.0
NODE_COUNT = 20
STATE_AMBIENT_AT = 20
STATE_EXP_NTC_AT = 21
STATE_SETTLED_AT = 22
STATE_NTC_AT = 23
STATE_AFE_AT = 24
STATE_MCU_AT = 25
STATE_SAMPLED_AT = 26
STATE_SEEN_MS_AT = 27
STATE_CLOCK_MS_AT = 28
STATE_STEPS_AT = 29
STATE_RPM_AT = 30
STATE_JUNC_START = 33
STATE_JUNC_END = 36

#: The budget's registers.
BUDGET_WORST_AT = 20
BUDGET_WORST_NODE_AT = 21
BUDGET_MILLIS_AT = 22
BUDGET_THROTTLING_AT = 23
BUDGET_TRIPPED_AT = 24
BUDGET_DERATE_AT = 25
BUDGET_SOAK_START = 27
BUDGET_SOAK_END = 47
BUDGET_WINDING_C_AT = 47
BUDGET_WINDING_USED_AT = 48
BUDGET_WINDING_DERATE_AT = 49
BUDGET_TRIPS_AT = 50
BUDGET_HOLD_AMPS_AT = 51

#: The network's fields and strides, the identification's, and the truth's registers.
NET_NODE_FIELDS = ('capacity', 'to_ambient', 'area_share', 'rth_die', 'forced')
NET_FIELD_STRIDE = 5
NET_EDGES_AT = 100
NET_EDGE_STRIDE = 3
IDENT_SCALE_STRIDE = 3
IDENT_TAIL_COUNT = 7
TRUTH_AMBIENT_AT = 23
TRUTH_LOAD_AT = 24
TRUTH_ASKED_AT = 25


def load_row(buf, sample, duty, told):
    """A `sample` of the drive's as `world_stand_run` takes its load (world_stand.h), into `buf`: its phases' amps and their squares, its link, the bridge's
    `duty`; `told` whether the AFE is on, the rotor's rpm, whether the meter is locked, whether the envelope acts, the drive's clamp, A."""
    (afe_on, rpm, locked, acting, clamp), still = told, (0.0, 0.0, 0.0)
    buf[0], buf[1] = float(bool(afe_on)), float(bool(sample.get('switching')))
    buf[2], buf[3], buf[4] = duty or still
    buf[5], buf[6], buf[7] = sample.get('amps') or still
    buf[8], buf[9] = float(sample.get('link') or 0.0), float(sample.get('link_amps', -1.0))
    buf[10], buf[11] = float(rpm or 0.0), inverter.T_DEAD
    buf[12], buf[13], buf[14] = float(bool(locked)), float(bool(acting)), float(clamp or 0.0)
    buf[15], buf[16], buf[17] = sample.get('squares') or (-1.0, -1.0, -1.0)
    return buf


def centi_val(value):
    """Quantize `value` to wire hundredths."""
    return centi(value) / CENTI


def milli_val(value):
    """Quantize `value` to wire thousandths."""
    return milli(value) / MILLI


def micro_val(value):
    """Quantize `value` to wire millionths."""
    return micro(value) / MICRO


def none_or_centi(value):
    """Return `None` for `NaN` thermometer readings, otherwise wire hundredths."""
    return None if math.isnan(value) else centi_val(value)


def decode_state(v, nodes, every_s: float, settle_s: float, idle_seen_ago_s: float) -> dict:
    """Decode `stand.STATE` view vector `v` into `Thermal.state()` dict shape."""
    expected = centi_val(v[STATE_EXP_NTC_AT])
    settled = bool(v[STATE_SETTLED_AT])
    sampled = bool(v[STATE_SAMPLED_AT])
    raw_ntc = v[STATE_NTC_AT]
    ntc = centi_val(raw_ntc) if sampled and not math.isnan(raw_ntc) else expected
    return {
        'ntc': ntc,
        'nodes': {n: centi_val(t) for n, t in zip(nodes, v[:NODE_COUNT])},
        'ambient': centi_val(v[STATE_AMBIENT_AT]),
        'expected_ntc': expected,
        'seconds': int(v[STATE_CLOCK_MS_AT] / MS_PER_S),
        'settled': settled or not sampled,
        'sample_every_s': every_s,
        'sample_settle_s': settle_s,
        'afe': none_or_centi(v[STATE_AFE_AT]),
        'mcu': none_or_centi(v[STATE_MCU_AT]),
        'seen_s_ago': milli_val(v[STATE_SEEN_MS_AT] / MS_PER_S) if sampled else idle_seen_ago_s,
        'steps': int(v[STATE_STEPS_AT]),
        'error': centi_val(expected - ntc),
        'junction_over': [centi_val(x) for x in v[STATE_JUNC_START:STATE_JUNC_END]],
        'speed_rpm': int(v[STATE_RPM_AT]),
    }


def decode_budget(v, nodes, duty_triple) -> dict:
    """Decode `stand.BUDGET` view vector `v` into `Thermal.budget()` dict shape."""
    used = {n: v[k] / BYTE_FRACTION for k, n in enumerate(nodes)}
    millis = v[BUDGET_MILLIS_AT]
    return {
        'used': used,
        'worst': v[BUDGET_WORST_AT] / BYTE_FRACTION,
        'worst_node': nodes[int(v[BUDGET_WORST_NODE_AT])],
        'seconds_to_limit': millis / MS_PER_S if millis >= 0 else None,
        'throttling': bool(v[BUDGET_THROTTLING_AT]),
        'tripped': bool(v[BUDGET_TRIPPED_AT]),
        'trips': int(v[BUDGET_TRIPS_AT]),
        'derate': micro_val(v[BUDGET_DERATE_AT]),
        'soak_j': {n: milli_val(j) for n, j in zip(nodes, v[BUDGET_SOAK_START:BUDGET_SOAK_END])},
        'duty': [micro_val(d) for d in duty_triple],
        'winding_c': centi_val(v[BUDGET_WINDING_C_AT]),
        'winding_used': v[BUDGET_WINDING_USED_AT] / BYTE_FRACTION,
        'winding_derate': micro_val(v[BUDGET_WINDING_DERATE_AT]),
        'hold_amps': milli_val(v[BUDGET_HOLD_AMPS_AT]),
    }


def decode_network(v, nodes) -> dict:
    """Decode `stand.NETWORK` view vector `v` into `Thermal.network()` dict shape."""
    node_map = {
        n: dict(zip(NET_NODE_FIELDS, v[NET_FIELD_STRIDE * k:NET_FIELD_STRIDE * k + NET_FIELD_STRIDE]))
        for k, n in enumerate(nodes)
    }
    edges = [
        (nodes[int(v[base])], nodes[int(v[base + 1])], v[base + 2])
        for base in (NET_EDGES_AT + NET_EDGE_STRIDE * e for e in range(len(thermal.EDGES)))
    ]
    return {'nodes': node_map, 'edges': edges}


def decode_ident(v, app_name: str, truth_info: dict) -> dict:
    """Decode `stand.IDENT` view vector `v` into `Thermal.identification()` dict shape."""
    scales, sigma, online = {}, {}, []
    for k, name in enumerate(thermal.IDENT_SCALES):
        base = 1 + IDENT_SCALE_STRIDE * k
        scales[name], sigma[name] = milli_val(v[base]), milli_val(v[base + 1])
        if v[base + 2]:
            online.append(name)
    rest = 1 + IDENT_SCALE_STRIDE * len(thermal.IDENT_SCALES)
    innovation, margin, updates, ambient, ambient_sigma, floor, cap = v[rest:rest + IDENT_TAIL_COUNT]
    return {
        'state': thermal.IDENT_STATES[int(v[0])],
        'scales': scales,
        'sigma': sigma,
        'online': online,
        'innovation_k': milli_val(innovation),
        'margin': micro_val(margin),
        'ambient': centi_val(ambient),
        'ambient_sigma': centi_val(ambient_sigma),
        'updates': int(updates),
        'saves': 0,
        'since_save_s': None,
        'margin_floor': micro_val(floor),
        'trip_cap': micro_val(cap),
        'application': app_name,
        'truth': truth_info,
    }


def decode_truth(v, name: str, laid: dict, switches: int, since_s: float, switching: bool,
                 tour: bool, *, has_cycle: bool) -> dict:
    """Decode `stand.TRUTH` view vector `v` into `SimulatedThermal.truth()` dict shape."""
    return {
        'situation': name,
        'air': laid['air'],
        'capacity': laid['capacity'],
        'ambient': v[TRUTH_AMBIENT_AT],
        'switches': switches,
        'since_s': since_s,
        'switching': switching,
        'tour': tour,
        'load_a': v[TRUTH_LOAD_AT] if has_cycle else None,
        'asked_a': v[TRUTH_ASKED_AT] if has_cycle else None,
    }
