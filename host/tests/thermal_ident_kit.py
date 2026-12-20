"""C-to-Python mirror parity and online thermal identification checks for test_thermal_core."""
import ctypes
import math
import os
from typing import Any, Dict, Tuple

from tools.cores.thermal import (
    AMBIENT, NODES, SCALES, THERMAL, GroundTruth, Ident, Model, losses, power,
)

#: The mirror's numbers are the C's. `coaxial/kalman/thermal_ident.py` says
#: every number in it has the same name and value as in the C; this
#: reads both and holds them to it, so the stand-in identifies the way
#: the board will and a constant tuned on one cannot drift from the
#: other. The bench: "check that the C on the target is a
#: one-to-one mapping of what is in Python - without the ground truth,
#: of course, which comes from real sensor values".
C_TO_MIRROR = (
    ('IDENT_DT_SLICE', 'SLICE_S'), ('IDENT_EPS_T', 'EPS_T'),
    ('IDENT_EPS_S', 'EPS_S'), ('IDENT_EPS_AMB', 'EPS_AMB'),
    ('IDENT_NOISE_GAIN', 'NOISE_GAIN'),
    ('IDENT_EXCITATION_MIN', 'EXCITATION_MIN'),
    ('IDENT_INNOVATION_FOLLOW', 'INNOVATION_FOLLOW'),
    ('IDENT_SETTLE_SAMPLES', 'SETTLE_SAMPLES'),
    ('IDENT_GATE_SIGMAS', 'GATE_SIGMAS'), ('IDENT_STILL_GAIN', 'STILL_GAIN'),
    ('IDENT_MOVE_SHARE', 'MOVE_SHARE'), ('IDENT_RATIO_STABLE', 'RATIO_STABLE'),
    ('IDENT_RATIO_UNCERTAIN', 'RATIO_UNCERTAIN'),
    ('IDENT_STABLE_RUNS', 'STABLE_RUNS'),
    ('THERMAL_IDENT_MIN_HORIZON_S', 'MIN_HORIZON_S'),
    ('THERMAL_IDENT_MAX_HORIZON_S', 'MAX_HORIZON_S'),
    ('THERMAL_IDENT_BLIND_S', 'BLIND_S'),
    ('THERMAL_IDENT_SCALE_MIN', 'SCALE_MIN'),
    ('THERMAL_IDENT_SCALE_MAX', 'SCALE_MAX'),
    ('THERMAL_IDENT_AMBIENT_MIN_C', 'AMBIENT_MIN_C'),
    ('THERMAL_IDENT_AMBIENT_MAX_C', 'AMBIENT_MAX_C'),
    ('THERMAL_IDENT_RECORD', 'RECORD'),
    ('THERMAL_ANCHOR_HZ', 'ANCHOR_HZ'),
    ('THERMAL_NTC_INVERT_MAX_S', 'NTC_INVERT_MAX_S'),
    ('THERMAL_NTC_AT_LEG_K', 'NTC_AT_LEG_K'),
)
C_TABLES = ('PRIOR_SIGMA', 'SIGMA_CONVERGING', 'SIGMA_STABLE', 'DRIFT_VAR',
            'FLOOR_SHARE', 'VAR_MAX', 'ONLINE')


def c_numbers():
    """Every `#define NAME number` and every `static const float|bool
    NAME[...] = { ...
    """
    import re

    text = ''
    for name in ('src/thermal_ident.c', 'inc/thermal_ident.h', 'src/thermal.c',
                 'inc/thermal.h'):
        with open(os.path.join(THERMAL, name), encoding='utf-8') as f:
            text += f.read() + '\n'

    def number(token):
        token = token.strip().rstrip('fFuUlL')
        if token in ('true', 'false'):
            return token == 'true'
        return float(token)

    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)     # comments carry numbers too
    scalars = {m.group(1): number(m.group(2)) for m in re.finditer(
        r'^#define\s+([A-Z_0-9]+)\s+(-?[0-9][0-9.eE+-]*[fFuUlL]?)\s*$',
        text, re.M)}
    tables = {}
    for m in re.finditer(r'static const (?:float|bool)\s+([A-Z_]+)\[[^\]]*\]'
                         r'\s*=\s*\{([^}]*)\}', text):
        try:
            tables[m.group(1)] = tuple(number(v) for v in m.group(2).split(',')
                                       if v.strip())
        except ValueError:
            continue                        # a table of names, not numbers
    return scalars, tables


def test_the_mirror_carries_the_cs_numbers(report, lib):
    """Every constant the mirror names is the C's, by name and value."""
    from coaxial.kalman import thermal_ident as mirror

    scalars, tables = c_numbers()
    missing = [c for c, _p in C_TO_MIRROR if c not in scalars]
    missing += [t for t in C_TABLES if t not in tables]
    report.check('every constant this check names is found in the C',
                 not missing, 'missing %s' % missing)
    off = []
    for c_name, py_name in C_TO_MIRROR:
        if c_name in scalars:
            c, p = scalars[c_name], getattr(mirror, py_name)
            if abs(float(c) - float(p)) > 1e-9 * max(1.0, abs(float(c))):
                off.append('%s %s != %s %s' % (c_name, c, py_name, p))
    report.check('and every scalar - slices, gains, gates, ratios, horizons, '
                 'clamps, the anchor\'s three - is the mirror\'s to the number',
                 not off, off)
    off = []
    for name in C_TABLES:
        if name in tables:
            c, p = tables[name], tuple(getattr(mirror, name))
            if len(c) != len(p) or any(
                    abs(float(a) - float(b)) > 1e-9 * max(1.0, abs(float(a)))
                    for a, b in zip(c, p)):
                off.append('%s C %s mirror %s' % (name, c, p))
    report.check('and every table over the five quantities - priors, the '
                 'two thresholds, drift, floor shares, ceilings, which are '
                 'online - is the same five numbers',
                 not off, off)


def test_the_mirror_walks_with_the_c(report, lib):
    """The C chain and the mirror chain on the same watts and the same
    readings, sample by sample: one-to-one measured on a walk, not only
    on the constants.
    """
    import copy
    from coaxial.model import thermal
    from coaxial.kalman import thermal_ident as mirror

    truth = GroundTruth(lib, air=2.0)
    observer = Model(lib)
    ident = Ident(lib, observer)
    watt = power(lib, phase_sq=(900.0, 900.0, 900.0), duty=(0.5, 0.5, 0.5),
                 link_volts=48.0, switching=True)
    quiet = power(lib)
    blind = (math.nan, math.nan, math.nan)

    # The tape, off the C chain: every second's watts and readings, and the C's
    # answer at every reading.
    tape, c_trace = [], []
    for _cycle in range(2):
        for phase, watts, seconds in (('run', watt, 600), ('cool', quiet, 1200)):
            for step in range(seconds):
                truth.model.step(watts, 1.0)
                seen = blind
                if phase == 'cool' and (step + 1) % 30 == 0:
                    seen = (truth.model.ntc() + truth.noise(),
                            truth.model.junction({}, 'afe') + truth.noise(),
                            truth.model.junction({}, 'mcu') + truth.noise())
                tape.append((watts, seen))
                ident.run(watts, 1.0, seen)
                if seen is not blind:
                    c_trace.append((ident.state(), ident.scale('air'),
                                    ident.scale('capacity'), ident.ambient(),
                                    ident.innovation(), ident.margin(),
                                    observer.ntc(), observer.at('mcu'),
                                    observer.at('board')))

    # The mirror on the tape, as `SimulatedThermal._integrate` runs it.
    base = copy.deepcopy(thermal.CFG)
    node = {n: AMBIENT for n in thermal.ALL_NODES}
    ntc, ambient, since = AMBIENT, AMBIENT, 0.0
    py = mirror.Identifier(0.1, AMBIENT)
    cfg = py.apply(base)
    p_trace = []
    for watts, seen in tape:
        net = thermal.net_flows(node, watts, cfg, ambient, 0.0)
        for name in thermal.ALL_NODES:
            cap = cfg['capacity'].get(name, 0.0)
            if cap > 0.0:
                node[name] += net[name] / cap
        since += 1.0
        sample = None
        if not math.isnan(seen[0]):
            sample = {'ntc': seen[0], 'afe': seen[1], 'mcu': seen[2]}
            ntc, _settled = mirror.anchor(node, ntc, cfg, watts, sample, 0.0,
                                          since, ambient=ambient)
            since = 0.0
        ntc = mirror.ntc_follow(node, ntc, cfg, 1.0)[0]
        if py.step(node, ntc, base, watts, 0.0, sample, 1.0):
            cfg = py.apply(base)
        ambient = py.ambient
        if sample:
            p_trace.append((py.state, py.scale[0], py.scale[1], py.ambient,
                            py.innovation_k, py.margin(0.8), ntc, node['mcu'],
                            node['board']))

    worst = [max(abs(c[k] - p[k]) for c, p in zip(c_trace, p_trace))
             for k in range(1, 9)]
    apart = sum(1 for c, p in zip(c_trace, p_trace) if c[0] != p[0])
    report.check('eighty readings on the tape, and the C and the mirror say '
                 'the same state at every one of them',
                 len(c_trace) == 80 and len(p_trace) == 80 and apart == 0,
                 '%d and %d samples, states apart at %d'
                 % (len(c_trace), len(p_trace), apart))
    report.check('the identification agrees to two hundredths - air and '
                 'capacity within 0.02, the room within 0.2 K, the judged '
                 'innovation within 0.01 K, the margin within 0.01',
                 worst[0] < 0.02 and worst[1] < 0.02 and worst[2] < 0.2
                 and worst[3] < 0.01 and worst[4] < 0.01,
                 'air %.4f cap %.4f room %.3f inn %.4f margin %.4f'
                 % tuple(worst[:5]))
    report.check('and the two observers under them within a tenth of a '
                 'kelvin on the thermistor, the MCU and the centre',
                 all(w < 0.1 for w in worst[5:]),
                 'ntc %.3f mcu %.3f board %.3f' % tuple(worst[5:]))


def test_the_stand_ins_losses_are_the_cs(report, lib):
    """The stand-in's loss model (`coaxial.model.thermal.power_estimate`) is
    `thermal_power_estimate`: the same numbers, the same watts on the same loads."""
    from coaxial.model import thermal

    c_loss = losses(lib)
    off = sorted(set(c_loss) ^ set(thermal.LOSSES)) + [
        k for k, v in c_loss.items()
        if k in thermal.LOSSES and not math.isclose(v, thermal.LOSSES[k], rel_tol=1e-6)]
    report.check("the mirror's losses are thermal_losses's, by name and value", not off,
                 ', '.join(off))
    loads: Tuple[Tuple[Dict[str, Any], Any], ...] = (
        (dict(phase_amps=(30.0, -15.0, -15.0), duty=(0.6, 0.4, 0.5), link_volts=24.0,
              link_amps=-1.0, switching=True, afe_on=True, t_dead_s=33.7e-9),
         (80.0, 60.0, 25.0)),
        (dict(phase_sq=(900.0, 450.0, 200.0), duty=(0.5, 0.5, 0.5), link_volts=48.0,
              link_amps=-1.0, switching=True, afe_on=False, speed_rpm=2000.0, t_dead_s=65e-9),
         None),
        (dict(phase_amps=(5.0, 0.0, -5.0), link_volts=0.0, link_amps=12.0, switching=False,
              afe_on=True), None),
    )
    worst = 0.0
    for load, phase_c in loads:
        c = power(lib, phase_c=phase_c, r_phase=thermal.LOSSES['r_phase'], **load)
        py = thermal.power_estimate(load, phase_c)
        worst = max([worst] + [abs(c[n] - py[n]) / max(1e-3, abs(c[n])) for n in NODES])
    report.check('three loads, every node: the mirror within 1e-4 of the C', worst < 1e-4,
                 'worst %.2e' % worst)


def test_the_room_is_identified(report, lib):
    """The board has no ambient sensor: the room is the fifth quantity."""
    truth = GroundTruth(lib, air=1.0)
    observer = Model(lib)
    ident = Ident(lib, observer)
    lib.thm_ambient.argtypes = [ctypes.c_void_p, ctypes.c_float]
    watt = power(lib, phase_sq=(900.0, 900.0, 900.0), duty=(0.5, 0.5, 0.5),
                 link_volts=48.0, switching=True)
    quiet = power(lib)
    truth.cycle(ident, watt, 600.0, 1200.0)
    # Within six kelvin after one cycle: the room's wide prior lets it take
    # some of the cooldown's early state error, which the anchored nodes do not
    # feel and the next cycles correct.
    report.check('a run and a cooldown in the room it woke in: the room is '
                 'identified within six kelvin, the air scale near one',
                 abs(ident.ambient() - 25.0) < 6.0
                 and abs(ident.scale('air') - 1.0) < 0.4,
                 'room %.1f C, air %.2f, %s'
                 % (ident.ambient(), ident.scale('air'), ident.state()))
    # Out into the cold, idling: the board cools toward a room the model does
    # not know.
    lib.thm_ambient(truth.model.h, -20.0)
    trace = []
    truth.cycle(ident, quiet, 0.0, 2400.0, trace=trace)
    states = [t[0] for t in trace]
    # The room is reset when the model stops predicting: its sigma
    # back to the ten-kelvin prior at the first UNCERTAIN sample, the air
    # scale's untouched, so the step is charged to the room.
    at_reset = [t[5] for t in trace if t[0] == 'UNCERTAIN']
    report.check('carried to -20 C: UNCERTAIN, with the room\'s sigma back '
                 'at its prior on the first such sample, then the room found '
                 'within forty minutes and the air scale not blamed for it',
                 'UNCERTAIN' in states and at_reset
                 and abs(at_reset[0] - 10.0) < 1.0
                 and abs(ident.ambient() + 20.0) < 6.0
                 and abs(ident.scale('air') - 1.0) < 0.5,
                 'room %.1f C, air %.2f, %s' % (ident.ambient(),
                                               ident.scale('air'),
                                               ' > '.join(s for i, s in enumerate(states)
                                                          if i == 0 or s != states[i - 1])))
    lib.thm_ambient(truth.model.h, 25.0)
    truth.cycle(ident, quiet, 0.0, 2400.0)
    report.check('and back into the room: found again',
                 abs(ident.ambient() - 25.0) < 6.0
                 and abs(ident.scale('air') - 1.0) < 0.5,
                 'room %.1f C, air %.2f, %s' % (ident.ambient(),
                                               ident.scale('air'), ident.state()))


def test_an_idle_board_stays_uncertain(report, lib):
    """A board that is not switching gives the identification nothing."""
    truth = GroundTruth(lib, air=2.0)
    observer = Model(lib)
    ident = Ident(lib, observer)
    quiet = power(lib)                 # the housekeeping alone
    # Settle both at their idle equilibria first, blind: the warm-up from a
    # cold start is a transient of its own and not what is asked.
    blind = (math.nan, math.nan, math.nan)
    for _ in range(3600):
        truth.model.step(quiet, 1.0)
        ident.run(quiet, 1.0, blind)
    # Then forty minutes idling on the housekeeping, read every thirty seconds
    # as the board reads: `cycle` cools on no power at all, a cooldown and not
    # an idle.
    for step in range(2400):
        truth.model.step(quiet, 1.0)
        seen = blind
        if (step + 1) % 30 == 0:
            seen = (truth.model.ntc() + truth.noise(),
                    truth.model.junction(quiet, 'afe') + truth.noise(),
                    truth.model.junction(quiet, 'mcu') + truth.noise())
        ident.run(quiet, 1.0, seen)
    report.check('forty idle minutes in a box, sampled every thirty '
                 'seconds: no sample moved the scales',
                 ident.updates() == 0,
                 '%d updates, air %.2f' % (ident.updates(), ident.scale('air')))
    report.check('and the board stays UNCERTAIN - its margin in hand until '
                 'something switches',
                 ident.state() == 'UNCERTAIN', ident.state())
    # The margin is the floor, whatever the floor is set to: idle is no
    # evidence. The innovation alone would say full span here: at rest it sits
    # at the thermometers' floor.
    report.check('and the margin is the floor it was given - 0.80, 0.70 - '
                 'the model doubted whole, since idle taught it nothing',
                 abs(ident.margin(0.8) - 0.8) < 1e-6
                 and abs(ident.margin(0.7) - 0.7) < 1e-6
                 and abs(ident.doubt() - 1.0) < 1e-6,
                 'margin %.3f / %.3f, doubt %.2f'
                 % (ident.margin(0.8), ident.margin(0.7), ident.doubt()))


def test_the_scales_are_identified_against_a_ground_truth(report, lib):
    """The identification finds a board's air path from its own
    thermometers, says how sure it is, and notices when the situation
    changes.
    """
    truth = GroundTruth(lib, air=2.0)
    observer = Model(lib)
    ident = Ident(lib, observer)
    watt = power(lib, phase_sq=(900.0, 900.0, 900.0), duty=(0.5, 0.5, 0.5),
                 link_volts=48.0, switching=True)
    report.check('it starts uncertain, at the derived defaults',
                 ident.state() == 'UNCERTAIN'
                 and all(abs(ident.scale(s) - 1.0) < 1e-6 for s in SCALES),
                 '%s, %s' % (ident.state(),
                             ['%.2f' % ident.scale(s) for s in SCALES]))
    trace = []
    for _ in range(3):
        truth.cycle(ident, watt, 600.0, 1200.0, trace=trace)
    air = ident.scale('air')
    report.check('three cycles in a box: the air scale lands near two',
                 abs(air - 2.0) < 0.4,
                 '%.2f +- %.2f after %d updates'
                 % (air, ident.sigma('air'), ident.updates()))
    report.check('and it says so: CONVERGING or STABLE, the innovation '
                 'near the thermometers\' floor',
                 ident.state() in ('CONVERGING', 'STABLE')
                 and ident.innovation() < 0.5,
                 '%s, innovation %.2f K' % (ident.state(), ident.innovation()))
    states = [t[0] for t in trace]
    report.check('the state went UNCERTAIN, then CONVERGING',
                 states[0] == 'UNCERTAIN' and 'CONVERGING' in states,
                 ' > '.join(s for i, s in enumerate(states)
                            if i == 0 or s != states[i - 1]))
    report.check('the other scales stayed near one - nothing about them '
                 'in the data was allowed to move them far',
                 all(abs(ident.scale(s) - 1.0) < 0.5
                     for s in ('capacity', 'spread', 'ntc')),
                 ['%.2f' % ident.scale(s) for s in SCALES])
    # The margin is continuous: the floor with the model doubted
    # whole, one when not at all, the evidence between; the floor is the
    # caller's.
    boxed = ident.margin(0.8)
    report.check('the margin has risen off its 0.80 floor to the whole span '
                 'on the evidence of the cooldowns - the doubt gone, the '
                 'floor no longer shows',
                 0.95 < boxed <= 1.0 and abs(ident.margin(0.7) - boxed) < 1e-6
                 and abs(ident.margin(1.0) - 1.0) < 1e-6,
                 'margin %.3f at 0.8, %.3f at 0.7, doubt %.2f'
                 % (boxed, ident.margin(0.7), ident.doubt()))

    # The box comes off, a fan goes on.
    settled = ident.state()
    truth.situation(0.5)
    trace = []
    truth.cycle(ident, watt, 600.0, 1200.0, trace=trace)
    states = [t[0] for t in trace]
    # The margin falls with the state: within the fan's first cooldown the
    # innovation says the model is wrong and the envelope is back near its
    # floor, as far as the evidence says.
    least = min(t[4] for t in trace)
    report.check('and within the fan\'s first cooldown the margin fell back '
                 'toward the floor',
                 least < boxed - 0.05 and least >= 0.8 - 1e-6,
                 'least %.3f after %.3f' % (least, boxed))
    report.check('a halved air path is caught: UNCERTAIN within the first '
                 'cooldown after it (from %s)' % settled,
                 'UNCERTAIN' in states,
                 ' > '.join(s for i, s in enumerate(states)
                            if i == 0 or s != states[i - 1]))
    for _ in range(3):
        truth.cycle(ident, watt, 600.0, 1200.0, trace=trace)
    air = ident.scale('air')
    report.check('and four cycles later the air scale has re-landed near '
                 'a half', abs(air - 0.5) < 0.15,
                 '%.2f +- %.2f, %s' % (air, ident.sigma('air'), ident.state()))
    report.check('with the state back to CONVERGING or STABLE',
                 ident.state() in ('CONVERGING', 'STABLE'), ident.state())

    # Nothing is resumed: a fresh identifier is
    # at the floor and doubted whole, whatever an earlier run found. A good
    # observer earns its span within a few samples; a resumed one runs on last
    # week's box.
    fresh = Ident(lib, Model(lib))
    report.check('a fresh identifier is UNCERTAIN at one, its margin at the '
                 'floor - 0.8, or 0.7 if that is the floor - and its doubt '
                 'whole; nothing is resumed',
                 fresh.state() == 'UNCERTAIN'
                 and abs(fresh.scale('air') - 1.0) < 1e-6
                 and abs(fresh.margin(0.8) - 0.8) < 1e-6
                 and abs(fresh.margin(0.7) - 0.7) < 1e-6
                 and abs(fresh.doubt() - 1.0) < 1e-6,
                 '%s %.2f margin %.3f' % (fresh.state(), fresh.scale('air'),
                                          fresh.margin(0.8)))
