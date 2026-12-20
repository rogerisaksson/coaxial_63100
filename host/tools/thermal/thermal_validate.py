"""Check every parameter in the thermal model against what was measured.

Not a re-run of the calibration - a check that each number traces to a
measurement, and that the model with those numbers lands where the camera
did. A network can have the right resistances and still not converge, and a
parameter can be set without anyone remembering where it came from.

Every line says SOURCE (which measurement it comes from) or ASSUMED.
"""
import argparse
import sys

from coaxial.draw.thermalmap import LAYOUT, render
from coaxial.model import thermal
from motor.constants import PI
from coaxial.model.thermal import (AMBIENT, CFG, DRIVER_RISE_SWITCHING, NODES, NTC_OFFSET,
                                   NTC_SEES_DRIVERS, board_from_ntc, expected_ntc,
                                   settled_fraction, tau_minutes)

#: The camera. Dead surface is the reference; ntc is the board's.
CAMERA = {
    'passive': {'dead': 30.0, 'mcu': 45.0, 'regulators': 38.0, 'bridge': 31.0,
                'afe': 31.0, 'hotswap': 31.0, 'ntc': 36.0},
    'afe on': {'dead': 31.1, 'mcu': 45.3, 'regulators': 39.2, 'afe': 37.0,
               'hotswap': 31.0},
    'traffic': {'dead': 31.4, 'mcu': 45.0, 'regulators': 39.0, 'afe': 37.3,
                'hotswap': 31.0},
    'switching': {'dead': 40.0, 'mcu': 57.3, 'regulators': 60.0,
                  'bridge': 50.1, 'afe': 40.0, 'hotswap': 46.0, 'ntc': 55.6},
}

#: Measured, but through a supply whose shunt is not trusted.
SUPPLY_IDLE_A = 0.050
LINK_V = 24.0
DISC_AREA_M2 = 2.0 * PI * 0.05 ** 2
#: The cooling curve's time constant over its 11 samples, min.
TAU_MIN = 6.8
#: What each zone took of the supply's power, W: the MCU and the regulators passive, the AFE by its rail on.
MCU_W, REGULATORS_W, AFE_W = 0.666, 0.534, 0.13
#: What the AFE's zone rose by that, K; what the bridge's rose as the gates switched, K, and half their power, W.
AFE_K, BRIDGE_K, BRIDGE_W = 5.4, 9.1, 0.60
#: How near the NTC's law and its inverse come to the camera's, K.
NTC_OFF_K = 0.2
#: Runs told how far each settles, min.
RUNS_MIN = (5, 10, 25)


def rule(title):
    print('\n%s\n%s' % (title, '-' * len(title)))


def check(name, got, want, tol, source):
    ok = abs(got - want) <= tol
    print('  %-26s %8.2f  vs %8.2f  %s  %s'
          % (name, got, want, 'ok ' if ok else 'FAIL', source))
    return ok


def board():
    """The board's own two numbers: how many do not agree."""
    rule('1. The board\'s own two numbers')
    theta = (CAMERA['passive']['dead'] - AMBIENT) / (LINK_V * SUPPLY_IDLE_A)
    bad = not check('board_to_ambient K/W', CFG['board_to_ambient'], theta,
                    0.1, 'SOURCE: passive state vs supply 50 mA')
    bad += not check('tau min', tau_minutes(), TAU_MIN, 0.5,
                     'SOURCE: the cooling curve, 11 samples')
    h = 1.0 / (CFG['board_to_ambient'] * DISC_AREA_M2)
    print('    %-24s %8.1f W/m2K  free convection + radiation is 8-12'
          % ('h it implies', h))
    return bad


def zones():
    """Each zone's spreading resistance: how many do not agree, and the nodes measured."""
    rule('2. Spreading resistance per zone')
    fits = [
        ('mcu', 15.0, MCU_W, 'SOURCE: passive +15.0 K / 0.666 W'),
        ('regulators', 8.0, REGULATORS_W, 'SOURCE: passive +8.0 K / 0.534 W'),
        ('afe', AFE_K, AFE_W, 'SOURCE: 2-1, +5.4 K / 0.13 W'),
    ]
    bad = 0
    for node, delta, watt, source in fits:
        bad += not check('%s K/W' % node, CFG['to_board'][node], delta / watt,
                         1.5, source)

    # The camera saw one bridge zone, so it constrains the three legs together
    # and not one of them.
    for group, delta, watt, source in (
            (thermal.DRIVERS, BRIDGE_K, BRIDGE_W, 'SOURCE: 4-1, half the switching'),
            (thermal.PHASES, BRIDGE_K, BRIDGE_W, 'ASSUMED: same zone as the drivers')):
        parallel = 1.0 / sum(1.0 / CFG['to_board'][n] for n in group)
        bad += not check('%s K/W, three in parallel' % group[0].split('_')[0],
                         parallel, delta / watt, 1.5, source)
    return bad, [f[0] for f in fits if 'SOURCE' in f[3]]


def coupling():
    """The NTC's coupling and its inverse, back to bulk: how many do not agree."""
    rule('3. The NTC coupling')
    print('  %-26s %8.2f K  SOURCE: passive, no driver was warming'
          % ('offset', NTC_OFFSET))
    print('  %-26s %8.3f    SOURCE: switching, against the node\'s %.1f K'
          % ('sees_drivers', NTC_SEES_DRIVERS, DRIVER_RISE_SWITCHING))
    bad = 0
    for tag, rise in (('passive', 0.0), ('switching', DRIVER_RISE_SWITCHING)):
        bad += not check('ntc %s' % tag,
                         expected_ntc(CAMERA[tag]['dead'], rise),
                         CAMERA[tag]['ntc'], NTC_OFF_K,
                         'the model\'s ntc against the camera\'s')

    rule('4. Compensation back to bulk')
    for tag, rise in (('passive', 0.0), ('switching', DRIVER_RISE_SWITCHING)):
        bad += not check('bulk from ntc, %s' % tag,
                         board_from_ntc(CAMERA[tag]['ntc'], rise),
                         CAMERA[tag]['dead'], NTC_OFF_K,
                         'the inverse of the line above')
    return bad


def unmeasured(fitted):
    """What has no measurement behind it: the nodes past `fitted`, and the rest."""
    rule('6. What has no measurement behind it')
    for node in NODES:
        if node not in fitted:
            print('  %-26s %8s    ASSUMED - no measurement' % (node, '-'))
    for name, why in (
            ('every capacity but board', 'parts settle in seconds, below what'
                                         ' this rig resolves'),
            ('hotswap K/W', 'it ran unloaded through the whole campaign')):
        print('  %-26s %8s    ASSUMED - %s' % (name, '-', why))


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    bad = board()
    more, fitted = zones()
    bad += more + coupling()

    rule('5. How far a run gets')
    for mins in RUNS_MIN:
        print('  %-26s %7.0f %%   tau = %.1f min'
              % ('%d min' % mins, 100 * settled_fraction(mins), tau_minutes()))
    unmeasured(fitted)

    rule('7. The board as a picture, switching state')
    s = CAMERA['switching']
    seen = dict((n, s['bridge']) for n in thermal.DRIVERS + thermal.PHASES)
    seen.update({'regulators': s['regulators'], 'afe': s['afe'],
                 'mcu': s['mcu']})
    print(render(seen, board_c=s['dead']))
    print('  zones drawn: %s' % ', '.join(sorted(LAYOUT)))

    print('\n%s' % ('every checked parameter traces to a measurement'
                    if not bad else '%d parameter(s) do not agree' % bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
