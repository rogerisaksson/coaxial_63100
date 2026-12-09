"""Conduction split, mean-square current, thermistor mass and burst-capacity checks."""
from tools.cores.thermal import (
    AMBIENT, LIMIT_C, LOOKAHEAD_S, NODES, Model, losses, power,
)

#: How far the thermistor's element sits toward the leg node, as
#: `thermal_defaults` sets it. Named here rather than read back, because a
#: test that asked the code for its own expectation would agree with a
#: typo - and it is `electronics/`'s pick and place that says what it
#: should be, which `test_sensorless.py` checks against the file.
NTC_SEES_LEG = 0.56

#: K/W from a leg's switches into the laminate under them, as
#: `thermal_defaults` sets it. Named for the same reason as the fraction
#: above; the patch's own 15 K/W to the rest of the board is what makes
#: the leg's 27 - the record's 28 - and it is the graph's, not this
#: number's.
DRIVER_TO_PATCH = 12.0

#: Silva 2022 (Appl. Sci. 12, 12555), Eq. 12-14: a lumped element's
#: effective transient capacity is `gamma C`, gamma = 1/3 less a negative
#: term per contact with a better conductor, because heat crosses a
#: distributed body in one direction.
GAMMA = 1.0 / 3.0


def test_the_conduction_is_split_where_it_is_made(report, lib):
    """The FET's watts on the driver node, the shunt's on the phase node."""
    loss = losses(lib)
    amps = 50.0
    got = power(lib, phase_amps=(amps, 0.0, 0.0), switching=False)
    conduction = amps * amps

    report.check('the shunt heats the phase node',
                 abs(got['phase_u'] - conduction * loss['r_shunt']) < 0.05,
                 '%.2f W against %.2f' % (got['phase_u'],
                                          conduction * loss['r_shunt']))
    report.check('and the FET heats the driver node beside it',
                 abs(got['driver_u'] - conduction * loss['rds_on']) < 0.05,
                 '%.2f W against %.2f' % (got['driver_u'],
                                          conduction * loss['rds_on']))
    report.check('the split is the resistances and nothing else',
                 abs(got['driver_u'] / got['phase_u']
                     - loss['rds_on'] / loss['r_shunt']) < 0.01,
                 '%.3f against %.3f' % (got['driver_u'] / got['phase_u'],
                                        loss['rds_on'] / loss['r_shunt']))

    # The FET's resistance climbs with its own node.
    hot = power(lib, phase_amps=(amps, 0.0, 0.0), switching=False,
                phase_c=(100.0, 25.0, 25.0))
    want = 1.0 + loss['rds_alpha'] * 75.0 + loss['rds_beta'] * 75.0 ** 2
    report.check('the FET share follows the node it heats, by the '
                 'datasheet\'s curve',
                 abs(hot['driver_u'] / got['driver_u'] - want) < 0.01,
                 '%.3f against %.3f' % (hot['driver_u'] / got['driver_u'],
                                        want))
    report.check('and the shunt does not - it is a resistor, not silicon',
                 abs(hot['phase_u'] - got['phase_u']) < 0.01,
                 '%.3f W against %.3f' % (hot['phase_u'], got['phase_u']))


def test_conduction_is_a_mean_square_not_a_sample(report, lib):
    """One instant squared is the loss only if that instant was the rms."""
    peak = 100.0
    rms_sq = peak * peak / 2.0

    # The two instants a sampler can land on, and what each says the loss is
    # when it is squared on its own.
    at_peak = power(lib, phase_amps=(peak, 0.0, 0.0), switching=False)
    at_zero = power(lib, phase_amps=(0.0, 0.0, 0.0), switching=False)
    report.check('a sample at the peak claims twice the conduction',
                 abs(at_peak['phase_u'] / (rms_sq * losses(lib)['r_shunt'])
                     - 2.0) < 0.01,
                 '%.2f W against a true %.2f'
                 % (at_peak['phase_u'], rms_sq * losses(lib)['r_shunt']))
    report.check('and a sample at the zero crossing claims none at all',
                 at_zero['phase_u'] == 0.0, '%.3f W' % at_zero['phase_u'])

    # The mean square says the same thing wherever the sample fell.
    true_w = rms_sq * losses(lib)['r_shunt']
    for name, sample in (('at the peak', peak), ('at the crossing', 0.0)):
        got = power(lib, phase_amps=(sample, 0.0, 0.0), switching=False,
                    phase_sq=(rms_sq, 0.0, 0.0))
        report.check('with a mean square the conduction is the same %s'
                     % name,
                     abs(got['phase_u'] - true_w) < 0.01,
                     '%.3f W against %.3f' % (got['phase_u'], true_w))

    one_leg = power(lib, phase_amps=(0.0, 0.0, 0.0), switching=False,
                    phase_sq=(rms_sq, rms_sq, 0.0))
    report.check('an idle leg stays cold while two carry current',
                 one_leg['phase_w'] == 0.0 and one_leg['phase_u'] > 0.0,
                 'U %.2f W, W %.3f W' % (one_leg['phase_u'],
                                         one_leg['phase_w']))

    # Without a mean square the sample is squared, bit for bit: a caller with
    # only a sample (the harness, a host, a board whose sampler is not armed)
    # gets that rather than zero.
    report.check('no mean square means the sample is squared, as before',
                 power(lib, phase_amps=(peak, 0.0, 0.0), switching=False,
                       phase_sq=(0.0, 0.0, 0.0))['phase_u']
                 == at_peak['phase_u'])
    report.check('and a negative one is not measured either',
                 power(lib, phase_amps=(peak, 0.0, 0.0), switching=False,
                       phase_sq=(-1.0, 0.0, 0.0))['phase_u']
                 == at_peak['phase_u'])

    # The link estimate keeps the signed sample: a mean square has none.
    fwd = power(lib, phase_amps=(50.0, 0.0, 0.0), duty=(1.0, 0.0, 0.0),
                switching=False, phase_sq=(rms_sq, 0.0, 0.0))
    back = power(lib, phase_amps=(-50.0, 0.0, 0.0), duty=(1.0, 0.0, 0.0),
                 switching=False, phase_sq=(rms_sq, 0.0, 0.0))
    report.check('the conduction does not care which way the current went',
                 abs(fwd['phase_u'] - back['phase_u']) < 1e-6,
                 '%.3f against %.3f' % (fwd['phase_u'], back['phase_u']))
    report.check('and the hot swap still sees the same link current either '
                 'way, because it squares it too',
                 abs(fwd['hotswap'] - back['hotswap']) < 1e-6
                 and fwd['hotswap'] > 0.0,
                 '%.3f W against %.3f' % (fwd['hotswap'], back['hotswap']))


def test_the_thermistor_has_mass(report, lib):
    """A sensor a centimetre from the silicon cannot slew like silicon."""
    peak = 100.0
    watt = power(lib, phase_amps=(peak, -peak / 2, -peak / 2),
                 duty=(0.5, 0.5, 0.5), link_volts=48.0, switching=True)
    model = Model(lib)
    start = model.ntc()
    fastest, was = 0.0, start
    for _ in range(10):
        model.step(watt, 0.1)
        fastest = max(fastest, (model.ntc() - was) / 0.1)
        was = model.ntc()
    rose = model.ntc() - start
    report.check('a hard burst does not move the reading 60 K in a second',
                 rose < 60.0, '%.1f K in the first second' % rose)
    report.check('and the fastest it climbs is bounded by the copper, not '
                 'by the silicon it is watching',
                 fastest < 60.0, '%.1f K/s at its steepest' % fastest)

    # Substantially slower than the SOA acts.
    leg_rose = model.at('driver_v') - AMBIENT
    report.check('the reading trails the silicon it sits beside by a wide '
                 'margin over the same second',
                 leg_rose > 20.0 * rose,
                 'leg +%.1f K, reading +%.1f K' % (leg_rose, rose))

    # The node it watches is free to slew; only the reading is not.
    report.check('the driver node itself is not slowed by it',
                 model.at('driver_u') - AMBIENT > rose,
                 'driver +%.1f K against the reading +%.1f K'
                 % (model.at('driver_u') - AMBIENT, rose))

    for _ in range(20000):
        model.step(watt, 1.0)
    # The element's own steady state: a weighted average of the two nodes it
    # is tied to, with no additive offset.
    board = model.at('board')
    leg = model.at('patch_v')
    target = board + NTC_SEES_LEG * (leg - board)
    report.check('given time it lands on the weighted average of the two '
                 'patches it is tied to',
                 abs(model.ntc() - target) < 0.1,
                 '%.2f C against %.2f' % (model.ntc(), target))
    report.check('and it is between them, which no weight can break',
                 board - 1e-6 <= model.ntc() <= leg + 1e-6,
                 'board %.1f, ntc %.1f, leg %.1f'
                 % (board, model.ntc(), leg))


def test_the_reading_keeps_its_pairs_pace(report, lib):
    """The element has no constant of its own worth the name: two dry runs'
    cooldowns had it at the laminate's pace (bench)."""
    model = Model(lib)
    hot, cold = 120.0, 40.0
    target = cold + NTC_SEES_LEG * (hot - cold)
    for _ in range(100):
        model.place('patch_v', hot)
        model.place('board', cold)
        model.step({}, 0.05)
    report.check('five seconds beside a held pair and the reading is their '
                 'weighted average',
                 abs(model.ntc() - target) < 0.02 * (hot - cold),
                 '%.1f C against %.1f' % (model.ntc(), target))


def test_the_thermistor_never_reads_above_its_source(report, lib):
    """The reading stays between the leg and the board - on the way down
    too.
    """
    dt = 0.05
    for amps, read_over in ((25.0, 5.96), (60.0, 28.8)):
        watt = power(lib, phase_amps=(0.0, amps, 0.0), duty=(0.0, 0.5, 0.0),
                     link_volts=48.0, switching=True)
        model = Model(lib)
        worst = -1e9
        for _ in range(int(120.0 / dt)):
            model.step(watt, dt)
            leg, board = model.at('patch_v'), model.at('board')
            ntc = model.ntc()
            worst = max(worst, ntc - max(leg, board))
        for _ in range(int(120.0 / dt)):
            model.step({}, dt)
            leg, board = model.at('patch_v'), model.at('board')
            ntc = model.ntc()
            worst = max(worst, ntc - max(leg, board), min(leg, board) - ntc)
        report.check('%.0f A for two minutes then off: the reading never '
                     'leaves the pair it sits between (it read %.1f K over '
                     'the leg)' % (amps, read_over),
                     worst <= 1e-3, '%+.3f K outside' % worst)


def test_the_burst_budget_rests_on_an_unmeasured_capacity(report, lib):
    """What the leg capacity is worth, since nobody measured it."""
    watt = power(lib, phase_amps=(100.0, 0.0, 0.0), duty=(0.5, 0.0, 0.0),
                 link_volts=48.0, switching=True)
    seen = {}
    for name, scale in (('on record', 1.0), ('at gamma', GAMMA)):
        model = Model(lib)
        base = model.capacity('driver_u')
        report.check('the capacity moves when a bench moves it (%s)' % name,
                     model.set_node('driver_u', DRIVER_TO_PATCH, base * scale),
                     '%.4f J/K' % (base * scale))
        got = model.budget(watt, lookahead_s=LOOKAHEAD_S)
        # Seconds from ambient to the ceiling at this power, which is what a
        # burst is spending.
        seen[name] = (got['soak_j']['driver_u'],
                      got['soak_j']['driver_u'] / watt['driver_u'])

    report.check('the soak scales with it exactly - it IS the capacity '
                 'times the rise left',
                 abs(seen['at gamma'][0] / seen['on record'][0] - GAMMA)
                 < 1e-3,
                 '%.2f J against %.2f J' % (seen['at gamma'][0],
                                            seen['on record'][0]))
    report.check('and so does the burst, one for one',
                 abs(seen['at gamma'][1] / seen['on record'][1] - GAMMA)
                 < 1e-3,
                 '%.2f s against %.2f s at 100 A'
                 % (seen['at gamma'][1], seen['on record'][1]))

    # The band, as a number a bench can act on.
    report.check('so the 100 A burst budget is a band, not a figure',
                 seen['at gamma'][1] < seen['on record'][1],
                 'between %.2f s and %.2f s on the driver node'
                 % (seen['at gamma'][1], seen['on record'][1]))

    first = {}
    for name, scale in (('on record', 1.0), ('at gamma', GAMMA)):
        model = Model(lib)
        model.set_node('driver_u', DRIVER_TO_PATCH,
                       model.capacity('driver_u') * scale)
        for step in range(4000):
            model.step(watt, 0.02)
            if model.budget(watt, lookahead_s=LOOKAHEAD_S)['derate'] < 0.999:
                first[name] = step * 0.02
                break
    report.check('the throttle acts sooner on a lighter node, by the same '
                 'factor the capacity moved',
                 'at gamma' in first and first['at gamma'] < first['on record'],
                 '%.2f s against %.2f s' % (first.get('at gamma', -1),
                                            first.get('on record', -1)))


def test_it_refuses_nothing_and_returns_no_codes(report, lib):
    """No limit set is not an error, it is a node nobody constrained."""
    model = Model(lib)
    model.place('phase_u', 90.0)
    none = model.budget(limits=[0.0] * len(NODES))
    report.check('with no ceilings at all nothing is spent and nothing trips',
                 none['worst'] == 0.0 and not none['tripped'],
                 '%.3f spent' % none['worst'])
    report.check('and the clamp stays open',
                 none['derate'] == 1.0, '%.3f' % none['derate'])

    # A ceiling below ambient is the same case, and the one that would
    # otherwise divide by a negative span.
    model.place('phase_u', 90.0)
    below = model.budget(limits=[AMBIENT - 5.0] * len(NODES))
    report.check('a ceiling below ambient is skipped, not divided by',
                 below['worst'] == 0.0 and below['derate'] == 1.0,
                 '%.3f spent, clamp %.3f' % (below['worst'], below['derate']))

    # A throttle point of 1.0 leaves no band.
    model.place('phase_u', 120.0)
    edge = model.budget(throttle_at=1.0)
    report.check('a throttle point at the ceiling leaves no band to ramp in, '
                 'and the clamp stays open rather than dividing by zero',
                 edge['derate'] == 1.0, '%.3f' % edge['derate'])


def test_the_time_left_is_reported_or_not_claimed(report, lib):
    """Milliseconds while it is heading somewhere, -1 while it is not."""
    model = Model(lib)
    model.place('phase_u', 60.0)
    idle = model.budget()
    report.check('a node with no power on it claims no time',
                 idle['millis'] < 0.0, '%.0f ms' % idle['millis'])

    hot = model.budget({'phase_u': 35.0})
    report.check('and with 35 W on it, a time in milliseconds',
                 hot['millis'] > 0.0, '%.0f ms' % hot['millis'])
    report.check('which is the capacity over the net power, near enough',
                 abs(hot['millis'] / 1000.0
                     - model.capacity('phase_u') * (LIMIT_C - 60.0) / 35.0)
                 < 1.0,
                 '%.2f s' % (hot['millis'] / 1000.0))
