"""Derate ramp, lookahead hold, joule soak and undriven-node mask checks for test_thermal_core."""
from tools.cores.thermal import (
    AMBIENT, BOARD_LIMIT_C, LIMIT_C, LOOKAHEAD_S, THROTTLE_AT, Model, power,
)


def wanted(spent, throttle_at=THROTTLE_AT):
    """The derate the ramp's own definition gives for a spend."""
    if spent <= throttle_at:
        return 1.0
    over = (spent - throttle_at) / (1.0 - throttle_at)
    return 0.0 if over >= 1.0 else 1.0 - over


def test_the_derate_is_a_ramp(report, lib):
    """One below the throttle point, zero at the ceiling, linear between."""
    model = Model(lib)
    span = LIMIT_C - AMBIENT
    worst = 0.0
    for celsius in range(int(AMBIENT), int(LIMIT_C) + 6):
        model.place('phase_u', float(celsius))
        got = model.budget()
        worst = max(worst, abs(got['derate'] - wanted(got['worst'])))
    report.check('the derate follows its own definition across the band',
                 worst < 0.01, 'worst %.4f off' % worst)

    model.place('phase_u', AMBIENT)
    report.check('at ambient the clamp is untouched',
                 model.budget()['derate'] == 1.0)

    model.place('phase_u', AMBIENT + THROTTLE_AT * span - 1.0)
    report.check('and still untouched just below the throttle point',
                 model.budget()['derate'] == 1.0,
                 '%.1f C' % model.at('phase_u'))

    model.place('phase_u', LIMIT_C)
    at_limit = model.budget()
    report.check('zero at the ceiling', at_limit['derate'] == 0.0,
                 '%.3f' % at_limit['derate'])

    model.place('phase_u', LIMIT_C + 40.0)
    over = model.budget()
    report.check('and zero past it, not negative - a clamp is a multiplier',
                 over['derate'] == 0.0, '%.3f' % over['derate'])
    report.check('the board acts once it is over: tripped', over['tripped'])


def test_derating_is_not_tripping(report, lib):
    """Inside the band the stage is still driving."""
    model = Model(lib)
    span = LIMIT_C - AMBIENT
    model.place('phase_u', AMBIENT + 0.92 * span)
    got = model.budget()
    report.check('mid-band it is throttling', got['throttling'],
                 '%.1f C, %.0f %% spent' % (model.at('phase_u'),
                                            100.0 * got['worst']))
    report.check('and NOT tripped - the stage is still driving',
                 not got['tripped'])
    report.check('at a clamp between the two, neither one nor zero',
                 0.0 < got['derate'] < 1.0, '%.3f' % got['derate'])


def test_the_lookahead_catches_a_ramp(report, lib):
    """The throttle acts on time left, not on a projected temperature."""
    watt = {'phase_u': 35.0}
    first = {}
    for name, ahead in (('now', 0.0), ('soon', LOOKAHEAD_S)):
        model = Model(lib)
        for step in range(4000):
            model.step(watt, 0.02)
            got = model.budget(watt, lookahead_s=ahead)
            if got['derate'] < 0.999:
                first[name] = (step * 0.02, model.at('phase_u'), got['worst'])
                break

    report.check('both eventually back off - a node heading there must',
                 'now' in first and 'soon' in first, str(first))
    if len(first) == 2:
        report.check('the time rule backs off EARLIER than the present does',
                     first['soon'][0] < first['now'][0],
                     '%.2f s ahead against %.2f s' % (first['soon'][0],
                                                      first['now'][0]))
        report.check('and does it with the node still cooler',
                     first['soon'][1] < first['now'][1],
                     '%.1f C against %.1f C' % (first['soon'][1],
                                                first['now'][1]))
        report.check('the present-only one waits for the throttle point '
                     'itself, which is what arrives too late',
                     first['now'][2] >= THROTTLE_AT - 0.01,
                     '%.3f spent' % first['now'][2])

    cold = Model(lib)
    for watts in (8.0, 35.0):
        got = cold.budget({'phase_u': watts}, lookahead_s=LOOKAHEAD_S)
        report.check('%.0f W from ambient leaves the clamp open - the burst '
                     'is shaped, not forbidden' % watts,
                     got['derate'] == 1.0,
                     'clamp %.2f, %.0f %% spent' % (got['derate'],
                                                    100.0 * got['worst']))

    # Up to what the node can hold for the reaction window, and no further.
    fault = cold.budget({'phase_u': 300.0}, lookahead_s=LOOKAHEAD_S)
    report.check('a power past what the node can hold for the window is '
                 'throttled from cold, and that is the rule, not a hole in it',
                 0.0 < fault['derate'] < 1.0 and fault['throttling'] and not fault['tripped'],
                 'clamp %.2f at ambient' % fault['derate'])

    at = {}
    for window in (0.5, 1.0, 2.0, 4.0):
        model = Model(lib)
        for step in range(4000):
            model.step(watt, 0.02)
            if model.budget(watt, lookahead_s=window)['derate'] < 0.999:
                at[window] = model.at('phase_u')
                break
    order = [at[w] for w in sorted(at)]
    report.check('a longer window backs off earlier, and never refuses to '
                 'start',
                 len(at) == 4 and order == sorted(order, reverse=True),
                 ', '.join('%.1f s: %.0f C' % (w, at[w])
                           for w in sorted(at)))

    # One definition: the throttle acts on the hold, and `millis_to_limit`
    # reports the hold.
    model = Model(lib)
    model.place('phase_u', 100.0)
    got = model.budget(watt, lookahead_s=LOOKAHEAD_S)
    hold = got['millis'] / 1000.0
    report.check('the derate follows the same hold the board reports',
                 abs(got['derate'] - wanted(1.0 - hold / LOOKAHEAD_S)) < 0.01,
                 'clamp %.3f at %.3f s of hold' % (got['derate'], hold))

    # Zero disables it, bit for bit: a record without the field reads back as
    # zero and gets the pre-lookahead envelope.
    model = Model(lib)
    # 114 C: lower, the node holds 35 W for longer than the ramp's 0.2 s,
    # outside the window, and both rules answer an untouched 1.0.
    model.place('phase_u', 114.0)
    report.check('a cooling node has no hold to run out of',
                 model.budget(lookahead_s=LOOKAHEAD_S)['derate'] == 1.0)
    hot = model.budget(watt, lookahead_s=LOOKAHEAD_S)['derate']
    flat = model.budget(watt, lookahead_s=0.0)['derate']
    report.check('and with power on it, the window is what differs',
                 hot < flat, 'window %.3f against present-only %.3f'
                 % (hot, flat))


def test_the_step_must_land_inside_the_ramp(report, lib):
    """A throttle band is only there if something looks inside it."""
    # The real load, every node live.
    watt = power(lib, phase_amps=(100.0, 0.0, 0.0), duty=(0.5, 0.0, 0.0),
                 link_volts=48.0, switching=True)
    first = {}
    for dt in (0.1, 0.5, 1.0, 2.0):
        model = Model(lib)
        gone, acted = 0.0, None
        while gone < 2.0 - 1e-9:
            model.step(watt, dt)
            gone += dt
            got = model.budget(watt, lookahead_s=LOOKAHEAD_S)
            if acted is None and got['derate'] < 0.999:
                acted = (got['worst'], got['derate'], model.at('driver_u'))
        first[dt] = acted

    report.check('at the step the firmware takes, the throttle sees the '
                 'band while the worst node is still under its ceiling',
                 first[0.1] is not None and first[0.1][0] < 1.0,
                 '%.0f %% spent, clamp %.2f, driver %.0f C'
                 % (100.0 * first[0.1][0], first[0.1][1], first[0.1][2]))
    report.check('and the clamp is still near open when it first acts - a '
                 'ramp, not a cliff',
                 first[0.1][1] > 0.5, '%.2f' % first[0.1][1])

    # The counter-example: at a step longer than the ramp the first evaluation
    # is already past the ceiling with the clamp shut, and only the trip is
    # left.
    report.check('a step ten times longer steps over the band entirely',
                 first[1.0] is not None and first[1.0][0] >= 1.0
                 and first[1.0][1] == 0.0,
                 '%.0f %% spent, clamp %.2f, driver %.0f C'
                 % (100.0 * first[1.0][0], first[1.0][1], first[1.0][2]))
    report.check('and the longest step the core will take is worse still',
                 first[2.0][2] > first[1.0][2],
                 'driver %.0f C against %.0f C' % (first[2.0][2],
                                                   first[1.0][2]))


def test_the_soak_is_joules(report, lib):
    """Capacity times the rise still available, per node."""
    model = Model(lib)
    model.place('phase_u', 45.0)
    model.place('board', 30.0)
    got = model.budget()

    for name, celsius, limit in (('phase_u', 45.0, LIMIT_C),
                                 ('board', 30.0, BOARD_LIMIT_C)):
        want = model.capacity(name) * (limit - celsius)
        report.check('%s soak is capacity times the rise left' % name,
                     abs(got['soak_j'][name] - want) < 0.01,
                     '%.2f J against %.2f' % (got['soak_j'][name], want))

    # A node past its ceiling has no budget, not a debt: the trip says it is
    # over, and a negative joule count would divide into a negative burst
    # length.
    model.place('phase_u', LIMIT_C + 20.0)
    report.check('past the ceiling the soak is zero, never negative',
                 model.budget()['soak_j']['phase_u'] == 0.0)

    # Joules, so a burst length at any power, not only the present one.
    model.place('phase_u', 45.0)
    joules = model.budget()['soak_j']['phase_u']
    report.check('and it divides into a burst length at any power',
                 abs(joules / 35.0
                     - model.capacity('phase_u') * 80.0 / 35.0) < 0.01,
                 '%.2f s at 35 W' % (joules / 35.0))


def test_the_worst_node_is_the_one_acted_on(report, lib):
    """A stage is as close to its ceiling as its closest part."""
    model = Model(lib)
    model.place('phase_u', 100.0)
    model.place('board', 95.0)
    got = model.budget()
    report.check('the board at 95 of 105 beats a phase at 100 of 125',
                 got['worst_node'] == 'board',
                 '%s, %.0f %% against phase_u %.0f %%'
                 % (got['worst_node'], 100.0 * got['used']['board'],
                    100.0 * got['used']['phase_u']))
    report.check('the hottest node and the closest node are different here '
                 '- a temperature cannot say how close without its limit',
                 model.at('phase_u') > model.at('board'))


def test_a_throttle_weighs_only_what_a_clamp_can_cool(report, lib):
    """The housekeeping nodes are judged and not throttled on."""
    # 116 C is inside the 90 % band (114.5 C on this record); 110 C sits under
    # the point.
    model = Model(lib)
    model.place('regulators', 116.0)
    model.place('phase_u', 60.0)
    got = model.budget()
    report.check('a regulator at 116 of 125 does not become the worst node',
                 got['worst_node'] == 'phase_u',
                 '%s at %.0f %%, regulators at %.0f %%'
                 % (got['worst_node'], 100.0 * got['worst'],
                    100.0 * got['used']['regulators']))
    report.check('and it is still reported, at its own ceiling',
                 abs(got['used']['regulators']
                     - (116.0 - AMBIENT) / (LIMIT_C - AMBIENT)) < 0.01,
                 '%.3f' % got['used']['regulators'])
    report.check('so the clamp stays open on a board doing no work',
                 got['derate'] == 1.0, '%.2f' % got['derate'])

    # The mask is the record's, not the core's: hand it the other answer and
    # the same board derates.
    same = model.budget(undriven=())
    report.check('told every node is driven, the same board picks the '
                 'regulator back up', same['worst_node'] == 'regulators',
                 same['worst_node'])
    report.check('and derates on it', same['derate'] < 1.0,
                 '%.2f' % same['derate'])

    model.place('regulators', LIMIT_C + 5.0)
    hot = model.budget()
    report.check('a masked node at its ceiling still trips', hot['tripped'],
                 'worst %s at %.0f %%'
                 % (hot['worst_node'], 100.0 * hot['worst']))
    report.check('though it is not what the throttle is looking at',
                 hot['worst_node'] == 'phase_u', hot['worst_node'])
