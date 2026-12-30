"""What a craft's figures have to spend: the 700's governor, the budget walked, its card's catches.

    import budget_kit; budget_kit.the_governor_asks_what_its_pack_carries(report)
"""
import itertools
import math

#: What of a pack's charge the governor is asked at, shares; what of the pull a walk of the budget has there, and how long each of those lasts, s.
CHARGES, SHARES, LASTS_S = [k / 20.0 for k in range(21)], (1.0, 0.93, 0.7, 0.5, 0.2, 0.7, 0.92, 1.0), 3.0
PASS_S = 0.02


def the_governor_asks_what_its_pack_carries(report):
    """`heli700.governed`: at every charge the pack still gives the drive the whole clamp at the speed its head is asked, sagged by that; no blade is turned past
    what it is sold for; and what the drive `holds` grows with its amps and with its charge."""
    from machine.aircraft import flightpack, heli700, pull
    from machine.aircraft.heli700 import airframe
    from machine.body import mechatronics
    rotor, left = heli700.ROTOR, []
    for charge in CHARGES:
        w = heli700.governed(charge)
        bus = flightpack.sagged(flightpack.open_volts(charge, heli700.PACK), pull.watts(w, heli700.CLAMP_A, heli700.CLAMP_A, rotor), heli700.PACK)
        left.append(pull.room(w, bus, rotor) - heli700.CLAMP_A)
    report.check('the whole clamp is there at the speed asked, whatever the charge', min(left) > -0.1, '%.2f A over at the least' % min(left))
    lib, he = mechatronics.library()['propellers'], mechatronics.crafts()['heli700']
    head = airframe.BOOSTED_RAD_S / airframe.MAIN_GEAR * 60.0 / math.tau
    report.check("its boost turns no blade past what it is sold for", head < lib[he['main_rotor']]['most_rpm'] and head * float(he['tail_belt']) < lib[he['tail_rotor']]['most_rpm'],
                 '%.0f and %.0f rpm' % (head, head * float(he['tail_belt'])))
    amps = [heli700.holds(a, 1.0) for a in range(20, 91, 5)]
    charge = [heli700.holds(heli700.CLAMP_A, c) for c in CHARGES]
    report.check('more amps hold more, a fuller pack no less', all(b > a for a, b in zip(amps, amps[1:])) and all(b >= a - 1e-9 for a, b in zip(charge, charge[1:])),
                 '%.1f m/s2 on 20 A, %.1f on 90; %.1f on an empty pack' % (amps[0], amps[-1], charge[0]))


def the_budget_is_walked(report):
    """`budget.weighed` through every share in turn, on a figure and off one, held and not: more air under it the shorter it is, at its own pace and never past its
    most; broken off under SHORT and nowhere else; no figure begun without READY of its pull; stood without it too long, brought down."""
    from machine.aircraft import budget
    faults = []
    for figure, held in itertools.product((True, False), (True, False)):
        stands, holds = budget.Stands(), ['held'] * held
        for share in SHARES + (0.2,) * 6:
            for _ in range(round(LASTS_S / PASS_S)):
                was, (stands, told) = stands, budget.weighed(stands, share, figure, holds, 12.0, PASS_S)
                went = (stands.up - was.up) / PASS_S
                faults += [word for word, wrong in (
                    ('higher than its most, or under the floor', not 0.0 <= stands.up <= 12.0 * budget.FROM + 1e-9),
                    ('faster than it goes there', not -budget.DOWN_M_S - 1e-6 <= went <= budget.UP_M_S + 1e-6),
                    ('up, and no figure', stands.up > was.up and not figure),
                    ('broken off with its pull, or not without', ('short' in told) != (figure and share < budget.SHORT)),
                    ('its next begun without its pull', 'held' in told and figure and share < budget.READY),
                    ('held back that is no figure', held and not figure and 'held' not in told),
                    ('brought down too soon, or never', ('spent' in told) != (stands.waited > budget.PATIENCE_S))) if wrong]
            if share == 1.0 and figure and _settled(stands, budget):
                faults.append('its whole pull back, and still higher')
        faults += ['stood without its pull for good'] if figure and held and stands.waited <= budget.PATIENCE_S else []
    report.check('every pass of the budget stands', not faults, '; '.join(sorted(set(faults))))
    row = {'height': 0.4, 'skim': 2.0}
    report.check('raised, a row is higher and its tips are off the ground; let fall or out of reach it is its own',
                 budget.raised(row, 0.0) == row and budget.raised(row, 2.0) == {'height': 2.4, 'skim': 0.0}
                 and [budget.raised({'height': h}, 2.0)['height'] for h in (-0.5, -0.02, 1000.0)] == [-0.5, -0.02, 1000.0])


def _settled(stands, budget):
    """Whether it is higher still than its way down in LASTS_S leaves it from its most."""
    return stands.up > max(0.0, 12.0 * budget.FROM - budget.DOWN_M_S * LASTS_S)


def a_figure_broken_off_is_caught(report):
    """`aerobatics.laid`: from every row of the 700's show a figure broken off goes to the next that stands held the right way up in the air, in its own flight, never
    back and never to its pad; `fly` takes it there on `short`, and on nothing else."""
    from machine.aircraft import aerobatics
    from terminal.views.heli700 import flight
    card, plan = flight.CARD, aerobatics.laid(flight.CARD)
    wrong = [card[k][0] for k, to in enumerate(plan['caught']) if to >= 0 and not (
        to > k and 'held' in card[to][4] and card[to][1].get('nose', 1.0) >= 0.0 and card[to][1]['height'] > aerobatics.STOP['height']
        and not any('fit' in row[4].split() for row in card[k:to + 1]))]
    figures = [k for k, row in enumerate(card) if row[0] in ('tic-toc run', 'hurricane', 'smack', 'piro-flips', 'tic-toc', 'double-roll', 'funnel')]
    report.check('a figure broken off is caught the right way up, ahead in its own flight', not wrong and all(plan['caught'][k] >= 0 for k in figures), wrong)
    route = aerobatics.begun({'card': card, 'plan': plan}, figures[-1], 0.0)
    route['seen'] = {'at': (0.0, 1.0, 0.0), 'heading': 0.0, 'dt': PASS_S}
    on = aerobatics.fly(dict(route), PASS_S, ('fit',))[0]
    off = aerobatics.fly(route, PASS_S, ('fit', 'short'))[0]
    report.check('it goes there as it is short, and on nothing else', on == card[figures[-1]][0] and off == card[plan['caught'][figures[-1]]][0], (on, off))


def _flown(card, seconds, seed, heat=None):
    """The 700 on `card` on its page's board for `seconds` in the air `seed`, its winding heated by `heat` ohm where told: {what of the flight is held}."""
    from machine.aircraft import budget, heli700, pull, senses, weather
    from terminal.views.heli700 import flight
    from terminal.views.quad import flying
    was, flight.CARD = flight.CARD, card
    out, stage = {'begun': [], 'tight': [], 'trips': 0, 'emf': 0.0, 'broken': 0, 'landed': 0, 'up': 0.0}, None
    f = flying.Flight(heli700, flight, len(flight.ROTORS))
    try:
        f.flight.update(air=weather.air(seed), eyes=senses.eyes(seed))
        r = f.rotors[0]
        if heat is not None:
            r['rig'].board.thermal.wound_of = lambda: heat
        while f.t < seconds and f.flight['wreck'] is None:
            f.step()
            now, cells = f.flight['stage'], f.flight['cells']
            if now != stage and now == 'spool':
                out['begun'].append(cells['left'])
                out['tight'].append(max((r['budget'].get('used') or {'none': 0.0}).values()))
            out['landed'] += now != stage and now == 'land'
            out['broken'] += now != stage and f.flight['share'] < budget.SHORT and now in ('catch', 'home', 'hover')
            out['trips'] += r['fault'] is not None
            out['emf'] = max(out['emf'], r['rotor'].pairs * r['w'] * r['rotor'].lam / (pull.V_FRAC * cells['volts'] / math.sqrt(3.0)))
            out['up'], stage = max(out['up'], f.flight['stands'].up), now
        out['struck'] = f.flight['wreck']
    finally:
        f.close()
        flight.CARD = was
    return out


def its_rounds_are_begun_on_fresh_packs(report):
    """Two rounds of its laps on its page's board: each begun on a fresh pack and a board that has cooled while that was changed; its motor never near its pack's volts."""
    from machine.aircraft import heli700
    from terminal.views.helicopter import flight
    got = _flown(heli700.COURSE_CARD, 95.0, 1)
    report.check('two rounds, each on a fresh pack, nothing struck', got['struck'] is None and len(got['begun']) >= 2 and min(got['begun']) >= flight.FRESH - 0.01,
                 'begun on %s, struck %s' % (', '.join('%.2f' % left for left in got['begun']), got['struck']))
    report.check('its board is cool as the second is begun', max(got['tight'][1:]) < 0.75, '%.2f of its span' % max(got['tight'][1:]))
    report.check('its back-EMF stays inside what its pack leaves it, and its drive never trips', got['emf'] < 0.96 and not got['trips'], '%.3f at the most' % got['emf'])


def throttled_it_flies_on(report):
    """The show with its winding heated thirteen times what it is, so that its board holds it back to a third: figures are broken off, more air had under it, and it
    lands on its own skids."""
    from machine.aircraft import heli700
    from terminal.views.heli700 import flight
    got = _flown(flight.CARD[:len(flight.CARD) - len(heli700.COURSE_CARD)], 150.0, 3, heat=0.08)
    report.check('throttled to a third it flies its show to its landing, nothing struck', got['struck'] is None and got['landed'] >= 1, got['struck'])
    report.check('it breaks figures off and has more air under it', got['broken'] >= 1 and got['up'] > 2.0, '%d broken off, %.1f m higher at the most' % (got['broken'], got['up']))
