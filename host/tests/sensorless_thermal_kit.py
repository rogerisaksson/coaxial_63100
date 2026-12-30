"""Pick-and-place, convection regime, datasheet and winding-throttle checks for test_sensorless."""
import math


def pick_and_place():
    """Every placement in `electronics/`, by designator, as the exporter's
    (x, y) in millimetres - `(None, path)` when the file is not in the
    tree.
    """
    import csv
    import os

    here = os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))
    path = os.path.join(here, 'electronics', 'Coaxial 63100 Pick-Place.csv')
    if not os.path.exists(path):
        return None, path
    at = {}
    with open(path, encoding='latin-1') as handle:
        for line in handle:
            if not line.startswith('"'):
                continue
            row = next(csv.reader([line]))
            try:
                at[row[0]] = (float(row[4]), float(row[5]))
            except ValueError:
                continue
    return at, path


def test_the_map_places_its_parts_from_the_file(r):
    """The thermal picture's parts sit where the pick and place puts them."""
    from coaxial.draw import thermalmap

    at, path = pick_and_place()
    if at is None:
        r.check('the pick and place is in the tree', False, path)
        return

    off = [(ref, x, y) for ref, (x, y, _w, _h) in thermalmap.PLACED.items()
           if ref not in at or abs(at[ref][0] - x) > 0.01
           or abs(at[ref][1] - y) > 0.01]
    r.check('every part the map places is where the file puts it, '
            'to a hundredth of a millimetre', not off, str(off[:3]))

    xs = [p[0] for p in at.values()]
    ys = [p[1] for p in at.values()]
    mid = ((min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0)
    r.check('the centre is the placements\' midpoint to half a millimetre',
            abs(mid[0] - thermalmap.PNP_CENTRE[0]) < 0.5
            and abs(mid[1] - thermalmap.PNP_CENTRE[1]) < 0.5,
            '(%.2f, %.2f) against %s' % (mid + (thermalmap.PNP_CENTRE,)))
    u = (thermalmap.placed('Q1U')[0] + thermalmap.placed('Q2U')[0]) / 2.0
    w = (thermalmap.placed('Q1W')[0] + thermalmap.placed('Q2W')[0]) / 2.0
    r.check('and the U and W switch pairs sit either side of it, to half '
            'a millimetre', abs(u + w) < 1.0 and u < -20.0 < 20.0 < w,
            'U at %.2f, W at %.2f' % (u, w))

    # Each phase's frame takes that phase's shunts: the U shunts left of the V
    # shunts left of the W shunts, each pair within its leg's frame.
    frames = {label: thermalmap.frame(refs, margin)
              for label, refs, _where, margin in thermalmap.MARKS}
    shunts = {leg: [thermalmap.placed('R%s%d' % (leg, i)) for i in (1, 2)]
              for leg in 'UVW'}
    inside = all(abs(x - frames[leg][0]) <= frames[leg][2]
                 and abs(y - frames[leg][1]) <= frames[leg][3]
                 for leg in 'UVW' for x, y in shunts[leg])
    r.check('each phase\'s two shunts sit inside that phase\'s frame',
            inside and max(x for x, _ in shunts['U'])
            < min(x for x, _ in shunts['V'])
            and max(x for x, _ in shunts['V'])
            < min(x for x, _ in shunts['W']),
            str({leg: [round(x, 1) for x, _ in shunts[leg]]
                 for leg in 'UVW'}))

    for label, refs, where, margin in thermalmap.MARKS:
        lx, ly = thermalmap.label_at(thermalmap.frame(refs, margin), where)
        reach = math.hypot(lx, ly)
        r.check('%s is labelled on the board, clear of the rim and the bore'
                % label,
                thermalmap.BORE_MM + 2.0 < reach < thermalmap.OUTER_MM - 3.0,
                '(%.1f, %.1f), %.1f mm out' % (lx, ly, reach))


def test_the_placements_behind_the_thermal_model(r):
    """What `electronics/` places, and what the model claims about it."""
    from coaxial.model import thermal

    at, path = pick_and_place()
    if at is None:
        r.check('the pick and place is in the tree', False, path)
        return

    def away(ref):
        return math.hypot(at[ref][0] - at['NTC1'][0],
                          at[ref][1] - at['NTC1'][1])

    drivers = ('U1U', 'U1V', 'U1W')
    r.check('every part the thermal model names is placed',
            all(ref in at for ref in drivers + ('NTC1', 'Q1V', 'Q2V')),
            '%d placements' % len(at))

    near = min(drivers, key=away)
    second = sorted(away(ref) for ref in drivers)[1]
    r.check('the thermistor anchors the leg it is actually next to - '
            'THERMAL_NTC_NEIGHBOUR is driver_v',
            near == 'U1V' and second > 3.0 * away(near),
            '%s at %.1f mm, next at %.1f' % (near, away(near), second))

    # The fraction, from two-dimensional radial spreading in a plate: `f =
    # ln(R/r) / ln(R/a)`.
    xs = [p[0] for p in at.values()]
    ys = [p[1] for p in at.values()]
    reach = min(max(xs) - min(xs), max(ys) - min(ys)) / 2.0
    source = 1.5

    def share(ref):
        return math.log(reach / away(ref)) / math.log(reach / source)

    # At 100 A the two FETs make 18.4 W of the leg node's 18.6, so the fraction
    # is theirs, not the driver IC's.
    weighted = (0.2 * share('U1V') + 9.2 * share('Q2V')
                + 9.2 * share('Q1V')) / 18.6
    r.check('the model fraction, two dry runs\', is nearer the gate driver\'s '
            'own than the FETs\' under load',
            abs(thermal.NTC_SEES_DRIVERS - share('U1V')) < 0.15 < share('U1V') - weighted,
            'model %.2f, the IC %.3f, the FETs weighted %.3f'
            % (thermal.NTC_SEES_DRIVERS, share('U1V'), weighted))


def test_the_board_stays_in_the_laminar_regime(r):
    """The convection exponent is the regime, not a choice."""
    from coaxial.model import thermal

    # The board's extent, off the same file the element fraction uses.
    side = 0.093
    plate = (0.092 * side) / (2 * (0.092 + side))     # A/P, horizontal
    worst = 0.0
    for rise in (10.0, 40.0, 85.0):
        film = 293.15 + rise / 2.0
        nu = 1.46e-5 * (film / 293.15) ** 1.75

        def ra(length):
            return (9.81 * (1.0 / film) * rise * length ** 3
                    / (nu * nu) * 0.71)
        # Horizontal turns turbulent at 1e7, vertical at 1e9: the margin is how
        # far the worse of the two is from its own boundary.
        worst = max(worst, ra(plate) / 1e7, ra(side) / 1e9)

    r.check('the board is laminar at every rise the ceilings allow, so '
            'the quarter power is the regime',
            worst < 0.1, 'closest approach %.1f %% of a boundary'
            % (100.0 * worst))
    r.check('and the model uses that exponent',
            abs(thermal.CONVECTION_EXPONENT - 0.25) < 1e-9,
            '%.3f' % thermal.CONVECTION_EXPONENT)


def test_the_datasheet_against_the_thermal_model(r):
    """What `datasheets/mosfet/` settles, and where it disagrees."""
    from coaxial.model import inverter, thermal

    # The die, which the network has no node for.
    watt = 100.0 ** 2 * inverter.RDS_ON * 0.5
    over = watt * inverter.RTH_JC
    r.check('one FET at 100 A puts its junction a few K over its case, '
            'not tens',
            5.0 < over < 8.0, '%.1f W, %.1f K over' % (watt, over))
    r.check('so the envelope judges a leg on that junction, against the '
            '%.0f C the sheet allows' % inverter.T_J_MAX,
            thermal.CEILING_C['driver_u'] == inverter.T_J_MAX
            and abs(thermal.judged('driver_u', 125.0, 2.0 * watt) - 125.0 - over) < 1e-9,
            '%.1f C over a 125 C leg, its ceiling %.0f C' % (
                thermal.judged('driver_u', 125.0, 2.0 * watt) - 125.0,
                thermal.CEILING_C['driver_u']))

    # The spreading resistance, where the sheet and the model disagree.
    patch = 0.0
    for (a, b, _r), r_edge in zip(thermal.EDGES, thermal.CFG['edges']):
        if r_edge > 0.0 and 'patch_v' in (a, b) \
                and {a, b} <= set(thermal.LAMINATE):
            patch += 1.0 / r_edge
    leg = (thermal.CFG['to_board']['driver_v'] + 1.0 / patch
           + thermal.CFG['board_to_ambient'])
    r.check('the model\'s whole leg path to the air still exceeds the '
            'datasheet\'s junction-to-air on a coupon, by less than the '
            'star did',
            inverter.RTH_JA_JEDEC < leg < 2.0 * inverter.RTH_JA_JEDEC,
            '%.1f K/W against %.1f' % (leg, inverter.RTH_JA_JEDEC))

    # Conduction is booked on the typical Rds(on).
    r.check('Rds(on) is the typical, so the envelope under-books a '
            'worst-case part by about a sixth',
            abs(2.1e-3 / inverter.RDS_ON - 1.167) < 0.01,
            '%.1f mOhm typ against 2.1 max' % (inverter.RDS_ON * 1e3))


def test_the_stand_in_throttles_on_the_winding_too(r):
    """The stand-in's stage backs off on the motor's SOA as well as the
    switches', the way `board_thermal.c` does since MINOR 12.
    """
    from coaxial.simulated.thermal.observer import HELD, SimulatedThermal
    from coaxial.devices.thermal import THROTTLE_AT

    model = SimulatedThermal()
    # The board's ceilings lifted out of the way; the winding, a node of the
    # same graph, keeps its own: the record's 120, on a winding ten times the
    # bench's resistance, whose own heat outruns the legs'.
    model.limits, model.default_limit = {'winding': 120.0}, 1e4
    model._lay_envelope()
    model._set_phase_r(10.0 * model.WINDING_R)
    got, gate = [], []
    model.derate_to = got.append
    model.gate = lambda: gate.append(True) or True
    # The loop below is the clock: the wall's, with the stand-in's idle sampler, would cut in.
    model.clock = lambda: HELD
    # One instant of a balanced 20 A rms three-phase current: the peak on one
    # leg and half of it back on the other two. At the bench's winding it took
    # 60 A, and the leg ran away on its FETs' tempco first (28 K/W x 13 W x
    # 0.78 %/K > 1).
    peak = 20.0 * math.sqrt(2.0)
    seen = {'amps': (peak, -peak / 2.0, -peak / 2.0), 'switching': True}
    cold = model.budget()
    r.check('the budget carries the winding: at rest it is at ambient with '
            'nothing spent and its clamp open',
            abs(cold['winding_c'] - 25.0) < 1e-6 and cold['winding_used'] == 0.0
            and cold['winding_derate'] == 1.0, str(cold))
    throttled_at, tripped_at, stage_got = None, None, None
    for _ in range(int(120.0 / 0.1)):
        model.fast_forward(0.1, seen=seen, live=True)
        b = model.budget()
        if throttled_at is None and b['winding_derate'] < 1.0:
            # The factor the stage held at that moment: by the end of the loop
            # the winding is at its ceiling and the clamp is shut.
            throttled_at, stage_got = b, got[-1]
        if tripped_at is None and gate:
            tripped_at = b
            break
    from coaxial.model import thermal as thermal_mirror
    board_only = (max(v for n, v in throttled_at['used'].items()
                      if n not in thermal_mirror.MOTOR)
                  if throttled_at else None)
    r.check('20 A warms the winding and the board\'s nodes stay clear',
            throttled_at is not None and board_only is not None
            and board_only < THROTTLE_AT,
            str(throttled_at and (throttled_at['winding_c'], board_only)))
    r.check('the winding throttles first, and what the stage got is the '
            'winding\'s own factor - the smaller of the two',
            throttled_at is not None and stage_got is not None
            and abs(stage_got - throttled_at['winding_derate']) < 1e-6
            and throttled_at['throttling'],
            '%s vs %s' % (stage_got,
                          throttled_at and throttled_at['winding_derate']))
    r.check('and at its ceiling the stage is dropped through the same gate',
            tripped_at is not None and tripped_at['tripped']
            and tripped_at['winding_used'] >= 1.0,
            str(tripped_at and tripped_at['winding_c']))
