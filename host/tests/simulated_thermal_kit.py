"""Simulated thermal ceiling trimming, ground-truth identification and tour checks."""
from typing import Any, cast

from machine.rig.modes import SIMULATED


def test_a_ceiling_pulled_in_under_a_node_closes_the_clamp(report):
    """The stand-in's trip is the record's ceiling, as the C's `trip_c`; the
    trimmed ceiling is the throttle's.
    """
    from coaxial.simulated.thermal.observer import SimulatedThermal

    th = SimulatedThermal(situation='bench')
    th.fast_forward(0.0)                    # the caller owns the clock
    top = th.limits.get('driver_u', th.default_limit)
    ambient = th.state()['ambient']
    th._place('driver_u', ambient + 0.92 * (top - ambient))
    th.fast_forward(0.0)                    # judged where it stands
    got = th.budget()
    margin = th.identification()['margin']
    report.check('a fresh stand-in trims every ceiling to the floor, and a '
                 'driver at 92 %% of the record\'s span reads 100 %% of the '
                 'trimmed one with the clamp closed (margin %.2f)' % margin,
                 abs(margin - th._margin_floor) < 1e-6
                 and got['used']['driver_u'] >= 0.999 and th.derate() == 0.0,
                 'used %.3f, clamp %.3f' % (got['used']['driver_u'],
                                            th.derate()))
    report.check('and it is NOT tripped: the trip is judged on the '
                 'record\'s ceiling', not got['tripped'], got['tripped'])
    th._place('driver_u', top + 0.1)
    th.fast_forward(0.0)
    report.check('at the record\'s ceiling it trips',
                 th.budget()['tripped'], th.budget()['tripped'])


def test_a_winding_is_heated_as_its_record_has_it(report):
    """The stand-in's losses are its drive's record's, as the firmware's are (`board_thermal_losses_from_cal`): a motor of an eighth of the bench's resistance
    warms an eighth as much on the same amps. Heated by the bench motor's whatever turned there, a helicopter's was held back at 34 A of 90, and struck."""
    from coaxial import Coaxial63100

    rises = {}
    for ohm in (0.05, 0.05 / 8.0):
        rig = Coaxial63100(execution_mode=SIMULATED, power_afe=False).open()
        try:
            heat = rig.board.thermal
            rig.board.drive.configure(motor_r=ohm)
            heat.fast_forward(0.0)
            was = heat.state()['nodes']['winding']
            heat.fast_forward(60.0, seen={'amps': (30.0, -15.0, -15.0), 'switching': True})
            rises[ohm] = heat.state()['nodes']['winding'] - was
        finally:
            rig.close()
    whole, eighth = rises.values()
    report.check('an eighth of the resistance is an eighth of the heat', 6.5 < whole / eighth < 9.5, '%.2f and %.2f K in a minute at 30 A' % (whole, eighth))


def test_thermal_identification(report):
    """The stand-in identifies its own ground truth, and says so."""
    from coaxial import Coaxial63100
    from coaxial.model import thermal
    from coaxial.simulated.thermal.observer import SimulatedThermal

    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=False).open()
    try:
        got = rig.thermal.identification()
        report.check('the identification has the wire\'s fields, and the '
                     'truth beside them',
                     set(got) == {'state', 'scales', 'sigma', 'online',
                                  'innovation_k', 'margin', 'updates',
                                  'saves', 'since_save_s', 'truth',
                                  'ambient', 'ambient_sigma', 'margin_floor',
                                  'trip_cap', 'application'},
                     sorted(got))
        report.check('its state is one of the three and the scales are the '
                     'four, in wire order',
                     got['state'] in thermal.IDENT_STATES
                     and tuple(got['scales']) == thermal.IDENT_SCALES
                     and tuple(got['sigma']) == thermal.IDENT_SCALES,
                     '%s %s' % (got['state'], list(got['scales'])))
        report.check('air and capacity are the online scales - the two a '
                     'cooldown shows the thermometers',
                     tuple(got['online']) == thermal.IDENT_ONLINE, got['online'])
        # The margin is a number, continuous from the floor to one on the
        # evidence; the state is a word beside it.
        report.check('the margin is at the floor on a fresh stand-in - the '
                     'record\'s 0.80, what the envelope multiplies its '
                     'spans by until the evidence comes in',
                     abs(got['margin'] - got['margin_floor']) < 1e-9
                     and abs(got['margin_floor']
                             - thermal.IDENT_MARGIN_FLOOR) < 1e-9,
                     '%.2f of %.2f, %s' % (got['margin'], got['margin_floor'],
                                           got['state']))
        report.check('a fresh stand-in starts UNCERTAIN at one, on the '
                     'bench, nothing ever saved - the board keeps nothing',
                     got['state'] == 'UNCERTAIN'
                     and all(abs(v - 1.0) < 1e-9 for v in got['scales'].values())
                     and got['truth']['situation'] == 'bench'
                     and got['since_save_s'] is None and got['saves'] == 0,
                     '%s %s' % (got['state'], got['truth']))
    finally:
        rig.close()

    # A truth in a box, driven from the model's own clock.
    model = SimulatedThermal(situation='box')
    load = {'amps': (30.0, 30.0, 30.0), 'switching': True}
    idle = {'amps': (0.0, 0.0, 0.0), 'switching': False}
    states, margins = [], []

    def run(minutes, seen):
        for _ in range(int(minutes)):
            model.fast_forward(60.0, seen=seen)
            got = model.identification()
            margins.append(got['margin'])
            state = got['state']
            if not states or states[-1] != state:
                states.append(state)

    # Two cycles: with the room identified beside the scales, one cooldown
    # leaves the air scale known to 0.12 and CONVERGING - the room and the air
    # path share a cooldown's evidence - and the second takes it under a tenth,
    # STABLE (measured).
    run(6, load)
    run(14, idle)
    run(6, load)
    run(14, idle)
    got = model.identification()
    report.check('two cycles of six minutes at 30 A and fourteen cooling in '
                 'a box: the air scale lands near two',
                 abs(got['scales']['air'] - 2.0) < 0.4,
                 'air %.2f\u00b1%.2f, capacity %.2f, %d updates'
                 % (got['scales']['air'], got['sigma']['air'],
                    got['scales']['capacity'], got['updates']))
    report.check('and the state walked UNCERTAIN, CONVERGING, STABLE',
                 states[:3] == ['UNCERTAIN', 'CONVERGING', 'STABLE'],
                 ' > '.join(states))
    report.check('the truth is told beside it - the page in simulated '
                 'mode shows both',
                 got['truth']['situation'] == 'box'
                 and abs(got['truth']['air'] - 2.0) < 1e-9, got['truth'])
    # The margin rose with the evidence, off the floor from the first judged
    # samples (0.88 three minutes in, while UNCERTAIN) to the whole span by the
    # first cooldown's fourth minute, ahead of the word STABLE by two -
    # measured.
    report.check('and the margin rose off its 0.80 floor to the whole span, '
                 'and nothing was saved',
                 got['margin'] > 0.95 and got['saves'] == 0
                 and got['since_save_s'] is None,
                 'margin %.3f' % got['margin'])

    # The box comes off and a fan goes on: the model that was trusted stops
    # predicting, and the walk starts again.
    model.situation('fan')
    states, margins[:] = [], []
    run(6, load)
    run(14, idle)
    fell = min(margins)
    run(6, load)
    run(14, idle)
    got = model.identification()
    report.check('a fan under a trusted model: UNCERTAIN within the first '
                 'minutes, then CONVERGING',
                 states[0] == 'UNCERTAIN' and 'CONVERGING' in states,
                 ' > '.join(states))
    report.check('and two cycles later the air scale has re-landed near a '
                 'half', abs(got['scales']['air'] - 0.5) < 0.2,
                 'air %.2f\u00b1%.2f, capacity %.2f, %s'
                 % (got['scales']['air'], got['sigma']['air'],
                    got['scales']['capacity'], got['state']))

    # The margin fell with the fan: to the floor in the first minute
    # (innovation 0.97 K against a 0.1 floor), held there thirteen minutes, and
    # rose again through the cooldown's eighth to fourteenth minute, 0.87 to
    # 0.99 - measured.
    report.check('the margin fell back to the floor within the fan\'s first '
                 'minutes and is whole again two cycles later',
                 abs(fell - 0.8) < 0.01 and got['margin'] > 0.95,
                 'least %.3f, now %.3f' % (fell, got['margin']))

    # Nothing is kept between runs, and the floor is the record's: a new
    # stand-in starts at the floor whatever the last one found, and the floor
    # is a bench's to set - refused outside (0, 1].
    fresh = SimulatedThermal(situation='fan')
    got = fresh.identification()
    report.check('a new stand-in starts UNCERTAIN at one and at the floor - '
                 'nothing of the last run is kept',
                 got['state'] == 'UNCERTAIN' and got['scales']['air'] == 1.0
                 and abs(got['margin'] - 0.8) < 1e-9,
                 '%s air %.2f margin %.2f' % (got['state'], got['scales']['air'],
                                              got['margin']))
    report.check('the floor is adjustable - 0.7 puts a fresh margin at 0.7 - '
                 'and refused at zero and above one in the board\'s words',
                 fresh.configure(margin_floor=0.7) == {'margin_floor': True}
                 and abs(fresh.identification()['margin'] - 0.7) < 1e-9
                 and abs(fresh.identification()['margin_floor'] - 0.7) < 1e-9
                 and _refused(lambda: fresh.configure(margin_floor=0.0))
                 and _refused(lambda: fresh.configure(margin_floor=1.5)),
                 '%.2f of %.2f' % (fresh.identification()['margin'],
                                   fresh.identification()['margin_floor']))
    report.check('and told to forget, the walked one is UNCERTAIN at one with '
                 'its margin back at the floor',
                 model.reset() is True
                 and model.identification()['state'] == 'UNCERTAIN'
                 and abs(model.identification()['margin'] - 0.8) < 1e-9,
                 '%s %.2f' % (model.identification()['state'],
                              model.identification()['margin']))
    report.check('a situation is one of the named ones, or random - '
                 'anything else is refused in words',
                 model.situation('random')['situation'] in model.SITUATIONS
                 and _refused(lambda: model.situation('attic')))

    # Out into the cold and back in.
    cold = SimulatedThermal(situation='bench')
    run_on = lambda m, seen, model=cold: model.fast_forward(60.0 * m, seen=seen)
    run_on(6, load)
    run_on(8, idle)
    cold.situation('outdoors')
    states = []
    for _ in range(20):
        run_on(1, idle)
        state = cold.identification()['state']
        if not states or states[-1] != state:
            states.append(state)
    got = cold.identification()
    # Idling in the cold is weak evidence: the board only cools toward a room
    # it is not told, on housekeeping alone, and the room comes out within
    # eight kelvin (measured -23 to -27 for -20 across the configurations
    # tried).
    report.check('carried to -20 C outdoors: UNCERTAIN, then the room found '
                 'within eight kelvin on twenty idle minutes alone, the '
                 'air path not blamed',
                 'UNCERTAIN' in states and abs(got['ambient'] + 20.0) < 8.0
                 and 0.5 <= got['scales']['air'] <= 1.4,
                 'room %.1f\u00b1%.1f C, air %.2f, %s' % (
                     got['ambient'], got['ambient_sigma'], got['scales']['air'],
                     ' > '.join(states)))
    # The margin says so: the innovation is back at the floor after ten
    # idle minutes, which alone would have given the whole span to a model
    # whose air path is 1.27 for a truth of 0.8; the covariance term holds it
    # at 0.945 until a cooldown tightens the air path (measured).
    report.check('and the margin stays short of the whole span on idle '
                 'evidence alone',
                 0.8 <= got['margin'] < 0.99, 'margin %.3f' % got['margin'])
    run_on(6, load)
    run_on(8, idle)
    got = cold.identification()
    report.check('and a run in the cold settles both: the room within three '
                 'kelvin, the air path near its 0.8, STABLE, the margin '
                 'whole',
                 abs(got['ambient'] + 20.0) < 3.0
                 and abs(got['scales']['air'] - 0.8) < 0.3
                 and got['state'] == 'STABLE' and got['margin'] > 0.95,
                 'room %.1f\u00b1%.1f C, air %.2f, %s, margin %.3f' % (
                     got['ambient'], got['ambient_sigma'], got['scales']['air'],
                     got['state'], got['margin']))
    cold.situation('bench')
    run_on(20, idle)
    got = cold.identification()
    report.check('and back into the room: found again',
                 abs(got['ambient'] - 25.0) < 6.0,
                 'room %.1f\u00b1%.1f C, air %.2f, %s' % (
                     got['ambient'], got['ambient_sigma'], got['scales']['air'],
                     got['state']))
    report.check('the truth tells its room beside the estimate, and a '
                 'situation is one of the bench\'s rooms too',
                 got['truth']['ambient'] == 25.0
                 and cold.situation('cold')['ambient'] == -25.0
                 and cold.situation('toasty')['ambient'] == 45.0
                 and cold.situation('temperate')['ambient'] == 20.0,
                 got['truth'])

    # An idling board stays UNCERTAIN: nothing burning,
    # nothing moving, nothing to learn from, so the margin stays in hand until
    # something switches.
    still = SimulatedThermal(situation='box')
    still.settle(idle)
    still.fast_forward(600.0, seen=idle)
    got = still.identification()
    report.check('ten idle minutes at equilibrium in a box: no sample '
                 'moves a scale, the board stays UNCERTAIN and the margin '
                 'at the floor',
                 got['updates'] == 0 and got['state'] == 'UNCERTAIN'
                 and abs(got['margin'] - 0.8) < 1e-9,
                 '%d updates, %s, air %.2f, margin %.2f'
                 % (got['updates'], got['state'], got['scales']['air'],
                    got['margin']))

    # The load cycle a page in simulated mode lays on, so the regions are
    # seen to warm and cool: six model minutes at 30 A and fourteen idle,
    # from the model's own clock, under the envelope; measured live in a box:
    # the legs reach the throttle point inside two minutes and the clamp holds
    # driver U near 95-105 C on 12 to 19 A of the 30 asked for.
    from coaxial.devices.thermal import Thermal
    cyc = SimulatedThermal(situation='box')
    laid = cyc.load_cycle()
    report.check('a load cycle is laid on - 30 A, 360 s on, 840 s off - '
                 'and the truth says what the load is now',
                 laid == {'amps': 30.0, 'on_s': 360.0, 'off_s': 840.0}
                 and cyc.truth()['load_a'] == 30.0,
                 '%s, load %s' % (laid, cyc.truth()['load_a']))
    loads = []
    for _ in range(8):
        cyc.fast_forward(30.0, live=True)
        loads.append(cyc.truth()['load_a'])
    hot = cyc.state()['nodes']['driver_u']
    report.check('four minutes in: driver U has warmed past 80 C and the '
                 'envelope has clamped the run under the 30 A asked for - '
                 'the cycle is under the envelope',
                 hot > 80.0 and 0.0 < min(loads) < 30.0,
                 'driver U %.1f C, load %s A' % (
                     hot, ' '.join('%.0f' % a for a in loads)))
    cyc.fast_forward(600.0, live=True)
    cooled = cyc.state()['nodes']['driver_u']
    report.check('and fourteen of the twenty minutes are idle: the load is '
                 'off and driver U has cooled',
                 cyc.truth()['load_a'] == 0.0 and cooled < hot,
                 'driver U %.1f C after %.1f' % (cooled, hot))
    report.check('a cycle with no off time is refused in words, zero amps '
                 'stops it, and a board has no load to lay on from the '
                 'observer',
                 _refused(lambda: cyc.load_cycle(30.0, 360.0, 0.0))
                 and cyc.load_cycle(0) == {'amps': 0.0, 'on_s': 0.0,
                                           'off_s': 0.0}
                 and cyc.truth()['load_a'] is None
                 and _refused(lambda: cast(Any, Thermal).load_cycle(None)))

    # The tour: temperate, cold, toasty and round again,
    # moved on when the identification has earned the room - STABLE held a
    # hundred model seconds, ten of wall time, five minutes after the move at
    # the least - or after fifty minutes regardless.
    from coaxial.model.rooms import TOUR_MAX_S
    tour = SimulatedThermal(situation='tour')
    tour.load_cycle(on_s=120.0, off_s=240.0)
    report.check('a tour starts in the temperate room and says it is one',
                 tour.truth()['situation'] == 'temperate'
                 and tour.truth()['tour'] is True, tour.truth())
    rooms, moved_at, stable_before = ['temperate'], [], []
    was_stable = False
    for minute in range(1, 151):
        tour.fast_forward(60.0, live=True)
        now = tour.truth()['situation']
        if now != rooms[-1]:
            rooms.append(now)
            moved_at.append(minute)
            stable_before.append(was_stable)
        was_stable = tour.identification()['state'] == 'STABLE'
        if len(rooms) == 4:
            break
    legs = [b - a for a, b in zip([0] + moved_at, moved_at)]
    cap = TOUR_MAX_S / 60.0
    report.check('and goes cold, toasty, temperate in order, each leg '
                 'standing at least five model minutes and no more than '
                 'the cap, and STABLE the minute before every move that '
                 'the cap did not force',
                 rooms == ['temperate', 'cold', 'toasty', 'temperate']
                 and all(5 <= leg <= cap + 1 for leg in legs)
                 and all(s or leg >= cap - 2
                         for s, leg in zip(stable_before, legs)),
                 '%s at minutes %s, STABLE before %s'
                 % (' > '.join(rooms), moved_at, stable_before))
    report.check('a named situation ends the tour',
                 tour.situation('box')['tour'] is False
                 and tour.truth()['situation'] == 'box')
    # A board starts in its room: switched on in the toasty room it reads 45 C,
    # the observer starts there and the identification's room too, as
    # `Board_ThermalInit` starts on the NTC; a situation laid on later is a
    # carry-in and moves nothing.
    warm = SimulatedThermal(situation='toasty')
    born = warm.state()
    report.check('switched on in the toasty room the stand-in reads 45 C '
                 'on every node and the identification\'s room starts '
                 'there, UNCERTAIN; carried into the cold room after, '
                 'nothing jumps',
                 abs(born['ntc'] - 45.0) < 1e-9
                 and abs(born['nodes']['driver_u'] - 45.0) < 1e-9
                 and abs(warm.identification()['ambient'] - 45.0) < 1e-9
                 and warm.identification()['state'] == 'UNCERTAIN'
                 and warm.situation('cold')['ambient'] == -25.0
                 and abs(warm.state()['ntc'] - 45.0) < 1e-9,
                 'ntc %.1f, room %.1f' % (born['ntc'],
                                          warm.identification()['ambient']))

    # The trip cap, a graceful degradation: after
    # the envelope has dropped the stage the margin is held at 0.70, recovering
    # a percent a minute of model time, and the spend is measured from the room
    # the observer believes in and clamped to one - in the cold room it had
    # gone negative and a tripped node had read 103 %.
    hot = SimulatedThermal(situation='cold')
    dropped, armed = [], [True]

    def drop_stage():
        # The board's own guard: a stage already down is not dropped again, so
        # the count is trips and not slices at the ceiling.
        if not armed[0]:
            return False
        armed[0] = False
        dropped.append(True)
        return True
    hot.gate = drop_stage
    cooked = {'amps': (200.0, 200.0, 200.0), 'switching': True}
    hot.fast_forward(120.0, seen=cooked, live=True)
    got = hot.identification()
    used = hot.budget()['used']
    report.check('and the wire says the trip holds it: trip_cap under one '
                 'and the margin at the cap (MINOR 17)',
                 got.get('trip_cap', 1.0) < 1.0
                 and abs(got['margin'] - got['trip_cap']) < 1e-9,
                 (got.get('trip_cap'), got['margin']))
    report.check('200 A in the cold room trips the envelope once, and the '
                 'margin is held at 0.70 from the trip - with no node\'s '
                 'spend outside 0..1 whatever the room',
                 len(dropped) == 1 and abs(got['margin'] - 0.70) < 0.02
                 and all(0.0 <= u <= 1.0 for u in used.values())
                 and hot.budget()['trips'] == 1,
                 'trips %d, margin %.3f, spend %.2f..%.2f'
                 % (len(dropped), got['margin'], min(used.values()),
                    max(used.values())))
    hot.fast_forward(900.0, seen=idle, live=True)
    fifteen = hot.identification()['margin']
    earned = hot._earned()
    hot.fast_forward(1200.0, seen=idle, live=True)
    later = hot.identification()['margin']
    report.check('and it comes back a percent a minute: the cap about 0.85 '
                 'fifteen minutes on, or the identification' + chr(39) + 's own margin '
                 'where that is less, and only the identification' + chr(39) + 's '
                 'thirty-five on',
                 abs(fifteen - min(earned, 0.85)) < 0.03
                 and abs(later - hot._earned()) < 1e-6,
                 'margin %.3f at 15 min (earned %.3f), %.3f at 35'
                 % (fifteen, earned, later))


def _refused(call):
    from coaxial.errors import RigError
    try:
        call()
    except RigError:
        return True
    return False
