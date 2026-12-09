"""The thermal envelope, run as the C that will run on the board."""
import ctypes
import math
import sys

from tools.cores.build import build, find_cc
from tools.cores.thermal import (
    AMBIENT, INCLUDES, LAMINATE, LEG_LIMIT_C, LIMIT_C, NODES, SOURCES,
    WINDING_LIMIT_C, Model, edges, losses, power,
)

from test_modbus_core import Report
from thermal_budget_kit import (
    test_a_throttle_weighs_only_what_a_clamp_can_cool,
    test_derating_is_not_tripping,
    test_the_derate_is_a_ramp,
    test_the_lookahead_catches_a_ramp,
    test_the_soak_is_joules,
    test_the_step_must_land_inside_the_ramp,
    test_the_worst_node_is_the_one_acted_on,
)
from thermal_ident_kit import (
    test_an_idle_board_stays_uncertain,
    test_the_mirror_carries_the_cs_numbers,
    test_the_mirror_walks_with_the_c,
    test_the_room_is_identified,
    test_the_scales_are_identified_against_a_ground_truth,
    test_the_stand_ins_losses_are_the_cs,
)
from thermal_losses_kit import (
    test_conduction_is_a_mean_square_not_a_sample,
    test_it_refuses_nothing_and_returns_no_codes,
    test_the_burst_budget_rests_on_an_unmeasured_capacity,
    test_the_conduction_is_split_where_it_is_made,
    test_the_reading_keeps_its_pairs_pace,
    test_the_thermistor_has_mass,
    test_the_thermistor_never_reads_above_its_source,
    test_the_time_left_is_reported_or_not_claimed,
)

#: The edges as `thermal.c`'s table lays them, named here so a failure
#: says which two nodes and not which index.
EDGE_WINDING_STATOR, EDGE_STATOR_ROTOR, EDGE_MOUNT_FIRST = 22, 23, 24


def test_a_ceiling_pulled_in_under_a_node_does_not_trip(report, lib):
    """The trip is judged on the record's ceiling; the throttle on the
    trimmed one.
    """
    model = Model(lib)
    model.place('driver_u', AMBIENT + 0.92 * (LEG_LIMIT_C - AMBIENT))
    whole = model.budget()
    report.check('at 92 % of the record\'s span a driver throttles and does '
                 'not trip',
                 whole['throttling'] and 0.0 < whole['derate'] < 1.0
                 and not whole['tripped'],
                 'clamp %.3f, tripped %s' % (whole['derate'], whole['tripped']))
    trimmed = [AMBIENT + 0.82 * (top - AMBIENT) for top in model.limits()]
    pulled = model.budget(limits=trimmed, trip=model.limits())
    report.check('every ceiling pulled in to 82 % of its span: the node '
                 'reads 100 %, the clamp is closed, and it is NOT tripped',
                 pulled['used']['driver_u'] >= 0.999 and pulled['derate'] == 0.0
                 and not pulled['tripped'],
                 'used %.3f, clamp %.3f, tripped %s'
                 % (pulled['used']['driver_u'], pulled['derate'],
                    pulled['tripped']))
    before = model.budget(limits=trimmed)
    report.check('a caller giving no trip ceilings is judged on the trimmed '
                 'ones, as every caller before', before['tripped'],
                 before['tripped'])
    model.place('driver_u', LEG_LIMIT_C + 0.5)
    at = model.budget(limits=trimmed, trip=model.limits())
    report.check('and at the record\'s ceiling it trips, the clamp closed',
                 at['tripped'] and at['derate'] == 0.0,
                 'tripped %s, clamp %.3f' % (at['tripped'], at['derate']))


def test_a_leg_is_judged_on_its_junction(report, lib):
    """A leg's node is its FETs' copper; the envelope judges it on their junction - the
    node and each FET's half of its watts through R_th,JC - against the sheet's 175 C,
    as the mirror does (`thermal.judged`)."""
    from coaxial.model import thermal
    model, watt = Model(lib), {'driver_u': 20.0}
    model.place('driver_u', 150.0)
    junction = model.junction(watt, 'driver_u')
    got = model.budget(watt)
    report.check('20 W in a leg at 150 C: its spend the junction\'s, 6.9 K over it, to a byte',
                 abs(junction - 156.9) < 0.05 and abs(got['used']['driver_u'] - (
                     junction - AMBIENT) / (LEG_LIMIT_C - AMBIENT)) < 1.0 / 255.0
                 and abs(thermal.judged('driver_u', 150.0, 20.0) - junction) < 1e-3,
                 '%.2f C, used %.3f' % (junction, got['used']['driver_u']))
    model.place('driver_u', 170.0)
    hot, cold = model.budget(watt), model.budget()
    report.check('at 170 C the 20 W leg trips on its junction and the idle one does not',
                 hot['tripped'] and not cold['tripped'] and hot['soak_j']['driver_u'] == 0.0,
                 'tripped %s and %s' % (hot['tripped'], cold['tripped']))


def test_the_winding_is_an_envelope_of_its_own(report, lib):
    """The motor's copper, a node of the graph: judged like a node, by the
    same ramp, shedding through the iron and the bell to the air and not
    into the laminate.
    """
    # `3 i_rms^2 R` off the mean squares when they are there ...
    got = power(lib, phase_sq=(100.0, 100.0, 100.0), r_phase=0.05,
                switching=False)
    report.check('10 A rms on every phase through 50 mOhm is 15 W of copper',
                 abs(got['winding'] - 15.0) < 1e-3, '%.3f W' % got['winding'])
    # ... and the instantaneous sample squared when they are not.
    got = power(lib, phase_amps=(10.0, 0.0, 0.0), r_phase=0.05,
                switching=False)
    report.check('and with no mean squares the sample is squared instead',
                 abs(got['winding'] - 5.0) < 1e-3, '%.3f W' % got['winding'])

    # The steady state is the graph's: the copper into the iron, the iron to
    # the air directly and through the bell, in parallel - read off the model's
    # own edges, not typed here.
    model = Model(lib)
    r_ws = model.edge_r(EDGE_WINDING_STATOR)
    r_sr = model.edge_r(EDGE_STATOR_ROTOR)
    r_sa = model.to_ambient_at('stator', 0.0)
    r_ra = model.to_ambient_at('rotor', 0.0)
    expect = 15.0 * (r_ws + 1.0 / (1.0 / r_sa + 1.0 / (r_sr + r_ra)))
    for _ in range(6000):
        model.step({'winding': 15.0}, 1.0)
    rose = model.at('winding') - AMBIENT
    report.check('15 W settles the winding where its paths to the air say',
                 abs(rose - expect) < 0.5,
                 '%.1f K against %.1f' % (rose, expect))
    report.check('and the heat runs copper to iron to bell to air',
                 model.at('winding') > model.at('stator') > model.at('rotor')
                 > AMBIENT + 0.1,
                 '%.1f > %.1f > %.1f' % (model.at('winding'),
                                         model.at('stator'),
                                         model.at('rotor')))
    report.check('with the mount open, none of it reaches the board',
                 all(abs(model.at(n) - AMBIENT) < 1e-3 for n in LAMINATE),
                 str([round(model.at(n) - AMBIENT, 3) for n in LAMINATE]))

    # The same ramp as a board node's: a node and the winding the same fraction
    # up their own scales get the same factor - one definition.
    node = Model(lib)
    node.place('phase_u', AMBIENT + 0.947 * (LIMIT_C - AMBIENT))
    b = node.budget()
    spend = b['used']['phase_u']
    hot = Model(lib)
    hot.place('winding', AMBIENT + spend * (WINDING_LIMIT_C - AMBIENT))
    a = hot.budget()
    report.check('at %.3f of its ceiling the winding is the worst node and '
                 'throttles' % spend,
                 a['worst_node'] == 'winding' and a['throttling']
                 and 0.0 < a['derate'] < 1.0 and not a['tripped'],
                 '%s, clamp %.3f' % (a['worst_node'], a['derate']))
    report.check('by exactly the factor a node at %.3f of its own gets'
                 % spend, abs(a['derate'] - b['derate']) < 2e-3,
                 'winding %.3f, node %.3f' % (a['derate'], b['derate']))
    report.check('and its OWN factor is what the wire reports beside the '
                 'whole',
                 abs(hot.node_derate('winding') - a['derate']) < 1e-6,
                 '%.3f' % hot.node_derate('winding'))

    cooked = Model(lib)
    cooked.place('winding', WINDING_LIMIT_C + 1.0)
    got = cooked.budget()
    report.check('past its ceiling it trips and the clamp is closed',
                 got['tripped'] and got['derate'] == 0.0,
                 'clamp %.3f' % got['derate'])

    # The hold, not the temperature: a cold winding of one joule per kelvin
    # with a hundred watts on it has under a second to its ceiling.
    thin = Model(lib)
    thin.set_node('winding', r_ws, 1.0)
    soon = thin.budget({'winding': 100.0}, lookahead_s=20.0)
    now = thin.budget({'winding': 100.0}, lookahead_s=0.0)
    report.check('a cold winding whose hold has fallen into the window '
                 'is throttled on the hold',
                 soon['derate'] < 1.0 and now['derate'] == 1.0,
                 'with lookahead %.3f, without %.3f'
                 % (soon['derate'], now['derate']))

    off = Model(lib)
    off.place('winding', 200.0)
    limits = off.limits()
    limits[NODES.index('winding')] = 0.0
    got = off.budget(limits=limits)
    report.check('a zero ceiling disables the winding: nothing spent, '
                 'nothing tripped, the clamp open',
                 got['used']['winding'] == 0.0 and not got['tripped']
                 and got['derate'] == 1.0,
                 '%.3f spent, clamp %.3f' % (got['used']['winding'],
                                             got['derate']))


def test_the_laminate_is_a_graph_that_reproduces_the_bulk(report, lib):
    """Seven patches whose capacities and air paths sum to the one board the
    camera measured, joined by the copper's own conductances - and a leg
    that warms its neighbour.
    """
    model = Model(lib)
    cap = sum(model.capacity(n) for n in LAMINATE)
    report.check('the patches\' capacities sum to the measured 49 J/K',
                 abs(cap - 49.0) < 0.05, '%.2f J/K' % cap)
    g_air = sum(1.0 / model.to_ambient_at(n, 5.0) for n in LAMINATE)
    report.check('and their air paths in parallel to the measured 8.33 K/W',
                 abs(1.0 / g_air - 8.33) < 0.1, '%.2f K/W' % (1.0 / g_air))
    report.check('each patch\'s path is the bulk\'s over its share of the '
                 'face',
                 abs(model.to_ambient_at('board', 5.0) * 0.199 - 8.33) < 0.05,
                 '%.1f K/W x 0.199' % model.to_ambient_at('board', 5.0))

    joins = edges(lib)
    g = sum(1.0 / model.edge_r(e) for e, (a, b) in enumerate(joins)
            if 'patch_v' in (a, b) and {a, b} <= set(LAMINATE))
    report.check('the V patch\'s neighbours in parallel are the camera\'s '
                 'lumped bridge-to-board', abs(1.0 / g - 15.2) < 0.5,
                 '%.1f K/W' % (1.0 / g))
    report.check('and a leg\'s switches into that patch make the record\'s '
                 '28 a leg',
                 abs(model.edge_r(0) + 1.0 / g - 28.0) < 1.5,
                 '%.1f K/W' % (model.edge_r(0) + 1.0 / g))

    for _ in range(20000):
        model.step({'driver_u': 20.0}, 1.0)
    report.check('20 W on U warms U\'s patch most, V\'s next, W\'s least',
                 model.at('patch_u') > model.at('patch_v')
                 > model.at('patch_w') > AMBIENT + 1.0,
                 'U %.1f, V %.1f, W %.1f' % (model.at('patch_u'),
                                             model.at('patch_v'),
                                             model.at('patch_w')))
    report.check('and the corner beside U more than the corner beside W',
                 model.at('patch_left') > model.at('patch_right') + 0.5,
                 'left %.1f, right %.1f' % (model.at('patch_left'),
                                            model.at('patch_right')))
    lost = sum((model.at(n) - AMBIENT)
               / model.to_ambient_at(n, model.at(n) - AMBIENT)
               for n in LAMINATE)
    report.check('settled, the face loses to the air what the leg makes',
                 abs(lost - 20.0) < 0.1, '%.2f W' % lost)


def test_the_switching_loss_follows_the_coss_law(report, lib):
    """The no-load switching scales as the stored C_oss energy, not
    linearly; with current, the overlap, the body diode and the gate
    charge join it, each with a datasheet behind it.
    """
    loss = losses(lib)
    e_cal = lib.thm_coss_energy(loss['switch_volts'])
    e_63 = lib.thm_coss_energy(63.0)
    m, vj = loss['coss_m'], loss['coss_vj']

    def law(v):
        u = 1.0 + v / vj
        return ((u ** (2.0 - m) - 1.0) / (2.0 - m)
                - (u ** (1.0 - m) - 1.0) / (1.0 - m))

    report.check('the C_oss energy is the closed form of the model\'s law',
                 abs(e_63 / e_cal - law(63.0) / law(loss['switch_volts']))
                 < 1e-3,
                 '%.3f against %.3f'
                 % (e_63 / e_cal, law(63.0) / law(loss['switch_volts'])))
    report.check('and at 63 V it is over four times the 24.6 V figure, '
                 'where a line gave 2.6',
                 e_63 / e_cal > 4.0 and e_63 / e_cal > 63.0 / 24.6,
                 '%.2fx' % (e_63 / e_cal))

    gate = 2.0 * loss['q_g'] * loss['v_drive'] * loss['f_sw']
    drivers = ('driver_u', 'driver_v', 'driver_w')
    at_cal = power(lib, duty=(0.5, 0.5, 0.5),
                   link_volts=loss['switch_volts'], switching=True)
    at_63 = power(lib, duty=(0.5, 0.5, 0.5), link_volts=63.0,
                  switching=True)
    sw_cal = sum(at_cal[n] for n in drivers) - 3.0 * gate
    sw_63 = sum(at_63[n] for n in drivers) - 3.0 * gate
    report.check('no load at the calibration link: the measured 1.2 W, its '
                 'driver share on the switches',
                 abs(sw_cal - loss['switching_watt'] * loss['driver_share'])
                 < 1e-3, '%.3f W' % sw_cal)
    report.check('no load at 63 V: the same times the C_oss ratio',
                 abs(sw_63 / sw_cal - e_63 / e_cal) < 1e-3,
                 '%.2fx' % (sw_63 / sw_cal))

    # With current: 100 A rms on U at 48 V, dead time 30 ns.
    sq = 100.0 ** 2
    t_dead = 30e-9
    loaded = power(lib, phase_sq=(sq, 0.0, 0.0), duty=(0.5, 0.0, 0.0),
                   link_volts=48.0, switching=True, t_dead_s=t_dead)
    still = power(lib, phase_sq=(sq, 0.0, 0.0), duty=(0.5, 0.0, 0.0),
                  link_volts=48.0, switching=False, t_dead_s=t_dead)
    e_48 = lib.thm_coss_energy(48.0)
    noload = ((loss['switching_watt'] / 3.0) * (e_48 / e_cal)
              * loss['driver_share'])
    overlap = 48.0 * 100.0 * loss['t_switch_s'] * loss['f_sw']
    diode = 2.0 * loss['v_sd'] * 0.9 * 100.0 * t_dead * loss['f_sw']
    extra = loaded['driver_u'] - still['driver_u']
    report.check('switching 100 A adds the C_oss dump, the overlap, the body '
                 'diode across the dead time and the gate charge',
                 abs(extra - (noload + overlap + diode + gate)) < 0.02,
                 '%.3f W against %.3f'
                 % (extra, noload + overlap + diode + gate))
    report.check('the overlap is the biggest of them at this current',
                 overlap > noload and overlap > diode and overlap > gate,
                 'overlap %.2f, C_oss %.2f, diode %.2f, gate %.2f'
                 % (overlap, noload, diode, gate))
    report.check('and none of it without switching - conduction only',
                 abs(still['driver_u'] - sq * loss['rds_on']) < 1e-3,
                 '%.3f W' % still['driver_u'])
    report.check('the buck pays the gate charge\'s conversion loss on the '
                 'regulators',
                 abs((loaded['regulators'] - still['regulators'])
                     - ((loss['switching_watt'] / 3.0) * (e_48 / e_cal)
                        * (1.0 - loss['driver_share'])
                        + gate * (1.0 / loss['buck_eff'] - 1.0))) < 1e-3,
                 '%.3f W' % (loaded['regulators'] - still['regulators']))


def test_the_junction_rides_the_node(report, lib):
    """A die is its node plus its own power through R_th - not a constant."""
    model = Model(lib)
    model.place('driver_u', 100.0)
    model.place('mcu', 45.0)
    watt = {'driver_u': 18.0, 'mcu': 0.666}
    report.check('a FET\'s junction is its node plus half the leg\'s watts '
                 'through R_th,JC',
                 abs(model.junction(watt, 'driver_u') - (100.0 + 9.0 * 0.69))
                 < 1e-3, '%.2f C' % model.junction(watt, 'driver_u'))
    report.check('the MCU\'s die reads its package',
                 abs(model.junction(watt, 'mcu') - 45.0) < 0.05,
                 '%.2f C' % model.junction(watt, 'mcu'))
    report.check('and no power, no rise',
                 model.junction({}, 'driver_u') == 100.0)

    # The anchor: a die seen at 72 C is its package, and the patch under it
    # 0.666 x 22.5 lower.
    seen = Model(lib)
    for _ in range(3000):
        seen.step({'mcu': 0.666}, 1.0, (math.nan, math.nan, 72.0))
    report.check('a die read at 72 C anchors its node at it',
                 abs(72.0 - seen.at('mcu')) < 3.0,
                 'node %.1f C' % seen.at('mcu'))
    report.check('and the patch under it lower by its watts through its edge',
                 seen.at('mcu') > seen.at('board') + 10.0,
                 'node %.1f, centre %.1f' % (seen.at('mcu'), seen.at('board')))


def test_the_motor_is_the_boards_boundary(report, lib):
    """The rotor's air, the mount and the faces: what a bench does not have
    and a motor does.
    """
    model = Model(lib)
    report.check('the bell in still air is its still-air figure',
                 abs(model.to_ambient_at('rotor', 5.0, 0.0) - 4.0) < 1e-3,
                 '%.2f K/W' % model.to_ambient_at('rotor', 5.0, 0.0))
    report.check('and at 4000 rpm a third of it - one unit per sqrt(krpm)',
                 abs(model.to_ambient_at('rotor', 5.0, 4000.0) - 4.0 / 3.0)
                 < 1e-3,
                 '%.2f K/W' % model.to_ambient_at('rotor', 5.0, 4000.0))
    report.check('a patch behind the rotor gets a third of that improvement',
                 abs(model.to_ambient_at('board', 5.0, 4000.0)
                     / model.to_ambient_at('board', 5.0, 0.0) - 1.0 / 1.6)
                 < 1e-3)

    rest, spun = Model(lib), Model(lib)
    for _ in range(6000):
        rest.step({'winding': 15.0}, 1.0)
        spun.step({'winding': 15.0}, 1.0, speed_rpm=4000.0)
    report.check('15 W in the copper settles lower at 4000 rpm than at rest',
                 spun.at('winding') < rest.at('winding') - 5.0,
                 '%.1f C against %.1f' % (spun.at('winding'),
                                          rest.at('winding')))

    # Mounted: six standoffs at 30 K/W each and the faces at 0.034 W/K.
    mounted = Model(lib)
    for m in range(6):
        mounted.set_edge(EDGE_MOUNT_FIRST + m, 30.0)
    mounted.radiate_to_stator(0.034)
    mounted.place('stator', 100.0)
    mounted.set_node('stator', 1e6, 1e9)       # held hot: a motor running
    for _ in range(600):
        mounted.step({}, 1.0)
    report.check('mounted, a hot stator warms the rim patches through the '
                 'standoffs and the faces',
                 all(mounted.at(n) > AMBIENT + 2.0
                     for n in ('patch_u', 'patch_v', 'patch_w', 'patch_left',
                               'patch_bottom', 'patch_right')),
                 str([round(mounted.at(n) - AMBIENT, 1) for n in LAMINATE]))
    report.check('and the centre through them',
                 mounted.at('board') > AMBIENT + 1.0,
                 '%.1f C' % mounted.at('board'))


def test_a_long_step_is_sub_stepped(report, lib):
    """An explicit step longer than a node's own constant oscillates; the
    core slices any gap into quarter seconds, so a stalled main loop
    lands where the fine integration does.
    """
    fine, coarse = Model(lib), Model(lib)
    watt = {'driver_u': 18.0}
    for _ in range(100):
        fine.step(watt, 0.1)
    for _ in range(5):
        coarse.step(watt, 2.0)
    report.check('ten seconds at 2 s steps lands where ten seconds at 0.1 s '
                 'does, on a node whose constant is under two seconds',
                 abs(fine.at('driver_u') - coarse.at('driver_u')) < 3.0
                 and math.isfinite(coarse.at('driver_u')),
                 '%.1f C against %.1f' % (coarse.at('driver_u'),
                                          fine.at('driver_u')))


ROSTER = (test_the_derate_is_a_ramp, test_derating_is_not_tripping,
          test_a_ceiling_pulled_in_under_a_node_does_not_trip,
          test_a_leg_is_judged_on_its_junction,
          test_the_winding_is_an_envelope_of_its_own,
          test_the_laminate_is_a_graph_that_reproduces_the_bulk,
          test_the_switching_loss_follows_the_coss_law,
          test_the_junction_rides_the_node,
          test_the_motor_is_the_boards_boundary,
          test_a_long_step_is_sub_stepped,
          test_the_scales_are_identified_against_a_ground_truth,
          test_an_idle_board_stays_uncertain,
          test_the_room_is_identified,
          test_the_mirror_carries_the_cs_numbers,
          test_the_mirror_walks_with_the_c,
          test_the_stand_ins_losses_are_the_cs,
          test_the_lookahead_catches_a_ramp,
          test_the_step_must_land_inside_the_ramp, test_the_soak_is_joules,
          test_the_worst_node_is_the_one_acted_on,
          test_a_throttle_weighs_only_what_a_clamp_can_cool,
          test_the_conduction_is_split_where_it_is_made,
          test_conduction_is_a_mean_square_not_a_sample,
          test_the_thermistor_has_mass,
          test_the_reading_keeps_its_pairs_pace,
          test_the_thermistor_never_reads_above_its_source,
          test_the_burst_budget_rests_on_an_unmeasured_capacity,
          test_it_refuses_nothing_and_returns_no_codes,
          test_the_time_left_is_reported_or_not_claimed)


def main():
    cc = find_cc()
    if cc is None:
        print('  SKIP  no host C compiler; setup.ps1 installs one')
        print('\n0 passed, 0 failed')
        return 0
    lib_path, warnings = build(cc, SOURCES, INCLUDES, name='thermalcore')
    lib = ctypes.CDLL(lib_path)
    report = Report()
    report.check('thermal/ builds warning-free with the firmware flags',
                 not warnings, '; '.join(warnings[:3]))
    for test in ROSTER:
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report, lib)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
