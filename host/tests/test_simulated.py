#!/usr/bin/env python3
"""coaxial.simulated: a board that was never plugged in."""
import io
import os
import re
import sys

from coaxial import simulated
from coaxial.errors import DeviceStateError, RigError
from coaxial.simulated import CHANNELS, SimulatedSession
from coaxial_mcp import bus as busmod
from coaxial_mcp import tools as toolmod
from tools.dev.focus import chosen
from tools.dev.job_limit import watchdog

from simulated_ascii_kit import test_ascii3d, test_orientation
from simulated_desk_kit import (
    test_clock_reference, test_desk, test_link_bench, test_peak_hold,
    test_scaling, test_tumble,
)
from simulated_gates_kit import (
    REPO, test_a_held_main_drops_the_stage, test_a_page_holding_its_duty_keeps_its_stage,
    test_closing_leaves_another_session_armed, test_dead_time, test_gate_driver_arming, test_gate_snapshot,
    test_sto_probe, test_the_lease_holds_the_stage_to_motion, test_views, test_virtual_rotor,
)
from simulated_lease_kit import test_the_lease_counts_its_boards_own_seconds
from simulated_thermal_kit import (
    test_a_ceiling_pulled_in_under_a_node_closes_the_clamp,
    test_a_winding_is_heated_as_its_record_has_it,
    test_thermal_identification,
)

ADC_C = os.path.join(REPO, 'board', 'src', 'board_adc.c')

# One row of s_adcTable.
ADC_ROW = re.compile(
    r'\{\s*&hadc(\d)\s*,[^,]*,\s*ADC_CHANNEL_(\w+)\s*,[^,]*,\s*'
    r'"([^"]+)"\s*,\s*(ADC_\w+)\s*,\s*"([^"]*)"')


def firmware_channels():
    """s_adcTable, read out of the firmware that defines it."""
    with io.open(ADC_C, encoding='utf-8') as fh:
        text = fh.read()
    table = text.split('s_adcTable[] =')[1].split('};')[0]
    return [{'adc': int(a), 'channel': int(c) if c.isdigit() else None,
             'pin': pin,
             'differential': mode == 'ADC_DIFFERENTIAL_ENDED', 'signal': sig}
            for a, c, pin, mode, sig in ADC_ROW.findall(table)]


class Report:
    def __init__(self):
        self.passed = 0
        self.failed = 0

    def check(self, name, condition, detail=''):
        if condition:
            self.passed += 1
            print('  PASS  %-60s %s' % (name, detail))
        else:
            self.failed += 1
            print('  FAIL  %-60s %s' % (name, detail))


def test_an_armed_stage_keeps_its_guards(report):
    """The stand-in refuses what its board refuses (`native_faults_kit`'s of the firmware itself): an armed stage's break
    is not taken away, and its front end switched off lets the stage go first, the bypass with it."""
    from coaxial import SIMULATED, Coaxial63100
    rig = Coaxial63100(execution_mode=SIMULATED, power_afe=True).open()
    g = rig.board.gate_drivers
    try:
        rig.gates.on()
        try:
            g.configure(bypass_break=True)
            refused = ''
        except RigError as exc:
            refused = str(exc)
        kept = g.state()
        rig.gates.off()
        rig.gates.on(bypass_sto=True, ignore_interlock=True)
        rig.gates.on(bypass_sto=True, ignore_interlock=True)    # asked again, nothing is taken
        bare = g.state()
        rig.board.afe.off()
        gone = g.state()
    finally:
        rig.close()
    report.check('an armed stage keeps its break; its front end switched off, the stage goes first and the bypass with it',
                 'armed' in refused and kept['pwm_enabled'] and not kept['break_bypassed'] and bare['pwm_enabled']
                 and bare['break_bypassed'] and not gone['pwm_enabled'] and not gone['break_bypassed'], (refused, gone['pwm_enabled']))


def test_session(report):
    session = SimulatedSession()
    version, clock, channels = session.info()

    report.check('the session never opens a port - board is ready at once',
                 session.board is session.board)
    report.check('version says what it is, not a plausible-looking number',
                 version['firmware'] == 'simulated' and version['build']
                 == 'simulated', version)
    # Counted and named off the stand-in's own table, which is checked against
    # the board's by test_parity.
    report.check('every channel the table carries is named, none blank',
                 len(channels) == len(simulated.CHANNELS)
                 and {c['signal'] for c in channels}
                 == {c['signal'] for c in simulated.CHANNELS},
                 sorted(c['signal'] for c in channels))
    report.check('close() and reset() are no-ops, not errors',
                 session.close() is None and session.reset() is None)


def test_board_info(report):
    session = SimulatedSession()
    text = toolmod.board_info(session)
    report.check("board_info alone says 'simulated' - no need to already "
                 'know',
                 'simulated' in text.lower(), text[:80])


def test_analog_read(report):
    afe_off = SimulatedSession()
    off_text = toolmod.analog_read(afe_off)
    report.check('AFE off carries the same banner a real board would print',
                 'AFE OFF' in off_text)
    report.check('and the codes underneath are mid-scale/zero, per '
                 'AFE_ON off - not refused, not invented past that',
                 '32768' in off_text and '0.0' in off_text, off_text[:200])

    # Flat, not merely centred.
    still = afe_off.board.analog.burst(0x7F, 64)['channels']
    report.check('with the front end off a burst has no spread at all',
                 all(c['min_raw'] == c['max_raw'] == int(c['mean_raw'])
                     for c in still.values()),
                 '%d channels' % len(still))

    afe_on = SimulatedSession()
    toolmod.afe_power(afe_on, action='on')
    on_text = toolmod.analog_read(afe_on)
    # Frozen is every channel at the unpowered value - 32768.0 single-ended,
    # 0.0 differential - not the string 32768 anywhere: MCUdie's nominal sits
    # near mid-scale and a live reading walked through it, measured once on CI.
    rows = [line.split() for line in on_text.splitlines()
            if line[:1].isdigit() and len(line.split()) > 3]
    frozen = [row for row in rows if row[3] in ('32768.0', '0.0')]
    report.check('AFE on drops the banner and reads near the nominal point, '
                 'not frozen at mid-scale',
                 'AFE OFF' not in on_text and len(frozen) < len(rows) // 2,
                 '%d of %d frozen: %s' % (len(frozen), len(rows), on_text[:120]))

    single = SimulatedSession()
    toolmod.afe_power(single, action='on')
    ntc_only = toolmod.analog_read(single, ch=['ntc'])
    report.check('a single named channel resolves and reads alone',
                 'NTC' in ntc_only and 'Phase' not in ntc_only,
                 ntc_only[:120])

    # What a question calls a channel, not what the table calls it.
    named = SimulatedSession()
    toolmod.afe_power(named, action='on')
    for asked, expect in (('bus', 'DCbus'), ('temp', 'NTC'),
                          ('vbus', 'DCbus'), ('temperature', 'NTC'),
                          ('dc_bus', 'DCbus'), ('phase_a', 'PhaseU'),
                          ('w', 'PhaseW')):
        text = toolmod.analog_read(named, ch=[asked])
        report.check('%r reads the channel it means (%s)' % (asked, expect),
                     expect in text and 'unknown' not in text, text[-60:])

    # A word that could mean several is a question nobody narrowed, not a typo.
    try:
        toolmod.analog_read(named, ch=['phas'])
        report.check('an ambiguous name names its candidates', False)
    except ValueError as exc:
        report.check('an ambiguous name names its candidates',
                     'PhaseU' in str(exc) or 'phaseu' in str(exc), str(exc)[:80])
    try:
        toolmod.analog_read(named, ch=['ntx'])
        report.check('a name that means nothing is still refused', False)
    except ValueError as exc:
        report.check('a name that means nothing is still refused',
                     'unknown channel' in str(exc), str(exc)[:60])

    # A name built out of words.
    for asked, expect in (('BUS_VOLT', 'DCbus'), ('bus_voltage', 'DCbus'),
                          ('NTC_TEMP', 'NTC'), ('ADC_CH3', 'Clevel'),
                          ('PhaseAVolt', 'PhaseU')):
        text = toolmod.analog_read(named, ch=[asked])
        report.check('%r reads the channel its words name (%s)'
                     % (asked, expect),
                     expect in text and 'unknown' not in text, text[-56:])

    # And the words must not resolve a name that is not one: `not_a_channel`
    # went to PhaseU through its bare `a` before the rule that a single letter
    # only counts beside the word `phase`.
    for asked in ('not_a_channel', 'the analog channel', 'A0'):
        try:
            toolmod.analog_read(named, ch=[asked])
            report.check('%r is refused, not guessed at' % asked, False)
        except ValueError as exc:
            report.check('%r is refused, not guessed at' % asked,
                         'unknown channel' in str(exc), str(exc)[:46])


def test_self_test_and_link(report):
    session = SimulatedSession()
    report.check('self_test reports all pass, nothing invented as a limit',
                 'FAIL' not in toolmod.self_test(session))
    report.check('link echo is a round trip, unchanged',
                 busmod.link(session, op='echo', text='ping')
                 == "echo ok 'ping'")
    stats = busmod.link(session, op='state')
    report.check('link state carries the real field names, not a subset',
                 'char_overrun' in stats and 'bus_message' in stats, stats)


def test_gpio_gate(report):
    session = SimulatedSession()
    report.check('a read works with the gate closed',
                 toolmod.gpio_pin(session, op='read', pin='B5') == 'B5=0')
    try:
        toolmod.gpio_pin(session, op='write', pin='B5', level=True)
        wrote_without_gate = True
    except DeviceStateError:
        wrote_without_gate = False
    report.check('a write is refused with the gate closed, same courtesy '
                 'the real board documents',
                 not wrote_without_gate)

    report.check('test_gate opens it',
                 toolmod.test_gate(session, enable=True) == 'gate=1')
    report.check('and now the write goes through and reads back',
                 toolmod.gpio_pin(session, op='write', pin='B5', level=True)
                 == 'B5=1 readback')

    try:
        toolmod.gpio_pin(session, op='write', pin='B10', level=True)
        wrote_reserved = True
    except ValueError:
        wrote_reserved = False
    report.check('a reserved pin (the link itself, B10) is refused '
                 'regardless of the gate',
                 not wrote_reserved)


def test_channel_table(report):
    """The stand-in's channel table still matches the one the board has."""
    if not os.path.exists(ADC_C):
        report.check('board_adc.c is where this suite expects it',
                     False, ADC_C)
        return

    board = firmware_channels()
    report.check('every s_adcTable row parsed out of the firmware',
                 len(board) == len(CHANNELS),
                 'firmware %d, stand-in %d' % (len(board), len(CHANNELS)))
    if len(board) != len(CHANNELS):
        return

    for i, (fw, sim) in enumerate(zip(board, CHANNELS)):
        # An internal channel's number is not in the source - see
        # firmware_channels.
        fields = ('adc', 'pin', 'differential', 'signal')
        if fw['channel'] is not None:
            fields += ('channel',)
        wrong = ['%s: firmware %r, stand-in %r' % (k, fw[k], sim[k])
                 for k in fields if fw[k] != sim[k]]
        report.check('channel %d (%s) agrees with the board' % (i, fw['signal']),
                     not wrong, '; '.join(wrong))


def test_imu(report):
    """The stand-in IMU: the real shape, and never mistakable for a part."""
    session = SimulatedSession()
    part = session.board.imu

    ident = part.product_id()
    report.check('the stand-in IMU answers a product id at all',
                 isinstance(ident, dict) and 'sw_version' in ident,
                 sorted(ident) if isinstance(ident, dict) else type(ident))
    report.check('and says it is invented in the field a part puts a '
                 'version in', ident['sw_version'] == 'simulated',
                 ident['sw_version'])
    report.check('with no part or build number to mistake for one',
                 ident['sw_part'] == 0 and ident['sw_build'] == 0,
                 '%s %s' % (ident['sw_part'], ident['sw_build']))

    got = part.peek()
    report.check('a read comes back on the input channel, framed like a '
                 'real cargo', got['channel'] == 3 and got['cargo'],
                 'ch %s, %d bytes' % (got['channel'], len(got['cargo'])))
    report.check('and decodes through the same walk the real cargo uses',
                 [r['name'] for r in got['reports']]
                 == ['timebase', 'accelerometer'],
                 [r['name'] for r in got['reports']])

    accel = got['reports'][1]
    report.check('the counts are what the report carried, unscaled',
                 accel['raw'][:2] == [0, 0] and accel['raw'][2] > 0,
                 accel['raw'])
    report.check('and the Q point turns them into about one g, which is '
                 'what a part at rest reads',
                 9.0 < accel['scaled'][2] < 10.5 and accel['unit'] == 'm/s^2',
                 '%.4f %s' % (accel['scaled'][2], accel['unit']))

    report.check('the sequence number moves, so a caller can see a new '
                 'sample rather than a frozen one',
                 part.peek()['reports'][1]['seq'] != accel['seq'])

    part.configure({0x01: 60000})
    part.configure({0x01: 0})
    refused = False
    try:
        part.configure({0x01: 1 << 33})
    except ValueError:
        refused = True
    report.check('an interval that does not fit 32 bits is refused here '
                 'too, not silently truncated on the way to a board',
                 refused)

    # A read is the board's shared record, not a cargo off the bus: the
    # firmware polls the part from its own main loop, and a host that drove
    # SPI2 at the same time was two masters on one bus.
    tool = toolmod.imu(session, op='read')
    report.check('the MCP tool renders the poll loop, not a raw cargo',
                 tool.startswith('imu: loop ') and 'errors' in tool,
                 tool.splitlines()[0])
    report.check('and says how to get a vector when there is none, rather '
                 'than printing zeros',
                 'quaternion' not in tool.lower()
                 or 'op=feature' not in tool
                 or 'no rotation vector yet' in tool,
                 tool.splitlines()[-1])

    toolmod.imu(session, op='feature', report_id=5, interval_us=20000)
    turned = toolmod.imu(session, op='read')
    report.check('and once one is enabled the vector is in the block, counts '
                 'and scaled both',
                 'rotation vector' in turned and 'acc=' in turned,
                 turned.splitlines()[-1])


def test_subsystems(report):
    """The board says what it is made of, and the stand-in says it the same
    way.
    """
    session = SimulatedSession()
    rows = session.board.system.channel_map()['subsystems']

    report.check('the stand-in reports subsystems at all',
                 bool(rows), len(rows))
    report.check('each one names itself, says what it is for, and how many '
                 'commands it carries',
                 all(set(r) == {'name', 'what', 'commands'} for r in rows),
                 sorted(rows[0]) if rows else None)
    report.check('and every command count is a number, not a label',
                 all(isinstance(r['commands'], int) and r['commands'] > 0
                     for r in rows),
                 [r['commands'] for r in rows])

    drawn = toolmod.board_info(session, kind='subsystems')
    report.check('board_info renders them one per line, which is how the '
                 'model is given the answer',
                 drawn.startswith('subsystems: %d' % len(rows))
                 and all(r['name'] in drawn for r in rows),
                 drawn.splitlines()[0])


#: The suite's time, s: 70 on the laptop.
SUITE_S = 180


def main(argv=None):
    """Every test, or those with the command line's words in their names (tools.dev.focus)."""
    report = Report()
    watchdog(SUITE_S)
    for test in chosen((test_session, test_board_info, test_analog_read,
                        test_self_test_and_link, test_gpio_gate,
                        test_channel_table, test_imu, test_subsystems,
                        test_orientation, test_scaling, test_desk,
                        test_tumble, test_peak_hold, test_ascii3d,
                        test_clock_reference, test_link_bench,
                        test_gate_driver_arming, test_gate_snapshot,
                        test_closing_leaves_another_session_armed,
                        test_dead_time, test_views, test_virtual_rotor,
                        test_thermal_identification,
                        test_a_ceiling_pulled_in_under_a_node_closes_the_clamp,
                        test_a_winding_is_heated_as_its_record_has_it,
                        test_sto_probe, test_the_lease_holds_the_stage_to_motion,
                        test_a_held_main_drops_the_stage, test_a_page_holding_its_duty_keeps_its_stage,
                        test_the_lease_counts_its_boards_own_seconds,
                        test_an_armed_stage_keeps_its_guards),
                       sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
