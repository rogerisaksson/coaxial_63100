"""What a board refuses, on `native://` for `test_native`: a lost host, a broadcast, a bad number."""
import ctypes
import struct

from coaxial.comm import protocol
from coaxial.comm.hostclock import clock_of
from coaxial.devices import gates
from coaxial.errors import RigError
from machine.rig import rtu
from native_faults_kit import EVERY_S, LEASE_S, LEASES, arm, disarm, spend
from tools.cores import native, sil_master

#: The native record's sector and a word of it, bytes (fake_flash.c), and a limit under a driver's own, C: its
#: centidegrees are no other word in the record.
SECTOR_BYTES, WORD, LIMIT_C = 4096, 4, 165.0

#: A unit no board on the bus has: what is asked of it is another board's traffic to this one.
NEIGHBOUR = 9


def test_a_host_gone_is_not_heard_in_anothers_traffic(report, rig):
    """The front end held on by a host that then asks this board nothing, the bus busy with another board's requests and
    noise: past the host's quiet (BOARD_POWER_HOST_QUIET_MS) its hold goes, and the rail stands on the board's own alone -
    the thermal observer's, while it measures. Fed by any byte on the wire, the hold stood for as long as the bus was
    used."""
    b = rig.board
    clock = clock_of(rig)
    b.afe.on()
    held = b.power.state()['afe']
    until = clock.now() + native.HOST_QUIET_S + 1.0
    while clock.now() < until:
        b.transport.transmit(NEIGHBOUR, 0x03, struct.pack('>HH', 0, 1))
        clock.sleep(EVERY_S)
        b.transport.serial.write(b'\x55\x00\xff')
        clock.sleep(EVERY_S)
    gone = b.power.state()['afe']
    b.afe.off()
    report.check("a host that asks this board nothing is gone, whatever else is on its bus: its hold on the rail dropped",
                 held['on'] and 'host' in held['users'] and 'host' not in gone['users'] and gone['on'] == bool(gone['users']),
                 'held by %s; after %.0f s of another board\'s traffic %s, on %s'
                 % (held['users'], native.HOST_QUIET_S + 1.0, gone['users'] or 'none', gone['on']))


def test_a_broadcast_arms_and_renames_no_board(report, rig):
    """Every board asked at once, as one frame to unit 0 is: the gate armed by its op and by its register, the break
    bypassed, the unit renamed, the calibration written and the board sent to its bootloader - none taken, each one
    board's to be asked by its address (`cmd_request_shared`). The clock's latch is, and the setpoints' bank, the lease of
    an armed stage renewed on it."""
    b, g = rig.board, rig.board.gate_drivers
    device, cal = protocol.DEVICE, struct.pack('>BB', protocol.DEVICE_CAL, protocol.CalOp.GET)

    def latched():
        b.broadcast(device, struct.pack('>BB', protocol.DEVICE_TIME, protocol.TimeOp.LATCH), settle=0.01)
        return b.request(device, struct.pack('>BB', protocol.DEVICE_TIME, protocol.TimeOp.READ))
    try:
        arm(rig)
        g.lease(LEASE_S)
        bank = struct.pack('>HHBi', sil_master.SETPOINT, 2, 4, 0)
        renewed = spend(rig, LEASES * LEASE_S, lambda: b.broadcast(rtu.WRITE, bank, settle=0.0))
        g.lease(gates.LEASE_S)
        rig.gates.off()
        was, first = b.request(device, cal), latched()
        for function, payload in (
                (device, struct.pack('>BBB', protocol.DEVICE_GATE_DRIVERS, protocol.GateOp.BYPASS, 1)),
                (device, struct.pack('>BBB', protocol.DEVICE_GATE_DRIVERS, protocol.GateOp.PWM, 1)),
                (rtu.WRITE_ONE, struct.pack('>HH', sil_master.GATE, 1)), (rtu.WRITE_ONE, struct.pack('>HH', 0, NEIGHBOUR)),
                (device, struct.pack('>BBBI', protocol.DEVICE_CAL, protocol.CalOp.SET_PARAM, 0, 1)),
                (device, struct.pack('>BB', protocol.DEVICE_BOOT, protocol.BootOp.STAY))):
            b.broadcast(function, payload, settle=0.01)
        b.transport.sleep(0.5)
        after, now, second = g.state(), b.request(device, cal), latched()
    finally:
        disarm(rig)
    report.check('asked of every board at once, none arms, bypasses its break, takes a name or a calibration, or resets',
                 not after['pwm_enabled'] and not after['break_bypassed'] and now == was,
                 'MOE %s, bypassed %s, calibration %s' % (after['pwm_enabled'], after['break_bypassed'],
                                                          'as it was' if now == was else 'written'))
    report.check("the clock's latch and the setpoints' bank are every board's: latched anew, an armed stage's lease renewed",
                 first != second and renewed['pwm_enabled'] and renewed.get('lapsed') is False,
                 'MOE %s after %d leases of broadcast setpoints' % (renewed['pwm_enabled'], LEASES))


def _refused(act, *args, **kw):
    """The words the board refuses `act` with, None where it takes it."""
    try:
        act(*args, **kw)
        return None
    except RigError as exc:
        return str(exc) or type(exc).__name__


def test_an_armed_stage_keeps_its_guards(report, rig):
    """The stage armed, what would leave it unguarded asked by its own address: its break taken away, the board sent to its
    bootloader - each refused, the stage armed on. Armed without the break, the bypass asked again takes nothing and is
    taken; the front end switched off under that stage, which no chain drops: the stage goes first, the bypass with it."""
    b, g = rig.board, rig.board.gate_drivers
    try:
        arm(rig)
        bypass, stay = _refused(g.configure, bypass_break=True), _refused(b.boot.stay)
        b.transport.sleep(0.3)
        kept = g.state()
        rig.gates.off()
        rig.gates.on(bypass_sto=True)
        again, bare = _refused(g.configure, bypass_break=True), g.state()
        b.afe.off()
        dropped = g.state()
    finally:
        disarm(rig)
    report.check('an armed stage keeps its break and its board: a bypass and a stay are refused, and it stands armed',
                 bypass is not None and stay is not None and 'armed' in stay and kept['pwm_enabled'] and not kept['break_bypassed'],
                 'bypass: %s; stay: %s; MOE %s' % (bypass, stay, kept['pwm_enabled']))
    report.check('armed without its break, the bypass asked again is taken; its front end switched off, the stage goes first',
                 again is None and bare['pwm_enabled'] and bare['break_bypassed'] and not dropped['pwm_enabled']
                 and not dropped['break_bypassed'],
                 'asked again: %s; armed %s, bypassed %s; the rail off: armed %s, bypassed %s'
                 % (again, bare['pwm_enabled'], bare['break_bypassed'], dropped['pwm_enabled'], dropped['break_bypassed']))


def test_a_calibration_stands_within_its_board(report, rig):
    """The record's scales within a factor of the schematic's own, the drive's clamp and trip within the board's rating, a
    node's thermal limit raised to the part's own at the most: past each refused, and the record as it was."""
    b = rig.board
    cal = b.calibration

    def asked(name, value):
        """Whether the record took `value` for `name`, its own put back."""
        own = cal.read()['params'][name]
        took = _refused(cal.write, **{name: value}) is None
        now = cal.read()['params'][name]
        cal.write(**{name: own})
        return took, now == (value if took else own)
    own = cal.read()['params']
    scales = ('vref_uv', 'shunt_uohm', 'amp_gain_ppm', 'bus_r_top_ohm', 'ntc_beta_mk', 'vg_r_bottom_ohm')
    slipped = [asked(name, value) for name in scales for value in (own[name] * 10, own[name] // 10)]
    fitted = [asked('shunt_uohm', 2 * own['shunt_uohm']), asked('shunt_uohm', own['shunt_uohm'] // 2)]
    past = [asked('drv_i_trip_ma', own['drv_i_trip_ma'] + 1), asked('drv_i_trip_ma', 0),
            asked('drv_i_max_ma', own['drv_i_trip_ma'] + 1), asked('drv_i_trip_ma', 0xFFFFFFFF)]
    under = [asked('drv_i_trip_ma', own['drv_i_trip_ma'] // 2), asked('drv_i_max_ma', own['drv_i_trip_ma'])]
    report.check('a scale ten times off, a trip or a clamp past the rating, a trip of none: refused, the record as it was',
                 all(took is False and stood for took, stood in slipped + past), (slipped, past))
    limits = cal.read()['soa_limit_c']
    over = _refused(b.thermal.configure, node='driver_u', limit_c=limits[0] + 1.0)
    kept = cal.read()['soa_limit_c']
    report.check("a node's limit past its part's own is refused in words, the record as it was",
                 over is not None and "part's own" in over and kept == limits, '%s; %s C' % (over, kept[0]))
    report.check('a shunt fitted for its neighbour, a trip and a clamp within the rating: taken',
                 all(took and stood for took, stood in fitted + under), (fitted, under))


def _left_by_another(board, swaps):
    """The record sector of a native board as another firmware left it: each stored word of `swaps` written over, the CRC
    its bytes then have laid where the board lays its own - the last of the record's words to open on the CRC of all
    before it. No `swaps`: the sector erased, as before any save."""
    lib = board.lib
    lib.Board_FlashRecord.restype = ctypes.c_void_p
    lib.Board_FlashRecordWrite.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
    lib.modbus_crc16.argtypes, lib.modbus_crc16.restype = [ctypes.c_char_p, ctypes.c_size_t], ctypes.c_uint16
    erased = b'\xff' * SECTOR_BYTES
    cells = bytearray(ctypes.string_at(lib.Board_FlashRecord(), SECTOR_BYTES) if swaps else erased)

    def crc(size):
        return struct.pack('<H', lib.modbus_crc16(bytes(cells[:size]), size))
    if swaps:
        at = max(k for k in range(0, len(cells.rstrip(b'\xff')), WORD) if cells[k:k + 2] == crc(k))
        for was, now in swaps.items():
            word = struct.pack('<I', was)
            assert cells.count(word) == 1, 'the word %d stands %d times in the record' % (was, cells.count(word))
            cells[:] = cells.replace(word, struct.pack('<I', now))
        cells[at:at + 2] = crc(at)
    lib.Board_FlashRecordWrite(bytes(cells), SECTOR_BYTES)


def test_a_stored_record_is_judged_as_one_written(report, rig):
    """A record in flash as a firmware that took any number left it - a trip of 4294967 A, a clamp past the rating, the
    reference ten times off, a node let to 250 C - and one of a motor's own: read at the next load, each past its bound
    stands at the schematic's own and the motor's as it was stored."""
    b, board = rig.board, native.limb_for(rig.port).boards[0]
    cal = b.calibration
    cal.defaults()
    own = cal.read()
    stored = {'drv_i_trip_ma': 91234, 'drv_i_max_ma': 4123, 'vref_uv': 3301234, 'motor_r_uohm': 51234}
    try:
        cal.write(**stored)
        b.thermal.configure(node='driver_u', limit_c=LIMIT_C)
        saved = cal.save()
        _left_by_another(board, {91234: 0xFFFFFFFF, 4123: 200000, 3301234: 33012340, int(100 * LIMIT_C): 25000})
        loaded = cal.load()
        now = cal.read()
    finally:
        _left_by_another(board, None)
        cal.defaults()
    past = ('drv_i_trip_ma', 'drv_i_max_ma', 'vref_uv')
    report.check('a stored record past its bounds is read at the schematic\'s own, the rest of it as stored',
                 saved and loaded and all(now['params'][k] == own['params'][k] for k in past)
                 and now['params']['motor_r_uohm'] == stored['motor_r_uohm'] and now['soa_limit_c'] == own['soa_limit_c'],
                 'saved %s, loaded %s: %s; node 0 to %s C'
                 % (saved, loaded, {k: now['params'][k] for k in stored}, now['soa_limit_c'][0]))


TESTS = (test_a_host_gone_is_not_heard_in_anothers_traffic, test_a_broadcast_arms_and_renames_no_board,
         test_an_armed_stage_keeps_its_guards, test_a_calibration_stands_within_its_board,
         test_a_stored_record_is_judged_as_one_written)
