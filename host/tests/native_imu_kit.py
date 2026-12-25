"""The motion sensor held at any point of its restart, on `native://`: it comes up and reports."""
from coaxial.devices.imu import ACCELEROMETER
from tools.cores import native

#: When after its supply came the sensor is held, s: its bus configured, its reset line low (1 ms), booting (120 ms), up.
HELD_AT_S = (0.0, 0.002, 0.005, 0.02, 0.06, 0.1, 0.2)
#: How long it is given to come up and ask its reports again, s, and to be heard.
UP_S, HEARD_S = 1.0, 0.25


def _heard(board):
    """How many cargoes the sensor sends in HEARD_S s."""
    before = board.imu.state()['cargoes']
    board.transport.sleep(HEARD_S)
    return board.imu.state()['cargoes'] - before


def test_the_sensor_held_as_it_restarts(report, rig):
    """Held and let go while it restarted, the sensor's loop ran on a part held in reset, or one that had forgotten its
    reports, and told the last values it had as the robot's now."""
    b, limb = rig.board, native.limb_for(rig.port)
    b.afe.on()
    try:
        b.transport.sleep(UP_S)
        limb.imu(1, [0.0, 0.0, 3.5] + [0.0] * 9 + [1.0])
        b.imu.configure({ACCELEROMETER: 20000})
        b.transport.sleep(HEARD_S)
        steady = _heard(b)
        b.afe.off()
        b.transport.sleep(HEARD_S)
        dark, heard = b.imu.state()['accelerometer'], {}
        for at in HELD_AT_S:
            b.afe.on()
            b.transport.sleep(at)
            b.imu.hold()
            b.imu.resume()
            b.transport.sleep(UP_S)
            heard[at] = _heard(b)
            b.afe.off()
            b.transport.sleep(HEARD_S)
    finally:
        b.afe.off()
    report.check('its supply gone, the sensor\'s vectors are told as none', dark is None, str(dark))
    report.check('held anywhere in its restart it reports again as before', steady > 0 and min(heard.values()) >= steady // 2,
                 '%d cargoes in %.2f s, then %s' % (steady, HEARD_S, heard))


TESTS = (test_the_sensor_held_as_it_restarts,)
