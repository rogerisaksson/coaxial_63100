"""The wire that is not there: the link stand-in, the machine's five buses, the broadcast refusal.
"""
from coaxial.comm import protocol
from coaxial.errors import DeviceStateError
from machine.rig import links
from machine.rig.roles import Endpoint

#: RTU's silences above 19 200 baud in the part's raw DWT cycles at 475 MHz:
#: t1.5 750 us, t3.5 1750 us.
T15_TICKS, T35_TICKS = 356250, 831250
DEFAULT_BAUD, CONSOLE_SEEN_FRAMES = links.BAUD, 42


class SimulatedLink(Endpoint):
    """A stand-in link."""
    def echo(self, data):
        return data

    def loopback(self, port):
        """What a healthy board answers: all four patterns back on the two
        RS485 ports, none on the console port, and the port carrying the
        conversation refused.
        """
        if port not in protocol.PORTS:
            raise ValueError('port %r is not one of the three' % (port,))
        if port == 0:
            raise DeviceStateError(
                'port 0 carries this conversation; a port cannot check its '
                'own loopback while it is answering on it')

        return {
            'port': port, 'name': protocol.PORTS[port], 'rs485': True,
            'matched': 0x0F, 'returned': 4,
            'patterns': [{'sent': p, 'back': True}
                         for p in protocol.ECHO_PATTERNS],
            'ok': True,
        }

    def state(self, port=None):
        port = 0 if port is None else port
        if port not in protocol.PORTS:
            raise ValueError('port %r is not one of the three' % (port,))
        rs485 = port != 0
        # The console carries the conversation; the two RS485 pairs see no frame.
        seen = 0 if rs485 else CONSOLE_SEEN_FRAMES
        return {'port': port, 'name': protocol.PORTS[port], 'rs485': rs485,
                'open': True, 'baud': DEFAULT_BAUD, 'unit_id': 1,
                't15_ticks': T15_TICKS, 't35_ticks': T35_TICKS,
                'bus_message': seen, 'bus_comm_error': 0, 'server_message': seen,
                'server_exception': 0, 'server_no_response': 0,
                'char_overrun': 0, 'ring_dropped': 0, 'for_others': 0}


BROADCAST_REFUSAL = ('unit 0 is the broadcast address: every node acts on a '
                     'broadcast and none answers it, so there is nothing to '
                     'read back. Send an order with broadcast(), or select '
                     'one node.')


class BroadcastRefuses:
    """Every read on unit 0, refused the way the real board refuses it."""

    def __getattr__(self, _name):
        def refuse(*_a, **_k):
            raise DeviceStateError(BROADCAST_REFUSAL)
        return refuse


# Five buses, one per limb plus the axis - shorter runs, a limb's fault
# confined to it, and four segments carrying traffic at once.
SIMULATED_BUSES = {
    # label: (what it serves, {unit: (name, type, where)})
    'LL': ('left leg', {
        1: ('coaxial_63100', 'bldc_inverter', 'left hip'),
        2: ('coaxial_63100', 'bldc_inverter', 'left knee'),
        3: ('coaxial_63020', 'bldc_inverter', 'left ankle'),
        4: ('coaxial_63020', 'bldc_inverter', 'left foot'),
    }),
    'RL': ('right leg', {
        1: ('coaxial_63100', 'bldc_inverter', 'right hip'),
        2: ('coaxial_63100', 'bldc_inverter', 'right knee'),
        3: ('coaxial_63020', 'bldc_inverter', 'right ankle'),
        4: ('coaxial_63020', 'bldc_inverter', 'right foot'),
    }),
    'LA': ('left arm', {
        1: ('coaxial_63100', 'bldc_inverter', 'left shoulder'),
        2: ('coaxial_63020', 'bldc_inverter', 'left elbow'),
        3: ('coaxial_63020', 'bldc_inverter', 'left wrist'),
        4: ('coaxial_63020', 'bldc_inverter', 'left gripper'),
    }),
    'RA': ('right arm', {
        1: ('coaxial_63100', 'bldc_inverter', 'right shoulder'),
        2: ('coaxial_63020', 'bldc_inverter', 'right elbow'),
        3: ('coaxial_63020', 'bldc_inverter', 'right wrist'),
        4: ('coaxial_63020', 'bldc_inverter', 'right gripper'),
    }),
    'AX': ('axis', {
        1: ('coaxial_63100', 'bldc_inverter', 'pelvis'),
        2: ('coaxial_63100', 'bldc_inverter', 'waist'),
        3: ('coaxial_63020', 'bldc_inverter', 'neck'),
        4: ('coaxial_63020', 'bldc_inverter', 'head'),
    }),
}

DEFAULT_BUS = 'AX'

#: What each position's shaft carries, kg.m2, lighter outward along a limb: the stand-in's
#: truth, found by measurement (`coaxial.node.Coaxial.identify`), never sent. The pelvis,
#: the default unit, keeps the bare rotor's 2e-5.
DEFAULT_LOAD_J = 2.0e-5
LOAD_J = {'pelvis': DEFAULT_LOAD_J, 'waist': 1.7e-5, 'neck': 1.4e-5, 'head': 1.2e-5,
          'shoulder': 2.6e-5, 'elbow': 2.1e-5, 'wrist': 1.7e-5, 'gripper': 1.4e-5,
          'hip': 3.2e-5, 'knee': 2.6e-5, 'ankle': 2.0e-5, 'foot': 1.6e-5}


def bus_nodes(label):
    """{unit: (name, type, where)} for one bus, empty for an unknown one."""
    return SIMULATED_BUSES.get(label, ('', {}))[1]


def load_j(where):
    """The shaft's inertia at `where` ('left knee'), 2e-5 where no position is known."""
    return LOAD_J.get(where.rpartition(' ')[2], DEFAULT_LOAD_J)
