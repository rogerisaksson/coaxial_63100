"""Which COM port this board is on: one implementation, called from every side.

So "does this port answer" cannot drift between them:
"""
from contextlib import suppress

import serial
import serial.tools.list_ports

from coaxial.comm.transport import Transport
from coaxial.devices import board
from coaxial.errors import LINK_FAULTS, RigError
from machine.rig import links

# STMicroelectronics.
ST_VID = 0x0483

PROBE = 'probe'      # the debug probe's virtual COM port
SERIAL = 'serial'    # anything else that answers: RS485, on this board

ANSWERED, BUSY, SILENT, ABSENT = 'answered', 'busy', 'silent', 'absent'


def list_ports():
    return [p.device for p in serial.tools.list_ports.comports()]


def kinds():
    """[(device, PROBE|SERIAL)], in the order the OS enumerates them."""
    return [(p.device, PROBE if p.vid == ST_VID else SERIAL)
            for p in serial.tools.list_ports.comports() if p.vid]


def kind_of(device):
    """PROBE or SERIAL for one port, SERIAL if Windows does not list it."""
    for name, kind in kinds():
        if name == device:
            return kind
    return SERIAL


def discover(preferred=None, baud=links.BAUD, unit=1, only=None):
    """`(device, kind)` of the first port this board answers on, or `(None,
    None)`.
    """
    listed = kinds()
    if only:
        # "switch to RS485" names the path, not a port.
        listed = [p for p in listed if p[1] == only]
    ordered = ([p for p in listed if p[0] == preferred]
               + [p for p in listed if p[1] == PROBE and p[0] != preferred]
               + [p for p in listed if p[1] == SERIAL and p[0] != preferred])
    for device, kind in ordered:
        if probe(device, baud, unit):
            return device, kind
    return None, None


def in_bootloader(preferred=None, baud=links.BAUD, unit=1, only=None):
    """`(device, kind)` of the first port a node answers on from its bootloader - the port asked for, then
    the debug probes' - or `(None, None)`. Asked where no application answered and before any fallback: a
    board that sits there is one to recover. No other serial device is asked: one is a board's only where
    the board's application said so."""
    listed = [p for p in kinds() if not only or p[1] == only]
    for device, kind in ([p for p in listed if p[0] == preferred]
                         + [p for p in listed if p[1] == PROBE and p[0] != preferred]):
        if sits(device, baud, unit):
            return device, kind
    return None, None


def sits(candidate, baud=links.BAUD, unit=1):
    """Whether a node answers on `candidate` from its bootloader: blank at unit 247, or waiting at `unit`
    where a load that stopped left it (`boot.waiting`)."""
    from coaxial.devices import boot
    try:
        transport = Transport(candidate, baud)
    except LINK_FAULTS:
        return False
    try:
        boot.to_bootloader(transport)
        try:
            board.Board(transport, unit=boot.BLANK_UNIT).boot.state()
            return True
        except RigError:
            return boot.waiting(transport, unit) is not None
    except LINK_FAULTS:
        return False
    finally:
        with suppress(Exception):
            transport.close()


def probe(candidate, baud=links.BAUD, unit=1):
    """True if this board answers on `candidate`."""
    try:
        boards = board.connect([(unit, baud, candidate)], spawn_broker=False)
    except LINK_FAULTS:
        return False
    with suppress(Exception):
        board.disconnect(boards)
    return True


def port_state(candidate, baud=links.BAUD, unit=1):
    """Why this port is not answering, not just that it is not."""
    try:
        handle = serial.Serial(candidate, baud, timeout=0.1)
    except serial.SerialException as exc:
        text = str(exc)
        if 'PermissionError' in text or 'Access is denied' in text:
            return BUSY
        return ABSENT
    handle.close()
    return ANSWERED if probe(candidate, baud, unit) else SILENT


def find(preferred=None, baud=links.BAUD, unit=1, ports=None):
    """The first port that answers as this board, `preferred` tried first if
    Windows even lists it - or None if nothing did.
    """
    if ports is None:
        ports = list_ports()
    ordered = ([preferred] if preferred in ports else []) + \
        [p for p in ports if p != preferred]
    for candidate in ordered:
        if probe(candidate, baud, unit):
            return candidate
    return None
