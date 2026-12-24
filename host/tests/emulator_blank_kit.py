"""A blank node on Renode, for `test_emulator`: this host's build loaded over the bus, and run."""
import zlib

from coaxial import EMULATED, Coaxial63100
from coaxial.devices import boot
from coaxial.errors import RigError
from tools.emu import protocol_emulator
from tools.emu.emulator import FAITHFUL_MIPS


def _host_named():
    """(this host's build, its (length, CRC-32) as an application names it)."""
    path, image = boot.host_image() or (None, b'')
    return path, (len(image), zlib.crc32(image))


def test_a_blank_node_takes_the_host_build(report):
    """A node blank in its bootloader on a 10 Mbit limb, the core at the part's own speed:
    open() finds nothing at the unit, loads this host's build through the bootloader at 247
    over Modbus, and the application answers naming it - host and target on one build: this host's as
    the opening found it, or as it stands after, where a page opened meanwhile built the sources anew
    (tools/target/current.py)."""
    url = 'emulator://?nodes=1&boot=1&mpu=1&mips=%d' % FAITHFUL_MIPS
    rig = Coaxial63100(port=url, unit=1, execution_mode=EMULATED, fallback=False)
    path, found = _host_named()
    want, named, runs = {found}, None, False
    try:
        rig.open()
        want.add(_host_named()[1])
        named = rig.board.boot.state()['image']
        runs = rig.board.version_info is not None
        said = 'the application names %s against %s' % (named, sorted(want))
    except RigError as exc:
        said = '%s: %s' % (type(exc).__name__, exc)
    finally:
        rig.close()
        protocol_emulator.release(url)
    report.check('a blank node takes this host\'s build over Modbus, and runs it',
                 rig.image_loaded == (path, True) and named in want and runs, said)
