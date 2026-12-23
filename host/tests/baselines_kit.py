"""The baselines suite's desk: an emulated node opened under an answer, a baseline's image, a record."""
import contextlib
import os
import re
import tempfile
import zlib

from coaxial import EMULATED, Coaxial63100
from coaxial.devices import baselines, boot, loads, owning
from coaxial.errors import AbsentError, DeviceStateError, ModbusException, RigError
from tools.emu import protocol_emulator
from tools.emu.emulator import FAITHFUL_MIPS
from tools.render import page
from tools.target import baselines as built

#: A limb of blank nodes at the part's own speed, the bootloader's rate on its bus.
URL = 'emulator://?nodes=%d&boot=1&mpu=1&mips=' + str(FAITHFUL_MIPS)
#: A bus of two at the part's speed, the image's MPU off: the group's subject is the line, and two machines
#: under the MPU ran past a group's limit.
BUS = 'emulator://?nodes=2&boot=1&mips=' + str(FAITHFUL_MIPS)

#: The read-only core: what a page asks of a board on its open, by subsystem and read.
CORE = (('system', 'version'), ('system', 'clock'), ('system', 'channel_map'), ('link', 'state'), ('afe', 'state'),
        ('analog', 'state'), ('gpio', 'state'), ('imu', 'state'), ('angle', 'state'), ('calibration', 'read'),
        ('gate_drivers', 'state'), ('thermal', 'state'), ('thermal', 'budget'), ('thermal', 'network'),
        ('thermal', 'identification'), ('power', 'state'), ('boot', 'state'),
        ('daq', 'state'), ('daq', 'layout'), ('drive', 'state'), ('drive', 'params'),
        ('ctrl', 'state'))
#: The pages opened on each baseline: a board's views, two frames each.
PAGES = ('angle', 'desk', 'gate_drivers')
FRAMES = 2
#: A board's refusal in words or by its exception code: what a read's state may answer, on any version.
REFUSALS = (DeviceStateError, ModbusException)


@contextlib.contextmanager
def desk():
    """The loads' record in a file of the suite's own, no answer stated in the environment."""
    kept = {name: os.environ.pop(name, None) for name in (loads.ENV, owning.ANSWER_ENV, boot.IMAGE_ENV)}
    with tempfile.TemporaryDirectory() as folder:
        os.environ[loads.ENV] = os.path.join(folder, 'loads.jsonl')
        try:
            yield
        finally:
            for name, value in kept.items():
                os.environ.pop(name, None)
                if value is not None:
                    os.environ[name] = value


def image_of(row):
    """Baseline `row`'s image, built first where it is not built here - the build then told in the table's line,
    its size and CRC beside the pin's."""
    found = baselines.cached(row)
    if found is None:
        found = built.build(row)
        if found is None:
            raise RigError('baseline %s did not build' % row.name)
        print(built.told(row), flush=True)
    return found[1]


def named(image):
    return len(image), zlib.crc32(image)


def opened(url, own_image, unit=1, fallback=False):
    return Coaxial63100(port=url, unit=unit, execution_mode=EMULATED, fallback=fallback, own_image=own_image).open()


def refused(url, own_image, unit=1):
    """The words an open of `url` under `own_image` was refused in, None where it opened; nothing left open."""
    rig = Coaxial63100(port=url, unit=unit, execution_mode=EMULATED, fallback=False, own_image=own_image)
    try:
        rig.open()
        return None
    except RigError as exc:
        return str(exc)
    finally:
        rig.close()


def core(board):
    """{(subsystem, read): what the read of the read-only core came to on `board`} - None answered,
    AbsentError absent on that protocol, REFUSALS refused in the board's own words, or a fault's type by name."""
    found = {}
    for part, read in CORE:
        try:
            getattr(getattr(board, part), read)()
            found[part, read] = None
        except AbsentError:
            found[part, read] = AbsentError
        except REFUSALS:
            found[part, read] = REFUSALS
        except RigError as exc:
            found[part, read] = type(exc).__name__
    return found


def paged(url):
    """{page: 'drawn' or what stopped it} of PAGES opened on `url`, the baseline answer stated."""
    os.environ[owning.ANSWER_ENV] = owning.BASELINE
    found = {}
    try:
        for name in PAGES:
            try:
                found[name] = 'drawn' if page.frame(name, port=url, frames=FRAMES) else 'empty'
            except Exception as exc:        # whatever a page raised is the finding, named
                found[name] = '%s: %s' % (type(exc).__name__, str(exc)[:120])
    finally:
        os.environ.pop(owning.ANSWER_ENV, None)
    return found


def sector0(url, size):
    """The first `size` bytes of flash on the node at `url`, as its emulator reads them."""
    said = protocol_emulator.emulator_for(url).command('sysbus ReadBytes 0x08000000 %d' % size)
    return bytes(int(byte, 16) for byte in re.findall(r'0x([0-9A-Fa-f]{2}),', said))
