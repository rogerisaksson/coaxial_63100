"""The baselines suite's desk: an emulated node opened under an answer, a baseline's image, a record."""
import contextlib
import os
import re
import tempfile
import zlib

from coaxial import EMULATED, Coaxial63100
from coaxial.devices import baselines, boot, images, loads, owning
from coaxial.errors import AbsentError, DeviceStateError, ModbusException, RigError
from tools.emu import protocol_emulator
from tools.emu.emulator import FAITHFUL_MIPS
from tools.render import page
from tools.target import baselines as built, hosts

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
    """The loads' record and the hosts laid from git in a folder of the suite's own, no answer stated in the
    environment."""
    kept = {name: os.environ.pop(name, None) for name in (loads.ENV, owning.ANSWER_ENV, boot.IMAGE_ENV, hosts.ENV)}
    with tempfile.TemporaryDirectory() as folder:
        os.environ[loads.ENV] = os.path.join(folder, 'loads.jsonl')
        os.environ[hosts.ENV] = os.path.join(folder, 'hosts')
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
    if found is not None:
        return found[1]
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


def _laid(emu, image, folder):
    """`image` laid on the node as a programmer lays one over SWD (tools/target/build_and_flash.py `flash`):
    its sealed store written at the store's base behind the bootloader, the handover slot's magic cleared,
    the part started from reset."""
    path = os.path.join(folder, 'laid.store.bin')
    with open(path, 'wb') as handle:
        handle.write(boot.store_of(image))
    emu.command('sysbus LoadBinary @%s 0x%08X' % (path.replace(os.sep, '/'), boot.STORE_BASE))
    emu.command('sysbus WriteDoubleWord 0x%08X 0' % boot.HAND_AT)
    emu.command('machine Reset')


def _restamped(image):
    """`image` with the last digit of its build stamp another: the same firmware as another build's - an
    image no table knows, as the bench board's was found."""
    found = images.STAMP.search(image)
    at = found.end() - 1 if found else len(image) - 1
    return image[:at] + bytes([image[at] ^ 1]) + image[at + 1:]


def test_a_store_laid_over_swd(report, _names=()):
    """The SWD route's effect, the programmer's own link aside: an image's sealed store laid behind the
    bootloader and the part started runs that image, named and reporting its versions - this checkout's
    build, a baseline's as a rollback, and one no table knows, which the question then meets."""
    url, oldest = URL % 1, baselines.buildable()[0]
    path, host = boot.host_image() or (None, b'')
    old, newest = image_of(oldest), image_of(baselines.newest())
    with desk(), tempfile.TemporaryDirectory() as folder:
        try:
            emu = protocol_emulator.emulator_for(url)
            _laid(emu, host, folder)
            rig = opened(url, True)
            report.check('this checkout\'s build laid in the store and the part started: verified, copied and '
                         'run by the bootloader, named by the application, and the open asks nothing',
                         rig.board.boot.state()['image'] == named(host) and rig.image_loaded == (path, False)
                         and not loads.history(), rig.image_loaded)
            rig.close()
            _laid(emu, old, folder)
            rig = opened(url, owning.BASELINE)
            info = rig.board.version_info
            report.check('a baseline\'s image laid the same way, a rollback over SWD: run, named, reporting its '
                         'versions, kept by the baseline answer',
                         rig.board.boot.state()['image'] == named(old) and rig.baseline == oldest
                         and (info['proto_major'], info['proto_minor']) == tuple(oldest.proto), rig.baseline)
            rig.close()
            other = _restamped(host)
            _laid(emu, other, folder)
            left = refused(url, owning.NO)
            rig = opened(url, owning.BASELINE)
            row = loads.history()[-1] if loads.history() else {'was': {}, 'now': {}}
            report.check('an image no table knows: no leaves it running, baseline loads the newest over it, '
                         'verified and recorded with what it replaced',
                         left is not None and '%08x' % named(other)[1] in left
                         and rig.baseline == baselines.newest()
                         and rig.board.boot.state()['image'] == named(newest)
                         and (row['was'].get('crc'), row['now'].get('name')) == (named(other)[1], baselines.newest().name),
                         (left, row['was'].get('name'), row['now'].get('name')))
            rig.close()
        finally:
            protocol_emulator.release(url)
