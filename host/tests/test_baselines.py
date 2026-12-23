#!/usr/bin/env python3
"""The current host against each baseline's image on Renode: loads, the question's answers, a cut load.

A baseline is built from its commit (tools/target/baselines.py) and loaded through the bootloader onto an emulated
node, blank as a part leaves the line. A group and a Renode each on the relay:

    python -X utf8 tests/test_baselines.py              # every group
    python -X utf8 tests/test_baselines.py 2.24 cut     # those

Skips without Renode or the images, unless COAXIAL_EMULATOR is `required` (CI); a baseline not built here is
built first.
"""
import contextlib
import os
import sys
import tempfile
import zlib

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_wire as wire
from coaxial import EMULATED, Coaxial63100
from coaxial.devices import baselines, boot, loads, owning
from coaxial.devices.board import Board
from coaxial.errors import AbsentError, DeviceStateError, ModbusException, RigError
from tools.dev.focus import run_groups
from tools.dev.job_limit import watchdog
from tools.emu import protocol_emulator
from tools.emu.emulator import BOOT_ELF, ELF, FAITHFUL_MIPS, find_renode
from tools.render import page
from tools.target import baselines as built

#: A limb of blank nodes at the part's own speed, the bootloader's rate on its bus.
URL = 'emulator://?nodes=%d&boot=1&mpu=1&mips=' + str(FAITHFUL_MIPS)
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
#: The relay's word for a group left to a job of its own.
BUT = '--but='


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
    """Baseline `row`'s image, built first where it is not built here."""
    found = baselines.cached(row) or built.build(row)
    if found is None:
        raise RigError('baseline %s did not build' % row.name)
    return found[1]


def named(image):
    return len(image), zlib.crc32(image)


def opened(url, own_image, unit=1):
    return Coaxial63100(port=url, unit=unit, execution_mode=EMULATED, fallback=False, own_image=own_image).open()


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


def against(row):
    """The group of baseline `row`: loaded onto a blank node, run in its terms, replaced by the current build
    on a yes, and put back."""
    def test(report, _names=()):
        url, old = URL % 1, image_of(row)
        host_path, host = boot.host_image() or (None, b'')
        with desk():
            try:
                rig = opened(url, row)
                state, info = rig.board.boot.state(), rig.board.version_info
                report.check('baseline %s on a blank node: loaded through the bootloader, verified by size and CRC, '
                             'reporting its versions' % row.name,
                             state['image'] == named(old) and rig.baseline == row
                             and (info['proto_major'], info['proto_minor']) == tuple(row.proto)
                             and info['firmware'] == row.firmware,
                             '%s %s.%s %s' % (state['image'], info['proto_major'], info['proto_minor'], info['firmware']))
                was = core(rig.board)
                rig.close()
                rig = opened(url, owning.BASELINE)
                report.check('the baseline answer on a board holding one: nothing programmed, run in its terms',
                             rig.baseline == row and rig.image_loaded == (None, False)
                             and rig.board.boot.state()['image'] == named(old) and len(loads.history()) == 1,
                             '%s %s' % (rig.baseline, rig.image_loaded))
                rig.close()
                pages = paged(url)
                report.check('the pages open on baseline %s: %s' % (row.name, ', '.join(PAGES)),
                             all(said == 'drawn' for said in pages.values()), pages)
                rig = opened(url, owning.YES)
                now = core(rig.board)
                report.check('yes: the current build loaded over the baseline, verified, running',
                             rig.board.boot.state()['image'] == named(host) and rig.image_loaded == (host_path, True)
                             and rig.baseline is None, rig.image_loaded)
                wrong = {key: (was[key], now[key]) for key in now if isinstance(was[key], str)}
                absent = sorted('%s.%s' % key for key in was
                                if was[key] is AbsentError and now[key] is not AbsentError)
                report.check('the read-only core on baseline %s: every read answered, refused in the board\'s '
                             'words, or absent in a line - never a wrong read (%d absent: %s)'
                             % (row.name, len(absent), ', '.join(absent) or 'none'),
                             not wrong and all(now[key] in (None, REFUSALS) for key in now), wrong or
                             {key: said for key, said in now.items() if said not in (None, REFUSALS)})
                rig.close()
                rig = opened(url, row)
                rows = loads.history()
                report.check('going back: baseline %s put on the board again by the same verified path, each load '
                             'recorded with what it replaced' % row.name,
                             rig.board.boot.state()['image'] == named(old) and rig.baseline == row
                             and [r['answer'] for r in rows] == [owning.BASELINE, owning.YES, owning.BASELINE]
                             and (rows[1]['was']['crc'], rows[2]['was']['crc']) == (named(old)[1], named(host)[1])
                             and rows[0]['was']['name'] == 'blank', [(r['answer'], r['was']['crc']) for r in rows])
                rig.close()
            finally:
                protocol_emulator.release(url)
    return test


def _stream(transport, image, share):
    """A load of `image` begun on the node in its bootloader on `transport` and cut after `share` of its
    chunks: held, assigned unit 1, erased, streamed that far, the master gone."""
    blank = Board(transport, unit=boot.BLANK_UNIT).boot
    blank.hold(1)
    node = blank.who()
    if node is None:
        raise RigError('no node waits blank in its bootloader: the stay was not taken')
    blank.assign(node['uid'], 1, 1, terminate=True)
    unit = Board(transport, unit=1).boot
    unit.erase(node['type'], image)
    chunks = boot.chunks_of(image)
    for index, piece in enumerate(chunks[:int(len(chunks) * share)]):
        unit.chunk(index, piece)
    return unit.state(), len(unit.missing())


def _cut(transport, image, share=0.5):
    """A load of `image` onto the node running at unit 1 on `transport` begun and cut at `share` of its
    chunks (`_stream`): (the node's state, how many chunks it misses, the application's rate)."""
    Board(transport, unit=1).boot.stay()
    transport.sleep(boot.STAY_S)
    app_baud = boot.to_bootloader(transport)
    return _stream(transport, image, share) + (app_baud,)


def test_a_cut_load(report, _names=()):
    """A load cut midway: the node holds half an image and runs nothing of it; a reset runs the image before
    out of the store; the next open finds a node the cut left waiting and puts it back, nothing streamed;
    and the bootloader takes the next load whole."""
    url, old = URL % 1, image_of(baselines.newest())
    _path, host = boot.host_image() or (None, b'')
    with desk():
        try:
            rig = opened(url, baselines.newest())
            running, transport = rig.board.boot.state()['image'], rig.board.transport
            state, missing, app_baud = _cut(transport, host)
            report.check('a load cut at half its chunks: the node is in its bootloader, the image not valid, the '
                         'missing half named',
                         running == named(old) and not state['valid'] and state['state'] == 'erased'
                         and missing == len(boot.chunks_of(host)) - len(boot.chunks_of(host)) // 2,
                         '%s, %d missing' % (state['state'], missing))
            try:
                Board(transport, unit=1).boot.seal(True)
                sealed = 'sealed'
            except RigError as exc:
                sealed = str(exc)
            report.check('half an image is not sealed: the store keeps the image before', sealed != 'sealed', sealed)
            protocol_emulator.emulator_for(url).command('machine Reset')
            transport.set_baud(app_baud)
            back = boot.answering(transport, 1, named(old), app_baud)
            report.check('a reset on the torn load: RAM fails its CRC, the store\'s image is copied and runs',
                         back['image'] == named(old) and back['valid'], back['image'])
            _cut(transport, host)
            rig.close()
            rig = opened(url, owning.BASELINE)
            transport = rig.board.transport
            report.check('the next open on a node a cut load left waiting: put back on the image before out of '
                         'its store, nothing loaded or recorded, and asked about as on any board',
                         rig.board.boot.state()['image'] == named(old) and rig.baseline == baselines.newest()
                         and rig.image_loaded == (None, False) and len(loads.history()) == 1,
                         '%s %s' % (rig.image_loaded, len(loads.history())))
            _cut(transport, host)
            after = boot.from_bootloader(transport, host, 1, 1, 1, app_baud=app_baud)
            report.check('the bootloader takes the next load whole: verified, and the application names it',
                         after['image'] == named(host) and after['valid'], after['image'])
            rig.close()
        finally:
            protocol_emulator.release(url)


RENODE = {'2.24': 1, '2.36': 1, 'cut': 1}
GROUPS = {row.name: against(row) for row in baselines.buildable()}
GROUPS.update(cut=test_a_cut_load)


def _limit(width):
    """s a group runs at most: the whole suite's limit at this host's pace, `width` at once (`runner.limit`)."""
    from tools.dev import background, machine_detector, runner
    return runner.limit(os.path.basename(__file__), machine_detector.paced(min(width, background.cores())))


def main(argv=None):
    names = list(sys.argv[1:] if argv is None else argv)
    # The relay sends each group that starts a Renode as a job of its own, and the rest without them (--but=).
    but = {name[len(BUT):] for name in names if name.startswith(BUT)}
    groups = [name for name in names if not name.startswith(BUT)] or [g for g in GROUPS if g not in but]
    unknown = [g for g in groups if g not in GROUPS]
    if unknown:
        sys.exit('no group %s: %s' % (', '.join(unknown), ', '.join(GROUPS)))
    if not groups:
        print('\n0 passed, 0 failed')
        return 0
    if find_renode() is None or not (os.path.exists(ELF) and os.path.exists(BOOT_ELF)):
        required = os.environ.get('COAXIAL_EMULATOR') == 'required'
        print('no Renode or no images (%s, %s): the baselines run on the emulator' % (ELF, BOOT_ELF))
        print('\n0 passed, %d failed' % int(required))
        return int(required)
    if len(groups) > 1:
        return run_groups(__file__, groups, _limit(len(groups)))
    watchdog(lambda: _limit(1))
    report = wire.Report()
    print('\n-- %s --' % groups[0])
    GROUPS[groups[0]](report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
