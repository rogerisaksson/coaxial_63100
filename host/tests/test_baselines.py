#!/usr/bin/env python3
"""The host against each baseline's image on Renode: loads, a cut load, a bus, a store laid over SWD.

A baseline is built from its commit (tools/target/baselines.py) and loaded through the bootloader onto an emulated
node, blank as a part leaves the line. A group and a Renode each on the relay:

    python -X utf8 tests/test_baselines.py              # every group
    python -X utf8 tests/test_baselines.py 2.24 cut     # those

Skips without Renode or the images, unless COAXIAL_EMULATOR is `required` (CI); a baseline not built here is
built first.
"""
import contextlib
import io
import os
import re
import struct
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_wire as wire
from baselines_kit import BUS, PAGES, REFUSALS, URL, core, desk, image_of, named, opened, paged, refused, sector0
from coaxial.devices import baselines, boot, images, loads, owning
from coaxial.comm.transport import Transport
from coaxial.devices.board import Board
from coaxial.devices.master import Master, TransportSegment, enumerate_blank
from coaxial.errors import AbsentError, RigError
from machine.rig import links
from tools.dev import suites
from tools.dev.focus import run_groups
from tools.dev.job_limit import watchdog
from tools.emu import protocol_emulator
from tools.emu.emulator import BOOT_ELF, ELF, find_renode
from tools.target import baselines as built, build_and_flash

#: The relay's word for a group left to a job of its own.
BUT = '--but='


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
                laid = build_and_flash.flash_of(BOOT_ELF)
                held = sector0(url, len(laid))
                report.check('sector 0 after two loads that wrote the store: the bootloader as laid, every byte',
                             len(laid) > 0 and held == laid, '%d of %d B read' % (len(held), len(laid)))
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
            rig = opened(url, owning.BASELINE, fallback=True)
            transport = rig.board.transport
            report.check('the next open on a node a cut load left waiting, a fallback allowed: put back on the '
                         'image before out of its store, nothing loaded or recorded, asked about as on any '
                         'board - never the stand-in',
                         not rig.simulated and rig.board.boot.state()['image'] == named(old)
                         and rig.baseline == baselines.newest() and rig.image_loaded == (None, False)
                         and len(loads.history()) == 1, '%s %s' % (rig.image_loaded, len(loads.history())))
            Board(transport, unit=1).boot.stay()
            transport.sleep(boot.STAY_S)
            rig.close()
            rig = opened(url, owning.BASELINE, fallback=True)
            transport = rig.board.transport
            report.check('a node a stay left blank, its master gone before it gave a unit: given its unit and run '
                         'again on the image it names, nothing streamed or recorded - never the stand-in',
                         not rig.simulated and rig.board.boot.state()['image'] == named(old)
                         and rig.baseline == baselines.newest() and len(loads.history()) == 1,
                         '%s %s' % (rig.simulated, len(loads.history())))
            _cut(transport, host)
            after = boot.from_bootloader(transport, host, 1, 1, 1, app_baud=app_baud)
            report.check('the bootloader takes the next load whole: verified, and the application names it',
                         after['image'] == named(host) and after['valid'], after['image'])
            rig.close()
        finally:
            protocol_emulator.release(url)


def _served(board):
    """How many frames the application behind `board` has served on its RS485 ports since its reset."""
    return sum(board.link.state(port=port)['server_message'] for port in (1, 2))


def test_a_bus_of_two(report, _names=()):
    """Two nodes on one bus, powered up one at a time - blank nodes share unit 247, and two at once cannot
    be told apart behind this bootloader (docs/BOOT.md) -, each loaded alone and given its unit; then unit 1
    reloaded by the question's yes while unit 2 runs: addressed by its unit, the other never reset."""
    url, oldest = BUS, baselines.buildable()[0]
    path, host = boot.host_image() or (None, b'')
    old = image_of(oldest)
    with desk():
        try:
            emu = protocol_emulator.emulator_for(url)
            emu.held(2)
            opened(url, oldest, 1).close()
            emu.held(2, False)
            second = opened(url, oldest, 2)
            first = opened(url, owning.BASELINE, 1)
            report.check('two nodes on one bus, each loaded alone at the blank unit and given its own: both run '
                         'the baseline, each answering at its unit',
                         first.board.boot.state()['image'] == named(old) == second.board.boot.state()['image']
                         and (first.board.boot.state()['unit'], second.board.boot.state()['unit']) == (1, 2)
                         and [row['unit'] for row in loads.history()] == [1, 2], loads.history())
            first.close()
            before = _served(second.board)
            first = opened(url, owning.YES, 1)
            after = _served(second.board)
            report.check('unit 1 reloaded by the question\'s yes on the running bus: this checkout\'s build on it, '
                         'verified, recorded',
                         first.board.boot.state()['image'] == named(host) and first.image_loaded == (path, True)
                         and loads.history()[-1]['unit'] == 1, first.image_loaded)
            report.check('unit 2 undisturbed: its image kept, never reset - the frames it served counted on',
                         second.board.boot.state()['image'] == named(old) and after > before > 0, (before, after))
            first.close()
            second.close()
        finally:
            protocol_emulator.release(url)


def test_two_blank_nodes(report, _names=()):
    """Two blank nodes on one bus at once, behind a bootloader that sends no exception from the blank unit:
    told apart by their uids, assigned off a table, loaded in one stream, sealed - and both applications
    answer, each telling the bootloader's version as the slot handed it over."""
    path, host = boot.host_image() or (None, b'')
    type_ = struct.unpack_from('<I', host, boot.HEADER + 12)[0]
    with desk():
        try:
            transport = Transport(BUS, links.BAUD)
            app_baud = boot.to_bootloader(transport)
            segment = TransportSegment(transport)
            blank = segment.blank()
            blank.hold(1)
            nodes = enumerate_blank(blank)
            uids = [node['uid'] for node in nodes]
            report.check('two blank nodes at once are told apart by their uids', len(set(uids)) == 2, uids)
            table = {uid: {'unit': at + 1, 'position': at + 1, 'type': type_, 'terminate': at == 1}
                     for at, uid in enumerate(uids)}
            states = Master(segment, table, {type_: host}, {}, persist=True).run(nodes)
            report.check('assigned off the table, loaded in one stream, both sealed: the image named, the '
                         'bootloader\'s version told',
                         sorted(states) == [1, 2] and all((state['state'], state['image'], state['boot'])
                                                          == ('sealed', named(host), boot.BOOTLOADER)
                                                          for state in states.values()), states)
            transport.set_baud(app_baud)
            transport.close()
            rigs = [opened(BUS, True, unit) for unit in (1, 2)]
            told = [rig.board.boot.state() for rig in rigs]
            report.check('both applications answer at their units on that image, the open asking nothing, the '
                         'bootloader\'s version handed over in the slot',
                         [state['unit'] for state in told] == [1, 2]
                         and all((state['image'], state['boot']) == (named(host), boot.BOOTLOADER) for state in told)
                         and all(rig.image_loaded == (path, False) for rig in rigs), told)
            for rig in rigs:
                rig.close()
        finally:
            protocol_emulator.release(BUS)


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


def _gate_steps():
    """The gate's steps that run this suite, each its text less its comments - one that names the suite runs
    nothing; none where the workflow runs it nowhere."""
    path = baselines.ROOT / '.github' / 'workflows' / 'gate.yml'
    text = re.sub(r'(?m)^ *#.*\n', '', path.read_text(encoding='utf-8')) if path.exists() else ''
    return [step for step in re.split(r'(?m)^      - ', text) if os.path.basename(__file__) in step]


def test_the_table(report, _names=()):
    """No emulator asked: every group that starts one says so to the relay, and a load over SWD is recorded
    as the baseline its image is, with the image the store's seal named before."""
    report.check('every group but this asks the relay for its Renode, and the relay reads what the suite says',
                 set(RENODE) == set(GROUPS) - set(APART) and suites.asked(__file__) == RENODE, sorted(RENODE))
    steps = _gate_steps()
    fetched = [full for step in steps for line in step.splitlines() if 'git fetch' in line
               for full in re.findall(r'\b[0-9a-f]{40}\b', line)]
    asked = [word for step in steps for words in re.findall(os.path.basename(__file__) + r'((?: [\w.]+(?=\s|$))*)', step)
             for word in words.split()]
    report.check('where the gate runs this suite it names groups the suite has, and fetches no commit but one the '
                 'table pins (%d steps)' % len(steps),
                 all(word in GROUPS for word in asked)
                 and all(any(full.startswith(row.commit) for row in baselines.buildable()) for full in fetched),
                 (asked, fetched))
    with desk():
        for row in baselines.buildable():
            found = baselines.cached(row)
            if found is None:
                # building an old image is the baseline's own group's work (image_of): this group runs anywhere
                report.skip('baseline %s flashed over SWD is recorded as that baseline' % row.name,
                            'its image is not built here - the %s group builds it' % row.name)
                continue
            with contextlib.redirect_stdout(io.StringIO()) as said:
                build_and_flash._recorded(found[0], found[1], (row.size + 16, 0x23d34967))
            last = loads.history()[-1]
            report.check('baseline %s flashed over SWD is recorded as that baseline, by the route, with the image '
                         'the seal named before' % row.name,
                         (last['route'], last['now']['name'], last['now']['commit']) == (loads.SWD, row.name, row.commit)
                         and last['was']['size'] == row.size + 16 and row.name in said.getvalue(), last)
        with contextlib.redirect_stdout(io.StringIO()) as said:
            built.main(['--loads'])
        report.check('the record is told a line a load: when, the answer, the route, what was replaced by what',
                     len(said.getvalue().splitlines()) == len(loads.history())
                     and all(loads.SWD in line for line in said.getvalue().splitlines()), said.getvalue()[:200])


RENODE = {'2.24': 1, '2.36': 1, 'cut': 1, 'bus': 2, 'blank': 2, 'swd': 1}
GROUPS = {row.name: against(row) for row in baselines.buildable()}
GROUPS.update(cut=test_a_cut_load, bus=test_a_bus_of_two, blank=test_two_blank_nodes, swd=test_a_store_laid_over_swd,
              table=test_the_table)
#: The groups that start no emulator: run wherever the suite is, Renode there or not.
APART = ('table',)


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
        groups = [g for g in groups if g in APART and not required]
        if not groups:
            print('\n0 passed, %d failed' % int(required))
            return int(required)
    if len(groups) > 1:
        return run_groups(__file__, groups, _limit(len(groups)))
    watchdog(lambda: _limit(1))
    report = wire.Report()
    print('\n-- %s --' % groups[0])
    GROUPS[groups[0]](report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
