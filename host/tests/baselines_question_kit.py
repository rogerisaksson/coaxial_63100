"""The firmware question on Renode, its image and bootloader: each state, a chain, the host from git."""
import contextlib
import io

from baselines_kit import BUS, URL, desk, image_of, named, opened

from coaxial import EMULATED, Coaxial63100
from coaxial.devices import baselines, boot, images, lineage, loads, owning, versions
from coaxial.errors import RigError
from coaxial.node import arm_stage
from tools.emu import protocol_emulator
from tools.target import hosts

#: What a stage is armed with on the emulator, as the stand-in's: past the STO chain and the interlock.
ARMING = {'bypass_sto': True, 'ignore_interlock': True}


def _said(step):
    """(what `step` returned or raised, its stderr)."""
    said = io.StringIO()
    with contextlib.redirect_stderr(said):
        try:
            done = step()
        except RigError as exc:
            done = exc
    return done, said.getvalue()


def _refused(url, own_image):
    """What an open of `url` under `own_image` raised - None where it opened -, nothing left open."""
    rig = Coaxial63100(port=url, unit=1, execution_mode=EMULATED, fallback=False, own_image=own_image)
    try:
        rig.open()
        return None
    except RigError as exc:
        return exc
    finally:
        rig.close()


def _row(name):
    """The baseline called `name`."""
    return next(row for row in baselines.BASELINES if row.name == name)


def _met(unit):
    """The node met last at `unit`."""
    return ([node for node in versions.nodes() if node.unit == unit] or [None])[-1]


def test_the_question_on_renode(report, _names=()):
    """One node on the 2.36 baseline: told yellow, nobody asked, a line saying so and how to update; an armed
    stage asks nothing and loads nothing; yes loads this build and the node is green; then nothing is asked."""
    url, row = URL % 1, _row('2.36')
    path, host = boot.host_image() or (None, b'')
    old = image_of(row)
    with desk():
        try:
            opened(url, row).close()
            asked, heard = [], io.StringIO()
            with contextlib.redirect_stderr(heard):
                rig = opened(url, lambda offer: asked.append(offer))
            node, said = _met(1), heard.getvalue()
            report.check('nobody at the keys: one question offered and not answered, the node yellow, run as it is',
                         len(asked) == 1 and node is not None and node.colour == versions.YELLOW
                         and node.boot is None and rig.baseline == row and rig.image_loaded == (None, False)
                         and rig.board.boot.state()['image'] == named(old), (rig, node))
            report.check('its line: firmware 1.6.0, API 2.36 - an application before MINOR 37 tells no bootloader -, '
                         'yellow, how to update, its own host',
                         all(part in said for part in ('firmware 1.6.0, API 2.36, bootloader unknown',
                                                       'yellow, older', '--image yes', 'its host: --host %s'
                                                       % lineage.short(lineage.newest_alike(row.commit or '') or ''))),
                         said)
            arm_stage(rig, ARMING)
            asked.clear()
            rig.own_image = lambda offer: asked.append(offer) or owning.YES
            done, said = _said(lambda: owning.own_all([rig]))
            rig.own_image = owning.YES
            stated, _said_ = _said(lambda: owning.own_all([rig]))
            report.check('its stage armed: nothing asked, nothing loaded - a stated yes refused in words',
                         rig.gates.is_on() and not asked and done is None and 'a stage armed' in said
                         and isinstance(stated, RigError) and 'nothing is loaded while one is' in str(stated)
                         and rig.board.boot.state()['image'] == named(old), (done, stated))
            rig.gates.off()
            rig.close()
            heard = io.StringIO()
            with contextlib.redirect_stderr(heard):
                rig = opened(url, lambda offer: owning.YES)
            said, node = heard.getvalue(), _met(1)
            report.check('yes: this checkout\'s build loaded, verified, sealed, told green, said in a line',
                         rig.board.boot.state()['image'] == named(host) and rig.image_loaded == (path, True)
                         and node is not None and node.colour == versions.GREEN
                         and 'loaded %s (%d B, crc %08x), sealed, running; was 1.6.0'
                         % ((images.firmware_of(host),) + named(host)) in said
                         and loads.history()[-1]['answer'] == owning.YES, said)
            rig.close()
            asked.clear()
            rig = opened(url, lambda offer: asked.append(offer))
            node = _met(1)
            report.check('green: nothing asked, its bootloader told by the build that tells it',
                         not asked and node is not None and node.colour == versions.GREEN
                         and node.boot == boot.BOOTLOADER, asked)
            rig.close()
        finally:
            protocol_emulator.release(url)


def test_a_chain_on_renode(report, _names=()):
    """Two nodes on one bus, 2.24 and 2.36: one question for both; later's host the one that speaks to both - the
    2.24 host, the 2.36 one being blocked by unit 1 -; yes loads them one by one, each verified, the other kept."""
    url, oldest, newest = BUS, _row('2.24'), _row('2.36')
    path, host = boot.host_image() or (None, b'')
    with desk():
        try:
            emu = protocol_emulator.emulator_for(url)
            emu.held(2)
            opened(url, oldest, 1).close()
            emu.held(2, False)
            opened(url, newest, 2).close()
            rigs = [opened(url, False, unit) for unit in (1, 2)]
            offers = []
            for rig in rigs:
                rig.own_image = lambda offer: offers.append(offer) or owning.NO
            done, _said_ = _said(lambda: owning.own_all(rigs))
            plan = offers[0].plan if offers else None
            blocked = lineage.newest_alike(newest.commit or '') or ''
            report.check('one question over both nodes, both behind', len(offers) == 1
                         and [node.unit for node in offers[0].behind()] == [1, 2], offers)
            report.check('later: the 2.24 host from git, the one host that speaks to both - the 2.36 one speaks its '
                         'own MINOR up, so unit 1 blocks it', plan is not None and plan.offered
                         and plan.commit == lineage.newest_alike(oldest.commit or '')
                         and not lineage.speaks(blocked, (2, 24)) and plan.commit is not None
                         and lineage.speaks(plan.commit, (2, 36)), plan)
            report.check('no: both untouched', isinstance(done, owning.Declined)
                         and [rig.board.boot.state()['image'] for rig in rigs]
                         == [named(image_of(oldest)), named(image_of(newest))], done)
            for rig in rigs:
                rig.own_image = owning.YES
            done, said = _said(lambda: owning.own_all(rigs))
            report.check('yes: unit 1 then unit 2 loaded, each verified and said, both green',
                         done is None and [rig.board.boot.state()['image'] for rig in rigs] == [named(host)] * 2
                         and said.index('unit 1 on') < said.index('unit 2 on')
                         and [_met(unit).colour for unit in (1, 2)] == [versions.GREEN] * 2, said)
            for rig in rigs:
                rig.close()
        finally:
            protocol_emulator.release(url)


def test_later_on_renode(report, _names=()):
    """The 2.36 node answered later: its host laid from git - a worktree, this python where nothing its lock pins is
    off, its image built and proven the node's -, the boards handed to it, the node untouched; that host's own
    terminal run on its own native board; then dropped, the room it took said."""
    url, row = URL % 1, _row('2.36')
    old = image_of(row)
    with desk():
        try:
            opened(url, row).close()
            done, said = _said(lambda: _refused(url, lambda offer: owning.LATER))
            plan = owning.handed()
            report.check('later: the newest commit that builds the node\'s image laid and proven, the boards handed',
                         isinstance(done, owning.Later) and plan is not None and plan.commit is not None
                         and plan.commit == lineage.newest_alike(row.commit or '')
                         and hosts.proven(plan.commit) == named(old)
                         and 'builds %d B, crc %08x' % named(old) in said, (done, said[-400:]))
            rig = opened(url, False)
            held = rig.board.boot.state()['image']
            rig.close()
            report.check('the node untouched: still the image it held', held == named(old)
                         and len(loads.history()) == 1, (held, loads.history()))
            ran = io.StringIO()
            code = hosts.run(plan.commit if plan and plan.commit else 'HEAD', ['imu', '--port', 'native://', '--frames',
                                                                             '2'], told=ran.write)
            report.check('its own terminal runs on its own native board, said before and after',
                         code in (0, 64) and 'runs the boards as they are' in ran.getvalue()
                         and 'ended, code %d' % code in ran.getvalue(), (code, ran.getvalue()))
            dropped = io.StringIO()
            hosts.drop('all', told=dropped.write)
            report.check('dropped: the room it took said, none left', 'MB freed' in dropped.getvalue()
                         and hosts.room() < hosts.MEGABYTE, dropped.getvalue())
        finally:
            hosts.drop('all', told=lambda _words: None)     # a worktree let go of before its folder is
            protocol_emulator.release(url)
