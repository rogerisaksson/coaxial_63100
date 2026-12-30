"""The firmware question on the C bootloader: green, an armed stage, a chain, the host that matches."""
import contextlib
import io
import types

from board_image_kit import UNIT, Desk, Scene, named, record

from coaxial import Coaxial63100
from coaxial.comm import protocol
from coaxial.comm.session import Origin
from coaxial.devices import answers, baselines, boot, images, lineage, owning, versions
from coaxial.devices.board import Board
from coaxial.errors import RigError
from terminal.ui import told
from tools.target import hosts
from tools.target.build_and_flash import clock, find_cube_cmake, toolchain_path

#: The words a node that takes no load answers stay with.
STEADFAST = b'this node takes no image: it stays as it is'


class Steadfast(Desk):
    """A node of the chain that answers its records and refuses stay in words: a load that cannot begin."""

    def _app(self, unit, payload):
        if unit == self.unit and payload[:2] == b'\x0b\x0c':
            return bytes([0, len(STEADFAST)]) + STEADFAST
        return super()._app(unit, payload)


def _rig(desk, unit, own_image):
    rig = Coaxial63100(port='COM9', unit=unit, own_image=own_image)
    rig.session = types.SimpleNamespace(attached=Board(desk, unit=unit), close=lambda: None)
    rig._origin = Origin(True, 'COM9', 115200, None, 'COM9', 'debug probe', unit)
    return rig


def _chain(scene, desks, own_image):
    """(rigs, refusal or None, stderr) of the step on a chain of `desks` at once, this checkout's build `scene.host`."""
    rigs = [_rig(desk, desk.unit, own_image) for desk in desks]
    kept, boot.host_image = boot.host_image, lambda: ('build/Release/coaxial_63100.elf', scene.host)
    said, refused = io.StringIO(), None
    try:
        with contextlib.redirect_stderr(said):
            owning.own_all(rigs)
    except RigError as exc:
        refused = exc
    finally:
        boot.host_image = kept
    return rigs, refused, said.getvalue()


def test_green_is_told_and_asked_nothing(report, node):
    """A board running this checkout's build: nothing asked, told green, the band saying so beside this host."""
    scene = Scene(node)
    scene.old = scene.host
    with record():
        asked = []
        rig, desk, refused, said = scene.asked(lambda offer: asked.append(offer) or owning.NO)
        met = versions.nodes('COM9')
        chips = str(told.chips('COM9'))
    report.check('green: nothing asked, nothing said, the build left running as itself',
                 refused is None and not asked and not said and rig.image_loaded is not None
                 and rig.image_loaded[1] is False
                 and desk.running == named(scene.host), (refused, said))
    report.check('told green, the latest, with its bootloader\'s version',
                 [(node.unit, node.colour, node.boot) for node in met] == [(UNIT, versions.GREEN, boot.BOOTLOADER)],
                 met)
    own = versions.host()
    report.check('the band: this host\'s version and API, then the node\'s, each in its colour',
                 'HOST %s %d.%d' % ((own.version,) + protocol.PROTO) in chips
                 and 'U3 1.7.0 %d.%d B%d' % (protocol.PROTO + (boot.BOOTLOADER,)) in chips
                 and [colour for _w, colour in versions.chips('COM9')] == [versions.GREEN] * 2, chips)


def test_an_armed_stage_asks_nothing(report, node):
    """A stage armed: nothing asked and nothing loaded, a line a node - yellow opened as it stands, red refused."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    with record():
        asked = []
        rig, desk, refused, said = scene.asked(lambda offer: asked.append(offer) or owning.YES, armed=True)
        report.check('armed: the question not asked, the board opened as it stands, the line saying why',
                     refused is None and not asked and desk.running == named(scene.old) and desk.in_app
                     and 'a stage armed or unread - nothing asked' in said and 'coaxial: unit 3 on COM9' in said,
                     (refused, said))
        rig, desk, refused, said = scene.asked(owning.YES, armed=True)
        report.check('yes stated with a stage armed: refused, nothing loaded',
                     refused is not None and 'nothing is loaded while one is' in str(refused)
                     and desk.running == named(scene.old) and desk.chunks == 0, refused)
        scene = Scene(node, proto=(1, 40))
        _rig_, desk, refused, said = scene.asked(True, armed=True)
        report.check('a red node with its stage armed: refused in words, nothing speaks to it',
                     isinstance(refused, owning.Unanswered) and 'red' in str(refused) and desk.in_app, refused)


def test_a_chain_is_asked_once(report, node):
    """A chain: one question over every node, the nodes behind loaded one by one, stopped at the first that fails
    with the rest left as they were and said; later runs the chain as it is where this host speaks to every node."""
    boot.STAY_S, boot.GO_S = 0.0, 1.0
    scene = Scene(node)
    with record():
        behind = Desk(node.lib, named(scene.old), scene.says)
        current = Desk(node.lib, named(scene.host), scene.says, unit=4)
        offers = []
        rigs, refused, said = _chain(scene, [behind, current], lambda offer: offers.append(offer) or owning.YES)
        report.check('one question for the chain: both nodes shown, only unit 3 behind',
                     len(offers) == 1 and [row[0] for row in offers[0].rows()] == ['THIS HOST', 'UNIT 3  COM9',
                                                                                    'UNIT 4  COM9']
                     and [node_.unit for node_ in offers[0].behind()] == [UNIT], offers)
        report.check('yes: unit 3 loaded and told green, unit 4 never asked to stay, the load said in a line',
                     refused is None and behind.running == named(scene.host) and current.chunks == 0
                     and current.in_app and 'coaxial: unit 3 on COM9: loaded 1.7.0' in said
                     and [n.colour for n in versions.nodes('COM9')] == [versions.GREEN] * 2, (refused, said))
        offers.clear()
        behind = Desk(node.lib, named(scene.old), scene.says)
        rigs, refused, said = _chain(scene, [behind, current], lambda offer: offers.append(offer) or owning.LATER)
        report.check('later on a chain where a node runs this build: this host speaks to both, the chain run as it '
                     'is, nothing loaded', refused is None and offers and offers[0].plan.commit is None
                     and offers[0].plan.offered and behind.running == named(scene.old) and behind.chunks == 0
                     and rigs[0].image_loaded == (None, False), (refused, offers[0].plan if offers else None))
        first = Steadfast(node.lib, named(scene.old), scene.says, unit=2)
        behind = Desk(node.lib, named(scene.old), scene.says)
        rigs, refused, said = _chain(scene, [behind, first], owning.YES)
        report.check('a load that fails stops the update there: unit 2 refused in its own words, unit 3 left as it '
                     'was and said so, nothing streamed to either',
                     refused is not None and STEADFAST.decode() in str(refused)
                     and 'unit 3 left as it was' in str(refused) and behind.running == named(scene.old)
                     and behind.chunks == 0 and first.chunks == 0, refused)


def _clock(commit):
    """The build stamp's clock at `commit`, s: its firmware's newest commit's (`build_and_flash.clock`)."""
    return int(clock(commit) or 0)


def test_later_names_the_host_that_matches(report, node):
    """Later's host: the newest commit on HEAD's first-parent line that builds the board's image, found by the
    baselines' table or the stamp, its laying's cost in plain view; another branch's image, the commit that built it."""
    row = next(held for held in baselines.BASELINES if held.name == '2.36')
    found = baselines.cached(row)
    if found is None:
        report.check('baseline 2.36 is not built here: %s' % answers.BUILDS_BASELINE % row.name, True)
        return
    scene = Scene(node, proto=row.proto, firmware=(1, 6, 0), stamp=images.stamp_at(_clock(row.commit)))
    scene.old, scene.row = found[1], row
    scene.says = {named(scene.host): scene.says[named(scene.host)],
                  named(scene.old): (row.proto, (1, 6, 0), images.stamp_of(found[1]))}
    with record():
        offers = []
        scene.asked(lambda offer: offers.append(offer) or owning.NO)
        plan = offers[0].plan if offers else None
        newest = lineage.newest_alike(row.commit or '') or ''
        later = [what for answer, _key, _name, what in offers[0].answers() if answer == owning.LATER] if offers else []
    report.check('the 2.36 board: later runs the newest commit of the line that builds its image, not the pin\'s own',
                 plan is not None and plan.offered and plan.commit == newest != ''
                 and lineage.newest_alike(newest) == newest and plan.version == '1.6.0', plan)
    report.check('its words name the host and what laying it costs on disk',
                 later and 'host 1.6.0 from git %s' % lineage.short(newest) in later[0]
                 and ' MB), its python and its build laid first; the hosts laid here take 0 MB' in later[0], later)
    report.check('the commit\'s own files state its window: no OLDEST before the image question, its own MINOR then',
                 lineage.window(newest) == (2, (2, 36)) and lineage.speaks(newest, (2, 37))
                 and not lineage.speaks(newest, (2, 24)), lineage.window(newest))
    if find_cube_cmake(toolchain_path()) is None:
        report.check('no firmware toolchain here to lay the host from git by: later\'s laying is not proven here', True)
    else:
        with record():
            _rig, desk, refused, said = scene.asked(owning.LATER)
            plan = owning.handed()
            built = hosts.proven(newest)
            hosts.drop('all', told=lambda _words: None)     # its worktree let go of before its folder is
        report.check('later: its host laid from git - a worktree, a python, its build - and proven the board\'s '
                     'image, the boards handed to it, the board untouched',
                     isinstance(refused, owning.Later) and plan is not None and plan.commit == newest
                     and built == named(scene.old) and desk.running == named(scene.old) and desk.chunks == 0
                     and 'builds %d B, crc %08x' % named(scene.old) in said, (refused, said[-300:]))
    refs = (lineage._git('for-each-ref', '--no-merged', 'HEAD', '--format=%(objectname)') or '').split()
    off = [(ref, states) for ref in refs for states in [lineage.versions(ref)]
           if states is not None and lineage.newest_alike(ref) is None][:1]
    held = None
    for ref, states in off:
        held = lineage.host_for(images.Image(states.firmware, states.proto, images.stamp_at(_clock(ref)),
                                             baselines.PRESET, images.UNKNOWN, 1, 1, images.UNKNOWN))
    report.check('an image of a commit off HEAD\'s line (another branch\'s, where this repository holds one): the '
                 'commit that built it, found by its stamp over every ref',
                 not off or (isinstance(held, lineage.Match) and not held.on_line and held.how == lineage.STAMP
                             and held.commit == held.built_by), held)


def test_another_build_is_reported_as_itself(report, node):
    """A board running another build than this checkout's - firmware 1.8.0, protocol 2.38, an image of its own - is
    told as itself: its own version record, image and colour on every line and band, never this host's or the
    build's, and nothing in its record or its rig names this checkout's build as the one it runs."""
    newer = (1, 8, 0)
    scene = Scene(node, proto=(protocol.PROTO[0], protocol.PROTO[1] + 1), firmware=newer, stamp='Dec 24 2031 08:00:00')
    with record():
        rig, desk, refused, said = scene.asked(True)
        met = versions.nodes('COM9')
        chips = versions.chips('COM9')
    info = rig.board.version_info
    told_ = met[-1] if met else None
    report.check('the board\'s own record: firmware 1.8.0 and its protocol, as the board says them',
                 refused is None and info is not None and info['firmware'] == '1.8.0'
                 and (info['proto_major'], info['proto_minor']) == (protocol.PROTO[0], protocol.PROTO[1] + 1), info)
    report.check('told as itself: its firmware, protocol, size and CRC, yellow and newer than this host',
                 told_ is not None and (told_.image.firmware, tuple(told_.image.proto or ()),
                                        told_.image.size, told_.image.crc)
                 == ('1.8.0', (protocol.PROTO[0], protocol.PROTO[1] + 1)) + named(scene.old)
                 and told_.colour == versions.YELLOW and told_.why.startswith('newer'), told_)
    report.check('the band and the line name the board\'s versions, the host\'s its own',
                 ('U3 1.8.0 %d.%d B%d' % (protocol.PROTO[0], protocol.PROTO[1] + 1, boot.BOOTLOADER), versions.YELLOW)
                 in chips and chips[0][1] == versions.GREEN and 'firmware 1.8.0, API %d.%d'
                 % (protocol.PROTO[0], protocol.PROTO[1] + 1) in said, (chips, said))
    report.check('its rig names no build as the image it runs: run as it stands, nothing loaded',
                 rig.image_loaded == (None, False) and desk.running == named(scene.old) and desk.chunks == 0,
                 rig.image_loaded)
