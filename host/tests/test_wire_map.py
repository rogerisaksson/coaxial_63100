#!/usr/bin/env python3
"""The revisions' rule held: one definition each, kept maps only appended to, absent ops refused."""
import os
import re
import sys
from pathlib import Path

from board_image_kit import UNIT, Desk, Scene, built, named
from boot_node_kit import CHUNK, image, run

from coaxial.comm import protocol
from coaxial.devices import baselines, boot, images, owning
from coaxial.devices.board import Board
from tools.target import build_and_flash

ROOT = Path(__file__).resolve().parents[2]


def test_the_wire_only_appends(report, node):
    """The version rule held by its tool: this tree's wire is its MINOR's kept map and appends to every older
    one; a break is told; an op newer than a board's protocol is absent in a line, nothing sent."""
    from coaxial.comm.since import FLOOR, SINCE
    from coaxial.errors import AbsentError
    from tools.dev import wire_map
    lines = wire_map.faults()
    report.check('the wire is its kept map\'s and appends to every older MINOR\'s (tools/dev/wire_map.py --check)',
                 not lines, '; '.join(lines)[:300])
    maps = wire_map.kept()
    report.check('a map is kept for every MINOR from the cut to the host\'s own',
                 [held['proto'] for held in maps]
                 == [[protocol.PROTO[0], minor] for minor in range(baselines.OLDEST[1], protocol.PROTO[1] + 1)]
                 and FLOOR == baselines.OLDEST[1], [held['proto'] for held in maps][:3])
    old, new = maps[0], maps[-1]
    report.check('the newest only appends to the oldest', wire_map.breaks(old, new) == [], wire_map.breaks(old, new)[:2])

    def changed(**ops):
        return dict(new, ops=dict(new['ops'], **ops))

    was = new['ops']['THERMAL.14']
    cases = (('an op gone', dict(new, ops={k: v for k, v in new['ops'].items() if k != 'THERMAL.14'}), 'is gone'),
             ('an op\'s number on another name', changed(**{'THERMAL.14': dict(was, name='OTHER')}), 'is OTHER'),
             ('a reply\'s first field another width',
              changed(**{'THERMAL.14': dict(was, shapes=[[was['shapes'][0][0], ['u16']]])}), 'no longer begins'),
             ('a device renumbered', dict(new, devices=dict(new['devices'], THERMAL=9, POWER=8)), 'device THERMAL'),
             ('a function code renumbered', dict(new, codes=dict(new['codes'], ECHO=0x66)), 'function code ECHO'),
             ('a record parameter\'s id on another name', dict(new, cal=['other'] + new['cal'][1:]), 'parameter id 0'))
    for what, broken, word in cases:
        told = wire_map.breaks(new, broken)
        report.check('%s is a break' % what, any(word in line for line in told), told[:2])
    grown = changed(**{'THERMAL.14': dict(was, shapes=[[was['shapes'][0][0], was['shapes'][0][1] + ['u32']]]),
                       'THERMAL.99': {'name': 'NEW', 'shapes': [[[], ['u8']]]}})
    grown = dict(grown, proto=[new['proto'][0], new['proto'][1] + 1], cal=new['cal'] + ['more'])
    told = wire_map.breaks(new, grown)
    report.check('a field appended, an op added, a parameter appended: no break of the wire, and the versions '
                 'that must move with them are named',
                 len(told) == 2 and told[0].startswith('the calibration record\'s parameters changed and CAL_VERSION')
                 and told[1].startswith('the protocol moved and the firmware\'s version'), told)
    report.check('each op is dated by the MINOR whose map first holds it',
                 SINCE[protocol.DEVICE_THERMAL, 14] == 25 and SINCE[protocol.DEVICE_WBC, 0] == 31
                 and SINCE[protocol.DEVICE_BOOT, 10] == FLOOR and len(SINCE) == len(new['ops']))
    scene = Scene(node, proto=(2, 24))
    desk = Desk(node.lib, named(scene.old), scene.says)
    board = Board(desk, unit=UNIT)
    board.probe()
    frames = desk.frames
    try:
        board.thermal._op(14, b'\x00\x00\x00\x00')
        said = None
    except AbsentError as exc:
        said = str(exc)
    report.check('an op newer than the board\'s protocol: absent in one line, nothing sent',
                 said == 'thermal op 14 came with protocol 2.25; unit 3 speaks 2.24 - absent on this board'
                 and desk.frames == frames, said)
    board.boot.state()
    report.check('an op the board\'s protocol has goes out', desk.frames == frames + 1)


def test_one_definition(report, node):
    """The host's protocol is the firmware's, the history's last row; an image states its own versions; the
    board's preset is one rule."""
    header = (ROOT / 'comms' / 'inc' / 'cmd.h').read_text(encoding='utf-8')
    said = tuple(int(n) for part in ('MAJOR', 'MINOR') for n in re.findall(r'#define CMD_PROTO_%s (\d+)U' % part, header))
    report.check('protocol.PROTO is cmd.h\'s CMD_PROTO_MAJOR.MINOR', said == protocol.PROTO, said)
    history = (ROOT / 'docs' / 'PROTOCOL_VERSIONS.md').read_text(encoding='utf-8')
    minors = [int(n) for n in re.findall(r'^\| (\d+) \|', history, re.M)]
    report.check('docs/PROTOCOL_VERSIONS.md\'s last MINOR is the host\'s, none skipped',
                 minors == list(range(1, protocol.PROTO[1] + 1)), minors[-3:])
    report.check('the cut is of this MAJOR and no newer than the host',
                 baselines.OLDEST[0] == protocol.PROTO[0] and baselines.OLDEST <= protocol.PROTO)
    img = built((1, 6, 0), 'Dec 13 2031 23:10:49')
    report.check('an image states its firmware in its header and its stamp in its body',
                 (images.firmware_of(img), images.stamp_of(img)) == ('1.6.0', 'Dec 13 2031 23:10:49')
                 and images.stamp_of(image(8 * CHUNK)) == images.UNKNOWN)
    version = (ROOT / 'comms' / 'inc' / 'version.h').read_text(encoding='utf-8')
    stated = (re.findall(r'FW_VERSION_STRING "([\d.]+)"', version) or [''])[0]
    found = boot.host_image() if not os.environ.get(boot.IMAGE_ENV) else None
    fresh = found is not None and not owning.behind(found[0])
    at = build_and_flash.clock() if fresh else None
    if fresh:
        report.check('this checkout\'s build states version.h\'s firmware, and a stamp',
                     images.firmware_of(found[1]) == stated and images.stamp_of(found[1]) != images.UNKNOWN,
                     '%s %s' % (images.firmware_of(found[1]), images.stamp_of(found[1])))
    if at is not None:
        stamps = [stamp.decode('ascii') for stamp in images.STAMP.findall(found[1])]
        report.check('and one stamp only, at the newest commit of the firmware\'s sources: one commit, one image',
                     stamps == [images.stamp_at(int(at))], (stamps, at))
    if fresh:
        report.check('an open means the board\'s preset where it is built: %s' % baselines.PRESET,
                     found[0].parent.name == baselines.PRESET
                     or not (boot.BUILD / baselines.PRESET / baselines.APP_ELF).exists(), found[0])
    report.check('every baseline is of a protocol this host speaks, oldest first, named once',
                 all(images.spoken(row.proto) for row in baselines.BASELINES)
                 and len({row.name for row in baselines.BASELINES}) == len(baselines.BASELINES))


ROSTER = (test_the_wire_only_appends, test_one_definition)


if __name__ == '__main__':
    sys.exit(run(ROSTER, 'wiremap'))
