#!/usr/bin/env python3
"""The machines walked whole: every word told in every state they come to.

The board, its stand-in, a live run, the rig, the records' reader, the page's writer, the broker's drain and a
process beside the loop."""
import ast
import os
import sys

from gynoid_kit import Report
from tools import REPO
from tools.dev import machines, readme
from tools.dev.focus import chosen
from tools.dev.machines_rows import WAITING, WALKED
from walked_ahead_kit import TESTS as AHEAD
from walked_aside_kit import TESTS as ASIDE
from walked_board_kit import TESTS as BOARD
from walked_camera_kit import TESTS as CAMERA
from walked_capsule_kit import TESTS as CAPSULE
from walked_choice_kit import TESTS as CHOICE
from walked_client_kit import TESTS as CLIENT
from walked_clients_kit import TESTS as CLIENTS
from walked_cloth_kit import TESTS as CLOTH
from walked_craft_kit import TESTS as CRAFT
from walked_crew_kit import TESTS as CREW
from walked_flight_kit import TESTS as FLIGHT
from walked_frames_kit import TESTS as FRAMES
from walked_gaze_kit import TESTS as GAZE
from walked_held_kit import TESTS as HELD
from walked_kit import Machine, twinned, walked
from walked_limb_kit import TESTS as LIMB
from walked_identifier_kit import TESTS as JUDGE
from walked_introspect_kit import TESTS as TELEMETRY
from walked_keys_kit import TESTS as KEYS
from walked_live_kit import TESTS as LIVE
from walked_mouse_kit import TESTS as MOUSE
from walked_part_kit import TESTS as PART
from walked_phosphor_kit import TESTS as PHOSPHOR
from walked_plane_kit import TESTS as PLANE
from walked_planner_kit import TESTS as PLANNER
from walked_pool_kit import TESTS as POOL
from walked_prompt_kit import TESTS as PROMPT
from walked_rate_kit import TESTS as RATE
from walked_reader_kit import TESTS as READER
from walked_rig_kit import TESTS as RIG
from walked_ring_kit import TESTS as RING
from walked_rotor_kit import TESTS as ROTOR
from walked_scanner_kit import TESTS as SCANNER
from walked_scope_kit import TESTS as SCOPE
from walked_screen_kit import TESTS as SCREEN
from walked_server_kit import TESTS as SERVER
from walked_spare_kit import TESTS as SPARE
from walked_stand_kit import TESTS as STAND
from walked_placing_kit import TESTS as PLACING
from walked_soled_kit import TESTS as SOLED
from walked_steer_kit import TESTS as STEER
from walked_stream_kit import TESTS as STREAM
from walked_thermal_kit import TESTS as THERMAL
from walked_told_kit import TESTS as TOLD
from walked_twins_kit import TESTS as TWINS
from walked_vision_kit import TESTS as VISION
from walked_wire_kit import TESTS as WIRE
from walked_worn_kit import TESTS as WORN
from walked_writer_kit import TESTS as WRITER

#: The levels of a lamp: bright as it is lit, dimmed once.
BRIGHT, DIMMED = 2, 1


class Lamp(Machine):

    """A lamp and its dimmer, sound; `wrong` one law it breaks."""

    WORDS = {word: (lambda word: lambda lamp: lamp.told(word))(word) for word in ('on', 'off', 'dim')}
    ONCE = ('on', 'off', 'dim')
    SAME = (('on', 'lit'),)
    STANDS = (('dark, and at a level', lambda s: s['on'] or not s['level']),)
    AFTER = {'dim': (('dimmed, and as bright', lambda _was, now, no: no is not None or now['level'] == DIMMED),)}
    HOME, REST = ('off',), ('on', 'lit', 'level', 'worn')

    def __init__(self, wrong=''):
        self.wrong = wrong
        self.load((False, False, 0, False))

    def told(self, word):
        """`word` told the lamp: its no, None where taken."""
        if word == 'dim' and not self.on:
            self.worn = self.worn or self.wrong == 'refused'
            return 'no light to dim'
        if word == 'dim':
            self.level = BRIGHT if self.wrong == 'after' else DIMMED
        elif word == 'on':
            self.level = min(BRIGHT, self.level + 1) if self.wrong == 'twice' else BRIGHT
            self.worn = self.worn or self.wrong == 'home'
        else:
            self.level = self.level if self.wrong == 'stands' else 0
        if word != 'dim':
            self.on, self.lit = word == 'on', word == 'on' or (self.lit and self.wrong == 'agree')
        return None

    def state(self):
        return {'on': self.on, 'lit': self.lit, 'level': self.level, 'worn': self.worn}

    def save(self):
        return self.on, self.lit, self.level, self.worn

    def load(self, kept):
        self.on, self.lit, self.level, self.worn = kept


class Twin(Lamp):

    """The lamp laid by the words told it, as a stand-in is."""

    def load(self, kept):
        words = kept if kept and isinstance(kept[0], str) else ()
        super().load((False, False, 0, False))
        for word in words:
            self.tell(word)


#: What the walk says of each law a lamp breaks.
SAID = {'refused': 'dim is refused, and changes worn False to True', 'twice': 'on, told twice, is another: level 1 to 2',
        'agree': 'two flags say one thing: on False, lit True', 'stands': 'dark, and at a level',
        'after': 'dimmed, and as bright', 'home': 'home, and left behind: worn True'}


def test_each_law_bites(report):
    """A lamp with a dimmer walked: sound, no law is broken; each law broken alone is found, and told by the fewest words."""
    sound = walked(Lamp())
    report.check('a sound machine breaks no law, every state met', sound.right and len(sound.states) == 3, sound.said())
    blind = [wrong for wrong, said in SAID.items() if said not in walked(Lamp(wrong)).wrong]
    report.check('each law broken alone is found', not blind, 'blind to: %s' % blind)
    found = walked(Lamp('stands')).wrong[SAID['stands']]
    report.check('and told by the fewest words that lead there', found == ('on', 'off'), found)
    report.check('a walk its time ends is not right', not walked(Lamp(), 0.0).right)
    report.check('two that stand alike are twins, and one that parts is told where',
                 twinned(Lamp(), Twin()).right and not twinned(Lamp(), Twin('stands')).right, twinned(Lamp(), Twin('stands')).said())


def test_no_machine_goes_unwalked(report):
    """The tree's objects that stand in two flags or more (`tools/dev/machines.py`): each walked by the kit its row names, or
    waiting, and no row left behind; a name let wait that did not before is refused."""
    found, faults = machines.judged(readme.Tree())
    report.check('each machine has its row, and each row its machine', not faults and set(found) == set(WALKED),
                 faults or '%d machines, %d walked' % (len(found), len(WALKED)))
    tests = os.path.join(REPO, 'host', 'tests')
    unnamed = []
    for name, kit in WALKED.items():
        with open(os.path.join(tests, kit), encoding='utf-8') as f:
            unnamed += [name] * (name.split(':')[1] not in f.read())
    report.check('the kit a row names walks its class by name', not unnamed, unnamed)
    path = 'host/machine/rig/x.py'
    two = 'class Door:\n    def __init__(self):\n        self.shut, self.locked = False, False\n\n    def lock(self):\n' \
          '        if self.shut:\n            self.locked = True\n\n    def close(self):\n        if not self.locked:\n            self.shut = True\n'
    kept = "def lock(door):\n    if door['shut']:\n        door['locked'] = True\n\n\ndef close(door):\n    door['shut'] = True\n" \
           "    if door['locked']:\n        door['shut'] = door['locked'] = False\n"
    asked = kept.replace("if door['shut']:", "if door.get('shut'):").replace("if door['locked']:", "if door.get('locked', False):")
    told = [hit['detail'] for text in (two, kept, asked) for hit in machines.staged_hits([(path, text)])]
    report.check('two flags on an object, or in a dict, read by name or through get, are told', asked != kept and told == [
        'Door stands in locked, shut', 'door[] stands in locked, shut', 'door[] stands in locked, shut'], told)
    one = two.replace('self.shut, self.locked = False, False', "self.at = 'open'").replace('self.shut = True', "self.at = 'shut'").replace(
        'self.locked = True', "self.at = 'locked'").replace('self.shut', "self.at == 'shut'").replace('not self.locked', "self.at == 'open'")
    report.check('the same door in one value is not', ast.parse(one) and not machines.staged_hits([(path, one)]), one)
    page = 'WAITING: tuple = (%s)\n'
    grown = machines.longer(page % "'a:B', 'c:D',", [page % "'a:B',"])
    moved = machines.longer(page % "'e:B',", [page % "'a:B',"])
    report.check('a name more that waits is told, one moved is not', (grown, moved) == (['c:D'], []), (grown, moved, len(WAITING)))


def test_a_librarys_writable_memory_is_read_off_its_header(report):
    """An ELF64 header made here: the segment loaded writable is kept from the page the loader's seal ends on to its .bss's
    end, the one loaded to run not at all. Guessed off the process's map, another's memory was put back and the suite fell."""
    import struct

    import walked_image_kit as image
    page, seal_ends = image.PAGE, 0x5000
    runs = (struct.pack(image.PHDR, image.PT_LOAD, 5, 0, 0x1000, 0x1000, 0x3000, 0x3000, page),
            struct.pack(image.PHDR, image.PT_LOAD, 6, 0x4E00, 0x4E00, 0x4E00, 0x900, 0x2200, page),
            struct.pack(image.PHDR, image.PT_RELRO, 4, 0x4E00, 0x4E00, 0x4E00, seal_ends - 0x4E00, seal_ends - 0x4E00, 1))
    head = bytearray(0x40) + b''.join(runs)
    struct.pack_into('<Q', head, image.PHDRS_AT, 0x40)
    struct.pack_into('<HH', head, image.PHDR_SIZE_AT, len(runs[0]), len(runs))
    first, kept = image.writable(bytes(head))
    report.check('the first page, and the writable memory past the seal to the end of .bss', (first, kept) == (
        0x1000, [(seal_ends, 0x4E00 + 0x2200 - seal_ends)]), (hex(first), [(hex(a), hex(n)) for a, n in kept]))


ROSTER = (test_each_law_bites, test_a_librarys_writable_memory_is_read_off_its_header, test_no_machine_goes_unwalked, *BOARD, *WIRE, *TWINS, *LIVE, *RIG, *READER, *WRITER, *STREAM, *ASIDE, *CLIENTS,
          *RATE, *MOUSE, *CAPSULE, *AHEAD, *FRAMES, *CLIENT, *PROMPT, *SCREEN, *SPARE, *LIMB, *CREW, *VISION, *THERMAL, *RING, *JUDGE, *PHOSPHOR, *WORN, *CAMERA, *SCOPE, *PLANE, *PLANNER, *CLOTH, *SERVER, *TELEMETRY, *HELD, *KEYS, *POOL, *CRAFT, *GAZE, *SCANNER, *PART, *STEER, *CHOICE, *ROTOR, *STAND, *PLACING, *SOLED, *FLIGHT, *TOLD)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
