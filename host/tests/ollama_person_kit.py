"""What a person says yes to at the local model's toolbox, for test_ollama_tools."""
from coaxial_ollama import tools as toolmod
from coaxial_ollama.sandbox import Scope, Shell

from mcp_person_kit import RealBoard
from ollama_support import SimulatedSession


def test_person(report):
    """What a person says yes to for each call (`tools.PERSON`): a firmware load anywhere; a move, and code,
    beside a real board. A model's call with nobody to ask is refused and never dispatched; asked, the person's
    answer stands; the operator's own typed line is a person's step. An op outside a tool's schema is refused,
    and a write spelled 'Write ' judged the write it is."""
    from coaxial_mcp.schema import coerce, unasked
    real = RealBoard()

    def permitted(box, name, args, typed=False):
        try:
            box._permit(name, coerce(name, args) if name in toolmod.BOARD_HANDLERS else args, typed)
            return True
        except toolmod.Refused:
            return False

    nobody = toolmod.Toolbox(real, shell=Shell(['python']), scope=Scope(), allow_writes=True)
    asked = []
    yes = toolmod.Toolbox(real, shell=Shell(['python']), scope=Scope(), allow_writes=True,
                          confirm=lambda n, a: asked.append(n) or True)
    no = toolmod.Toolbox(real, shell=Shell(['python']), scope=Scope(), allow_writes=True,
                         confirm=lambda n, a: False)
    acts = [('build_firmware', {'action': 'flash'}), ('build_firmware', {}), ('program', {'op': 'start'}),
            ('program', {'op': 'send', 'text': '0.3 left_knee=20'}), ('program', {'op': 'run', 'text': '0.3 left_knee=20'}),
            ('run_python', {'code': 'board.power'}), ('run_command', {'cmd': 'python --version'})]
    report.check('a load, a move or code beside a real board refused with nobody to ask',
                 not any(permitted(nobody, n, a) for n, a in acts),
                 [n for n, a in acts if permitted(nobody, n, a)])
    report.check("and asked, the person's answer stands - yes each, no each",
                 all(permitted(yes, n, a) for n, a in acts) and asked == [n for n, _a in acts]
                 and not any(permitted(no, n, a) for n, a in acts), asked)
    report.check("the operator's own typed line a person's step; a build alone asks nobody",
                 permitted(nobody, 'run_python', {'code': '1'}, typed=True)
                 and permitted(nobody, 'build_firmware', {'action': 'build'}))
    stand_in = toolmod.Toolbox(SimulatedSession(), scope=Scope())
    report.check('code on a stand-in board runs unasked, as the runner is for',
                 permitted(stand_in, 'run_python', {'code': '1'}))
    off = toolmod.Toolbox(real, scope=Scope())
    wrong = [str(off.call('program', {'op': 'go', 'text': 'x'})), str(off.call('gpio_port', {'op': 'set', 'port': 'B'}))]
    report.check("an op outside a tool's schema refused before any handler", all(w.startswith('ERR') for w in wrong),
                 wrong)
    spelled = str(off.call('gpio_pin', {'op': 'Write ', 'pin': 'B2', 'level': True}))
    report.check("a write spelled 'Write ' judged the write it is",
                 coerce('gpio_pin', {'op': 'Write '})['op'] == 'write' and 'allow-writes' in spelled, spelled[:60])
    free = set(unasked())
    report.check('the tools a client lets through unasked move nothing and drive no pin',
                 not free & {'program', 'gpio_pin', 'gpio_port', 'test_gate'} and {'board_info', 'analog_read'} <= free,
                 sorted(free))
