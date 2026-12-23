"""What a person says yes to, for test_ollama_tools: the local model's toolbox, the MCP server."""
from coaxial_ollama import tools as toolmod
from coaxial_ollama.sandbox import Scope, Shell

from ollama_support import SimulatedSession


class _RealBoard:
    """A session as one on a real board reads to the gates - its port named, nothing opened: a call that
    reached the board would raise here, so a gate that let one through fails its check without moving
    anything."""
    simulated, port, unit, baud, attached = False, 'COM_TEST', 1, 115200, None

    @property
    def board(self):
        raise AssertionError('a gate let a call reach the board')


def test_person(report):
    """What a person says yes to for each call (`tools.PERSON`): a firmware load anywhere; a move, and code,
    beside a real board. A model's call with nobody to ask is refused and never dispatched; asked, the person's
    answer stands; the operator's own typed line is a person's step. An op outside a tool's schema is refused,
    and a write spelled 'Write ' judged the write it is."""
    from coaxial_mcp.schema import coerce, unasked
    real = _RealBoard()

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


def test_mcp_person(report):
    """The MCP server asks its client to ask a person before each move of a real board (MCP elicitation): a
    client that cannot ask moves nothing, a no moves nothing, a yes moves; a card, no move, asks nobody."""
    import anyio
    import mcp.types as types
    from mcp.shared.memory import create_connected_server_and_client_session
    from coaxial_mcp import server as mcpserver

    async def asked(answer, op='start'):
        calls, said = [], []

        async def ask(context, params):
            said.append(params.message)
            return types.ElicitResult(action='accept', content={'move': answer})

        server = mcpserver.build(_RealBoard(), handlers={
            'program': lambda session, detail=None, **args: calls.append(args) or 'moved'})
        async with create_connected_server_and_client_session(
                server, elicitation_callback=None if answer is None else ask) as client:
            got = await client.call_tool('program', {'op': op})
        return calls, said, ''.join(c.text for c in got.content if isinstance(c, types.TextContent))

    cannot, no, yes, card = (anyio.run(asked, None), anyio.run(asked, False), anyio.run(asked, True),
                             anyio.run(asked, None, 'card'))
    report.check('a client that cannot ask moves nothing on a real board',
                 not cannot[0] and cannot[2].startswith('ERR') and 'person' in cannot[2], cannot[2][:70])
    report.check("a person's no moves nothing; a yes moves, once asked",
                 not no[0] and no[1] and yes[0] == [{'op': 'start'}] and len(yes[1]) == 1, (no[2][:50], yes[2]))
    report.check('a card asks nobody', card[0] == [{'op': 'card'}] and not card[1], card[2])
