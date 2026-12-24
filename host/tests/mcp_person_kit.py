"""What a person says yes to at the MCP server, for test_mcp."""


class RealBoard:
    """A session as one on a real board reads to the gates - its port named, nothing opened: a call that
    reached the board would raise here, so a gate that let one through fails its check without moving
    anything."""
    simulated, port, unit, baud, attached = False, 'COM_TEST', 1, 115200, None

    @property
    def board(self):
        raise AssertionError('a gate let a call reach the board')


def asks_a_person(report):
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

        server = mcpserver.build(RealBoard(), handlers={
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
