"""MCP wiring: the low-level Server over stdio."""
import argparse
import json
import sys

import anyio
import anyio.to_thread
import mcp.types as types
from mcp.server.lowlevel import Server
from mcp.server.stdio import stdio_server

from . import detail as detailmod
from . import render
from coaxial.comm.session import open_session
from coaxial_mcp.schema import TOOLS, coerce, moves
from coaxial_mcp.tools import HANDLERS, close_programs, hardware
from coaxial.errors import RigError
from machine.errors import MachineError
from machine.rig import links

SERVER_NAME = 'coaxial-63100'
#: What the client shows the person it asks before a move of a real board, and the answer it takes back.
ASKED = {'type': 'object', 'properties': {'move': {
    'type': 'boolean', 'title': 'Move the real machine',
    'description': 'Yes only with the machine in view and nothing in its way.'}}, 'required': ['move']}


async def person(server, name, arguments):
    """'' where a person said yes to this move of a real board through the client (MCP elicitation), else why
    not: a model's call is no person's, and a client that cannot ask moves nothing."""
    session = server.request_context.session
    if not session.check_client_capability(types.ClientCapabilities(elicitation=types.ElicitationCapability())):
        return ('ERR %s %s moves the real machine, and a person says yes to each move: this client asks '
                'nobody (MCP elicitation) - move it from the terminal' % (name, arguments.get('op')))
    said = await session.elicit(message='Move the real machine: %s %s' % (name, json.dumps(arguments)[:400]),
                                requestedSchema=ASKED)
    if said.action == 'accept' and (said.content or {}).get('move') is True:
        return ''
    return 'ERR the person said no to %s %s: nothing moved' % (name, arguments.get('op'))


def build(session, level=detailmod.FULL, handlers=None):
    """The server, at one level of documentation; `handlers` the tools' (HANDLERS unless told)."""
    handlers = HANDLERS if handlers is None else handlers
    server = Server(SERVER_NAME)
    call_lock = anyio.Lock()

    @server.list_tools()
    async def list_tools():
        return [types.Tool(name=spec['name'],
                           description=spec['description'],
                           inputSchema=spec['inputSchema'])
                for spec in detailmod.apply(TOOLS, level)]

    @server.call_tool()
    async def call_tool(name, arguments):
        handler = handlers.get(name)
        if handler is None:
            return [types.TextContent(type='text',
                                      text='ERR unknown tool %r' % name)]
        try:
            args = coerce(name, arguments)
        except ValueError as exc:
            return [types.TextContent(type='text', text=render.error(exc))]
        args.pop('detail', None)
        refused = (await person(server, name, args)
                   if moves(name, args) and hardware(session) else '')
        if refused:
            return [types.TextContent(type='text', text=refused)]

        # The board is a serial port: every handler blocks.
        def run():
            try:
                # `detail` is this server's, not the caller's: it decides how
                # much of a document `docs` hands back.
                return handler(session, detail=level, **args)
            except (MachineError, RigError, ValueError, KeyError) as exc:
                # Expected and actionable, so answer compactly instead of
                # letting the SDK wrap a traceback the model has to read.
                return render.error(exc)

        async with call_lock:
            text = await anyio.to_thread.run_sync(run)
        return [types.TextContent(type='text', text=text)]

    return server


async def serve(port=links.PORT, baud=links.BAUD, unit=1, level=detailmod.FULL,
                simulated=False):
    session, found = open_session(port, baud, unit, simulated=simulated)
    # stderr, not stdout: stdout is the JSON-RPC pipe.
    print('serving: %s' % found.label, file=sys.stderr, flush=True)
    server = build(session, level)
    try:
        async with stdio_server() as (read_stream, write_stream):
            await server.run(read_stream, write_stream,
                             server.create_initialization_options())
    finally:
        # Hand the UART back, or the board looks dead to anyone with a terminal.
        try:
            close_programs(session)
        finally:
            session.close()


def main(argv=None):

    parser = argparse.ArgumentParser(prog='python -m coaxial_mcp')
    parser.add_argument('--port', default=links.PORT)
    parser.add_argument('--simulated', dest='simulated', action='store_const',
                        const=True, default=False,
                        help='serve a stand-in board instead of opening the '
                             'port. board_info reports "simulated" for the '
                             'firmware either way')
    parser.add_argument('--auto', dest='simulated', action='store_const',
                        const=None,
                        help='probe --port first and fall back to the '
                             'stand-in only if nothing answers')
    parser.add_argument('--baud', type=int, default=links.BAUD)
    parser.add_argument('--unit', type=int, default=1)
    parser.add_argument('--detail', default=detailmod.FULL,
                        choices=detailmod.LEVELS,
                        help='how much documentation the tools and `docs` '
                             'carry. Full here by default - the reader on an '
                             'MCP pipe has room for it; terse is for a small '
                             'local model driving this server. %s overrides.'
                             % detailmod.ENV)
    args = parser.parse_args(argv)

    anyio.run(serve, args.port, args.baud, args.unit,
              detailmod.resolve(args.detail), args.simulated)
    return 0
