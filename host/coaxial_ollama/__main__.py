"""Command line entry point."""
import argparse
import json
import sys
from contextlib import suppress

from . import runner as runmod
from .cli import ask_operator
from .client import MODEL, Ollama, OllamaError
from .plan import Plan, PlanError
from .sandbox import Scope, Shell
from .tools import TOOLS, Toolbox
from coaxial.comm.session import Session
from coaxial.errors import RigError
from coaxial_mcp import detail
from machine.rig import links

DEFAULT_MODEL = MODEL
DEFAULT_ALLOW = 'python'


def parse(argv):
    parser = argparse.ArgumentParser(prog='python -m coaxial_ollama',
                                     description=(__doc__ or '').splitlines()[0])
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--plan', help='YAML test plan')
    source.add_argument('--ask', help='one ad-hoc question, recorded not judged')

    parser.add_argument('--model', help='ollama tag; the plan may name one')
    parser.add_argument('--ollama-host', default=links.OLLAMA)
    parser.add_argument('--allow-remote', action='store_true',
                        help='permit a cloud tag or a daemon on another host;'
                             ' the prompts leave this bench if you do')
    parser.add_argument('--keep-alive', default='30m',
                        help='how long ollama holds the model between tasks,'
                             ' and with it the cached prompt prefix')
    parser.add_argument('--num-ctx', type=int, default=8192)
    parser.add_argument('--temperature', type=float, default=0.0)

    parser.add_argument('--port', default=links.PORT)
    parser.add_argument('--baud', type=int, default=links.BAUD)
    parser.add_argument('--unit', type=int, default=1)

    parser.add_argument('--allow', default=DEFAULT_ALLOW,
                        help='comma separated programs run_command may launch')
    parser.add_argument('--allow-writes', action='store_true',
                        help='permit pin writes and the test gate')
    parser.add_argument('--read-only', action='store_true',
                        help='no code and no commands; board tools only')
    parser.add_argument('--confirm', action='store_true',
                        help='ask before every state change; a firmware load, and a move or code '
                             'beside a real board, are refused without it')
    parser.add_argument('--only', help='comma separated step ids')
    parser.add_argument('--max-turns', type=int,
                        help='override the plan, per step')
    parser.add_argument('--transcript', help='JSONL path; default data/')
    parser.add_argument('--no-transcript', action='store_true')
    parser.add_argument('--json', dest='json_out', help='write the summary here')
    parser.add_argument('--list-tools', action='store_true',
                        help='print the tool surface and exit')
    parser.add_argument('--detail', default=detail.AUTO, choices=detail.LEVELS,
                        help='how much documentation each tool carries into '
                             'every turn: terse, full, or auto from the model '
                             'tag. %s overrides for the whole host.'
                             % detail.ENV)
    return parser.parse_args(argv)


def list_tools(level=detail.FULL):
    """The tool surface as a model is handed it, at one level:
    `--detail terse --list-tools` shows what a small model reads."""
    for spec in detail.apply(TOOLS, level):
        print('%-12s %s' % (spec['name'], spec['description']))
    return 0


def build_plan(args):
    if args.plan:
        plan = Plan.load(args.plan)
    elif args.ask:
        plan = Plan.single(args.ask)
    else:
        raise PlanError('give --plan FILE or --ask "question"')

    if args.max_turns:
        for task in plan.tasks:
            task.max_turns = args.max_turns
    return plan


def _asked(args, plan):
    """The client of the model the command line or the plan names, one the daemon holds."""
    client = Ollama(args.model or plan.model or DEFAULT_MODEL,
                    host=args.ollama_host, temperature=args.temperature,
                    num_ctx=args.num_ctx, remote_ok=args.allow_remote,
                    keep_alive=args.keep_alive)
    client.model = client.require_model()
    return client


def _toolbox(args, plan, client, session):
    """The tools the model gets over the board on `session`, documented at the level its tag takes."""
    allow = [a for a in args.allow.split(',') if a.strip()] + plan.allow
    toolbox = Toolbox(session, shell=Shell(allow), scope=Scope(),
                      allow_writes=args.allow_writes or plan.allow_writes,
                      allow_code=not args.read_only,
                      confirm=ask_operator if args.confirm else None)
    # Resolved here, not at parse time: `auto` there cannot read a model the
    # plan named.
    toolbox.detail = detail.resolve(args.detail, model=client.model,
                                    default=detail.TERSE)
    return toolbox


def _ran(args, plan, client, session, opened):
    """The summary of `plan` run on the board, its transcript among the `opened`; None where the board, the
    model or the operator ended it, said."""
    try:
        # Opened here rather than left to the first board tool call inside a
        # step.
        session.board
    except RigError as exc:
        print('board: %s' % exc, file=sys.stderr)
        return None

    toolbox = _toolbox(args, plan, client, session)
    path = None if args.no_transcript else (args.transcript
                                            or runmod.default_transcript_path())
    opened.append(runmod.Transcript(path))
    runner = runmod.Runner(plan, client, toolbox, opened[0])

    print(runmod.report_text({'plan': plan.header(), 'model': client.model,
                              'usage': client.usage(), 'counts': {},
                              'records': []}).rstrip())
    try:
        return runner.run(only=args.only.split(',') if args.only else None)
    except OllamaError as exc:
        print('\nollama: %s' % exc, file=sys.stderr)
    except KeyboardInterrupt:
        print('\ninterrupted; the transcript up to here is at %s' % path,
              file=sys.stderr)
    return None


def _told(summary, path, json_out):
    """The run's `summary` told, its transcript at `path`, and written to `json_out` where asked: the exit code."""
    print(runmod.report_text(summary))
    if path:
        print('transcript  %s' % path)
    if json_out:
        with open(json_out, 'w', encoding='utf-8') as handle:
            json.dump(summary, handle, indent=2, default=str)
        print('summary     %s' % json_out)

    bad = sum(summary['counts'].get(k, 0)
              for k in ('fail', 'unfinished', 'error'))
    return 1 if bad else 0


def main(argv=None):
    args = parse(argv)
    # `--list-tools` answers with no daemon, no board and, where the command
    # line named none, no model tag.
    if args.list_tools:
        return list_tools(detail.resolve(args.detail, model=args.model))

    try:
        plan = build_plan(args)
    except (PlanError, OSError) as exc:
        print('plan: %s' % exc, file=sys.stderr)
        return 2

    try:
        client = _asked(args, plan)
    except OllamaError as exc:
        print('ollama: %s' % exc, file=sys.stderr)
        return 2

    session, opened = Session(args.port, args.baud, args.unit), []
    try:
        summary = _ran(args, plan, client, session, opened)
    finally:
        # Hand the UART back to the text console, or the board looks dead to
        # anyone who opens a terminal on it next.
        with suppress(RigError):
            session.close()
        for transcript in opened:
            transcript.close()
    return 2 if summary is None else _told(summary, opened[0].path, args.json_out)


if __name__ == '__main__':
    sys.exit(main())
