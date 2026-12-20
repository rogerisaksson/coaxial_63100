"""The bench prompt: the local model and the board in one window, the model loaded first.

    python -X utf8 -m coaxial_ollama.bench                    # the prompt: tools 'code', the board on COM4
    python -X utf8 -m coaxial_ollama.bench --simulated        # no cable: every board tool answers, invented
    python -X utf8 -m coaxial_ollama.bench --ask "why ..."    # one question, printed, then gone
    python -X utf8 -m coaxial_ollama.bench --plain            # the model alone: no tools, no board

board_chat.ps1, and a shell's board_chat, hand this their words. The preflight: ollama installed and its daemon
answering - started here with the tuning where nothing does, else tuned or restarted once (coaxial_ollama.daemon);
the model this machine runs (coaxial_ollama.capability), pulled where absent; anything else on the card unloaded,
the weights warmed into the file cache (tools/dev/warm_model.py) and the model loaded; the board's port listed,
or found (--autodetect-comport: tools/target/find_board.py, the probe dbg.py's link_diagnose imports); the
daemon below normal priority. Then dbg.py on the questions or its prompt loop, the card handed back on leaving.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

from coaxial_ollama import daemon
from coaxial_ollama.client import MODEL
from typing import Any
from machine.rig import links

#: The tool that asks each port whether the board is there.
FIND_BOARD = os.path.join('tools', 'target', 'find_board.py')
#: The weights read into the file cache (tools/dev); the model's client on the board; this bench's own shell, in host/.
WARM, CHAT, SHELL = 'warm_model.py', 'dbg.py', 'board_chat.ps1'

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
#: The tag this bench was built on, where the machine cannot be measured.
FALLBACK = MODEL
#: How long a candidate port is given to answer find_board.py's round trip, s; a load, s; a release, s.
PROBE_S, LOAD_S, RELEASE_S = 6, 600, 30
COLOURS = {'ok': '32', 'wait': '36', 'warn': '33', 'fail': '31'}


def say(state, text, detail=''):
    """One line of preflight, coloured by its state where the output is a terminal, out before a child's."""
    if sys.stdout.isatty():
        print('  \x1b[%sm%-6s\x1b[0m%-22s \x1b[90m%s\x1b[0m' % (COLOURS.get(state, '0'), state, text, detail), flush=True)
    else:
        print('  %-6s%-22s %s' % (state, text, detail), flush=True)


def in_host(*words, **kw):
    """`words` run by this interpreter in host/: the finished process."""
    return subprocess.run([sys.executable, '-X', 'utf8', *words], cwd=HOST, **kw)


def options(argv):
    """The command line's words, as board_chat.ps1 hands them on."""
    parser = argparse.ArgumentParser(prog='board_chat', description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--model', help='the ollama tag; the one this machine runs where none is named')
    parser.add_argument('--prefer', choices=('speed', 'capability'), default='speed',
                        help="the automatic choice: the largest model the card holds whole, or a larger one spilling "
                             "onto the CPU (about five times slower a token)")
    parser.add_argument('--port', default=links.PORT, help="the board's port")
    parser.add_argument('--autodetect-comport', action='store_true',
                        help='--port first, then every debug probe, then every other port, each asked a round trip')
    parser.add_argument('--simulated', action='store_true', help='coaxial.simulated: no cable, values invented')
    parser.add_argument('--tools', choices=('read', 'code', 'pins', 'build', 'all', 'none'), default='code',
                        help='the tools the model gets')
    parser.add_argument('--ask', action='append', default=[], help='a question, printed, then gone (repeatable)')
    parser.add_argument('--confirm', action='store_true', help='asked before every state change')
    parser.add_argument('--no-board', action='store_true', help='the board tools stubbed: nothing measured')
    parser.add_argument('--plain', action='store_true', help='the model alone: no tools, no board')
    parser.add_argument('--new-window', action='store_true', help='in a console window of its own (Windows)')
    parser.add_argument('--keep-alive', default='30m', help='how long the daemon holds the model idle')
    parser.add_argument('--num-ctx', type=int, default=8192, help="the model's context, tokens")
    parser.add_argument('--reserve', type=float, default=0.0, help="the card's GB the choice leaves free")
    parser.add_argument('--normal', action='store_true', help="the daemon left at its own priority")
    parser.add_argument('--hold', action='store_true', help='the model left on the card on leaving')
    parser.add_argument('--keep-others', action='store_true',
                        help="another session's model left on the card, and the daemon never restarted")
    parser.add_argument('--no-tune', action='store_true', help='the daemon left untuned: the prompt cache stays on')
    args = parser.parse_args(argv)
    if args.no_board and args.simulated:
        parser.error('--no-board and --simulated contradict each other: one stubs the board tools out, the other '
                     'makes them answer invented data')
    return args


def initialized(exe, just_started, args):
    """The daemon left as stable as this bench makes it, restarted once where that is what it takes - never
    with --no-tune, nor with --keep-others: a restart would take another session's model with it."""
    if args.no_tune:
        return say('ok', 'daemon', 'not tuned (--no-tune) - the prompt cache stays on')
    changed = daemon.tune()
    if just_started:
        return say('ok', 'daemon', 'started with the prompt cache off and checkpoints capped')
    if daemon.tuned() is True:
        return say('ok', 'daemon', 'prompt cache off, checkpoints capped - already tuned')
    if args.keep_others:
        return say('warn', 'daemon', 'needs a restart to take the tuning, and --keep-others says another session '
                                     'uses it - skipped')
    say('wait', 'daemon', ('set %s - ' % ', '.join(changed) if changed else '') + 'restarting it to take effect')
    if daemon.restarted(exe, say) is None:
        return say('warn', 'daemon', 'did not come back on 11434 - carrying on untuned')
    return say('ok', 'daemon', 'prompt cache off, checkpoints capped, one model at a time')


def chosen(args) -> dict[str, Any]:
    """{model, num_gpu, why, host}: the model this machine runs, as capability.py answers setup.ps1 and dbg -m auto
    alike; the tag this bench was built on where the machine cannot be measured."""
    words = ['-m', 'coaxial_ollama.capability', '--json', '--prefer', args.prefer]
    words += ['--reserve-gb', str(args.reserve)] if args.reserve > 0 else []
    done = in_host(*words, capture_output=True, text=True)
    try:
        picked = json.loads(done.stdout)
        return {'model': picked['model'], 'num_gpu': (picked.get('options') or {}).get('num_gpu'),
                'why': picked.get('why', ''), 'host': picked.get('host')}
    except (ValueError, KeyError, TypeError):
        say('warn', 'model choice', 'could not measure this machine - falling back')
        return {'model': FALLBACK, 'num_gpu': None, 'why': 'fallback', 'host': None}


def named(tags):
    """The local models the daemon's tags name, its cloud ones left out."""
    return [m['name'] for m in (tags or {}).get('models') or [] if m['name'].split(':')[-1] != 'cloud']


def resolved(model, names):
    """`model` as the daemon names it - the same tag, else the first of its stem -, None where it has none."""
    stem = model.split(':')[0]
    return next((n for n in names if n == model), None) or next((n for n in names if n.split(':')[0] == stem), None)


def pulled(model):
    """`model` pulled where the daemon lacks it, as the daemon names it then; None where that fails, said."""
    say('wait', 'model', '%s is not here yet - pulling it' % model)
    if in_host('-m', 'coaxial_ollama.pull', model).returncode:
        return say('fail', 'model', "could not pull %s - the daemon's words are above" % model)
    found = resolved(model, named(daemon.tags(tries=5)))
    if found is None:
        return say('fail', 'model', 'pulled, but %s is still not in the list' % model)
    say('ok', 'model', 'pulled ' + found)
    return found


def cleared(model, args):
    """The card's other models unloaded - an unclean exit leaves its weights there, and the next load asks a full
    card ('cudaMalloc failed') -, `model` kept; none touched with --keep-others."""
    if args.keep_others:
        return
    for entry in daemon.resident():
        gb = entry.get('size_vram', 0) / 2 ** 30
        if entry['name'] == model:
            say('ok', 'resident', '%s already loaded, %.1f GB - kept' % (entry['name'], gb))
            continue
        try:
            daemon.unload(entry['name'])
            say('ok', 'unloaded', '%s was still resident, %.1f GB freed' % (entry['name'], gb))
        except (OSError, RuntimeError) as e:
            say('warn', 'unload', '%s: %s' % (entry['name'], e))


def loaded(model, layers, args):
    """The weights warmed into the file cache and `model` loaded at this bench's context: False where ollama's
    install lacks its runner - a load that can never work -, said."""
    warmed = in_host(os.path.join('tools', 'dev', WARM), model, '--auto', capture_output=True, text=True)
    for line in (warmed.stdout + warmed.stderr).splitlines():
        say('ok' if warmed.returncode == 0 else 'warn', 'warm', line)
    knobs = dict({'num_ctx': args.num_ctx, 'temperature': 0.0}, **({'num_gpu': layers} if layers is not None else {}))
    began = time.monotonic()
    try:
        daemon.asked('/api/generate', {'model': model, 'prompt': '', 'stream': False, 'keep_alive': args.keep_alive,
                                       'options': knobs}, timeout=LOAD_S)
    except (OSError, RuntimeError) as e:
        if 'llama-server binary not found' in str(e):
            say('fail', 'ollama', 'its runner is missing from the install: ' + str(e).split('(checked')[0].strip())
            say('fail', 'ollama', 'reinstall it - setup.ps1 or ./setup.sh --ollama, or https://ollama.com/download - '
                                  'then run this again')
            return False
        say('warn', 'model', 'could not preload: %s' % e)
        return True
    say('ok', 'model', '%s  loaded in %.1f s, held %s' % (model, time.monotonic() - began, args.keep_alive))
    if shutil.which('nvidia-smi'):
        card = subprocess.run(['nvidia-smi', '--query-gpu=memory.total,memory.used', '--format=csv,noheader,nounits'],
                              capture_output=True, text=True)
        try:
            total, used = (float(x) for x in card.stdout.splitlines()[0].split(','))
            say('ok', 'card', '%.1f GB free of %.1f' % ((total - used) / 1024, total / 1024))
        except (ValueError, IndexError):
            pass
    return True


def ports():
    """The serial ports this machine lists."""
    from serial.tools import list_ports
    return [p.device for p in list_ports.comports()]


def found(preferred, listed):
    """The port the board answers on: `preferred` first where listed, then every debug probe, then the rest, each
    asked find_board.py's round trip - the one dbg.py's own open makes; None where none answers."""
    kinds = {}
    for line in in_host(FIND_BOARD, '--kinds',
                        capture_output=True, text=True).stdout.splitlines():
        bits = line.split()
        kinds.update({bits[0]: bits[1]} if len(bits) >= 2 else {})
    rest = [p for p in listed if p != preferred]
    for port in ([preferred] if preferred in listed else []) + [p for p in rest if kinds.get(p) == 'probe'] + [
            p for p in rest if kinds.get(p) != 'probe']:
        what = kinds.get(port, 'serial')
        say('wait', 'autodetect', 'trying %s (%s)...' % (port, what))
        try:
            if in_host(FIND_BOARD, '--probe', port, capture_output=True,
                       timeout=PROBE_S).returncode == 0:
                say('ok', 'autodetect', '%s answered (%s)' % (port, what))
                return port
        except subprocess.TimeoutExpired:
            continue
    return say('warn', 'autodetect', 'none of %s answered' % ', '.join(listed))


def boarded(args):
    """The board's port as this session opens it: said where listed, found with --autodetect-comport."""
    if args.no_board:
        return say('warn', 'board', '--no-board: tools are stubbed, nothing is measured')
    if args.simulated:
        return say('warn', 'board', '--simulated: no port opened, every reading is invented')
    listed = ports()
    if args.autodetect_comport:
        args.port = (found(args.port, listed) if listed else say('fail', 'autodetect', 'no ports at all')) or args.port
    if args.port in listed:
        return say('ok', 'board', '%s listed (ports: %s). The prompt says which board answered.'
                   % (args.port, ', '.join(listed)))
    say('warn', 'board', 'no %s. Present: %s. The session falls back to a simulated board - the prompt says '
        '(Simulated).' % (args.port, ', '.join(listed) or 'none'))


def lowered():
    """The daemon's processes put below normal priority: a bench's model never starves the board's loop."""
    import psutil
    below = psutil.BELOW_NORMAL_PRIORITY_CLASS if os.name == 'nt' else 10
    names = set()
    for process in psutil.process_iter(['name']):
        if (process.info['name'] or '').startswith(('ollama', 'llama-server')):
            try:
                process.nice(below)
                names.add(process.info['name'])
            except psutil.Error:
                continue
    if names:
        say('ok', 'priority', ', '.join(sorted(names)))


def talked(exe, model, layers, args):
    """The questions asked or the prompt loop run: dbg.py with the tools, or the model alone (--plain)."""
    if args.plain:
        for question in args.ask or [None]:
            subprocess.run([exe, 'run', model] + ([question] if question else []), cwd=HOST)
        return
    call = [CHAT, '-m', model, '-t', args.tools, '--num-ctx', str(args.num_ctx), '--keep-alive', args.keep_alive]
    call += ['--confirm'] if args.confirm else []
    call += ['--simulated'] if args.simulated else ['--no-board'] if args.no_board else ['--port', args.port]
    call += ['--num-gpu', str(layers)] if layers is not None else []
    for question in args.ask:
        say('ok', 'ask', question) if len(args.ask) > 1 else None
        in_host(*call, question)
    if not args.ask:
        print('\n  tools: %s   /py CODE runs against the board, /sh runs a program,\n  both cost no tokens. '
              '/tools NAME repriced, /ctx, /clear, /q to leave.\n' % args.tools, flush=True)
        in_host(*call, '--repl')


def served(exe):
    """(the daemon's tags, whether it was started here): started, tuned, where nothing answers; no tags where none
    answers after that either, said."""
    tags, just_started = daemon.tags(), False
    if tags is None:
        just_started = True
        say('wait', 'ollama serve', 'nothing on 11434 - starting the daemon')
        daemon.tune()
        daemon.started(exe)
        tags = daemon.tags(tries=10)
    if tags is None:
        say('fail', 'ollama serve', 'no answer on 11434')
    return tags, just_started


def settled(args, tags):
    """(the model asked for or this machine's own, its layers on the card) as the daemon's `tags` name it, pulled where
    they do not; no model where that fails."""
    model, layers = args.model, None
    if not model:
        choice = chosen(args)
        model, layers = choice['model'], choice['num_gpu']
        host = choice['host'] or {}
        if host:
            say('ok', 'this machine', '%s cores, %.0f GB RAM, %.0f GB VRAM'
                % (host.get('cores'), host.get('ram_gb', 0), host.get('vram_gb', 0)))
        say('ok', 'model choice', '%s  (%s)' % (model, choice['why']))
    return resolved(model, named(tags)) or pulled(model), layers


def released(model):
    """`model` let go of, the card's memory back; said where the daemon does not."""
    try:
        daemon.unload(model, timeout=RELEASE_S)
        say('ok', 'released', model + ' unloaded - --hold keeps it resident')
    except (OSError, RuntimeError) as e:
        say('warn', 'released', 'could not unload: %s' % e)


def main(argv=None):
    args = options(sys.argv[1:] if argv is None else argv)
    if args.new_window and os.name == 'nt':
        rest = [w for w in (sys.argv[1:] if argv is None else argv) if w != '--new-window']
        subprocess.Popen(['powershell', '-NoExit', '-ExecutionPolicy', 'Bypass', '-File',
                          os.path.join(HOST, SHELL), *rest], creationflags=subprocess.CREATE_NEW_CONSOLE)
        return 0
    print('\ncoaxial_63100 bench prompt', flush=True)
    exe = daemon.ollama()
    if exe is None:
        say('fail', 'ollama', 'not installed - run setup')
        return 1
    say('ok', 'ollama', exe)
    tags, just_started = served(exe)
    if tags is None:
        return 1
    initialized(exe, just_started, args)
    model, layers = settled(args, tags)
    if model is None:
        return 1
    cleared(model, args)
    if not loaded(model, layers, args):
        return 1
    boarded(args)
    lowered() if not args.normal else None
    try:
        talked(exe, model, layers, args)
    finally:
        if not args.hold:
            released(model)
    return 0


if __name__ == '__main__':
    sys.exit(main())
