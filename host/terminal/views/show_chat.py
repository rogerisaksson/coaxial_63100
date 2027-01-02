"""Board chat: the CCC prompt drawn inside the stage.

The transcript rides a frame under the title band, the input line sits
above the key bar, and the local model answers through the same Chat the
bench prompt (host/board_chat.ps1) drives. ESC returns to the menu. Q is
a letter here, so the only ways out are ESC and Ctrl+C. `--frames` draws
the page with a canned transcript and no model: the smoke path.
"""
import argparse
import glob
import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from contextlib import suppress

from rich import box
from rich.panel import Panel
from rich.text import Text

from coaxial.comm.session import Origin
from coaxial.comm.wire import printable
from coaxial_mcp.schema import TOOLS, unasked
from coaxial_ollama import cli, language, pull as pulling
from coaxial_ollama.client import OllamaError
from typing import Any
from terminal.loader import answer
from terminal.ui import bindings, crt_fx, phosphor
from terminal.ui.laid import Laid
from terminal.ui.recorder import SPIN
from terminal.ui.console import Keys
from machine.process import tether
from terminal.ui.screen import PORT, ENTER_KEYS, paced
from terminal.ui.chrome import Chrome
from terminal.ui.stage import boot, curtain, header, hud, stage
from terminal.ui.taskbar import bar_of, column, footer, rail

#: The desktop client's program on Windows.
CLAUDE_EXE = 'claude.exe'

#: Rows the page spends outside the transcript: band, input, key bar,
#: and the frame's own two edges.
RESERVE = 5
#: The MCP configuration handed to claude, in the temporary folder: a name of its own made there, readable by this
#: user alone (`tempfile.mkstemp`) - a shared folder's guessable name let another account swap the server claude runs.
MCP_CONFIG = 'coaxial_mcp_config_'
#: The boot bar's share as that is written and as claude is at the prompt.
CONFIG_SHARE, PROMPT_SHARE = 0.3, 0.9
#: The page's width where none is told, and what of it the boot strip's bar and brackets take, cells.
PIPED_COLS, STRIP_SPENT = 80, 34
#: How long a frame waits for a key, s.
FRAME_S = 0.05

#: One cell, ten frames: the busy glyph, where the prompt arrow sat.
#: Dots growing in the key bar shifted the whole row.


def _origin(label, real, port):
    """A session origin for header(), for a chat that has none of its own."""
    return Origin(real, port, None, None, label, None, None)


class Script:
    """The transcript: what was said, one styled row per line."""

    MAX_ROWS = 4096

    def __init__(self):
        self.rows = []
        self.lock = threading.Lock()
        #: None follows the tail; an int is a scrolled-back first row.
        self.pin = None

    def say(self, style, text):
        # A model's answer and its tools' output: their controls shown, never acted on (`wire.printable`).
        with self.lock:
            for line in printable(text).split('\n'):
                self.rows.append((style, line))
            excess = len(self.rows) - self.MAX_ROWS
            if not excess > 0:
                return
            del self.rows[:excess]
            if self.pin is not None:
                self.pin = max(0, self.pin - excess)

    def window(self, room):
        with self.lock:
            total = len(self.rows)
            start = (max(0, total - room) if self.pin is None
                     else min(self.pin, max(0, total - room)))
            return list(self.rows[start:start + room])


class _Taps:
    """A file for Chat's trace prints: every line lands in the
    transcript, dim, instead of tearing through the frame."""

    encoding = 'utf-8'

    def __init__(self, script):
        self._script, self._part = script, ''

    def write(self, text):
        self._part += text
        while '\n' in self._part:
            line, self._part = self._part.split('\n', 1)
            if line.strip():
                self._script.say('label', '  ' + line.rstrip())
        return len(text)

    def flush(self):
        pass


def fit(said, room):
    """`said` within `room` cells, cut at a gap between its figures and
    never through one: the strip's text column wraps past the console's
    width, and a strip on two rows is two strips."""
    if len(said) <= room:
        return said
    gap = said.rfind('  ', 0, room + 1)
    return said[:gap] if gap > 0 else said[:room]


class Strip:
    """pull()'s rows on the boot strip: the bar is the layer's share and the
    bracketed text the pull's own figures, in place of pull's row.
    """

    #: Every event, not one per five percent: the strip is a TTY's.
    tty = True

    def __init__(self, step, room):
        self._step, self._room = step, room

    def show(self, state, column, text, final=False, progress=None):
        if final or progress is None:
            self._step(1.0 if state == 'ok' else 0.0, fit(text, self._room))
            return
        said = progress.figures() if progress.downloading else progress.status
        self._step(progress.percent() / 100.0,
                   fit('PULLING %s  %s' % (progress.tag, said), self._room))


def pulled_on(strip):
    """ensure_pulled's pull, drawn on `strip` - or on pull's own rows
    when the page is not a terminal and there is no strip."""

    def pull_with(tag, host, out):
        return pulling.pull(tag, host=host, out=out, rows=strip)
    return pull_with


def open_chat(a, script, strip=None):
    """The same Chat the bench prompt builds, its prints tapped; the
    picker's tag pulled first when `ollama list` lacks it, on `strip`."""

    # No --quiet: it suppresses _trace, where a tool result's value grid
    # prints; without it only the model's one-line summary reaches the
    # transcript.
    argv = ['-m', 'auto', '--port', a.port]
    if a.simulated:
        argv.append('--simulated')
    args = cli.parse(argv)
    client, _session, chat = cli.build(args)
    try:
        # Through ensure_pulled, as dbg.py's start and the bench prompt's
        # preflight: the picker names the tag that fits this card, which
        # `ollama list` can lack (llama3.1:8b picked, gemma4:12b
        # pulled and too big); unpulled, the page died in a traceback.
        client.model = cli.ensure_pulled(client, sys.stderr,
                                         pull_with=pulled_on(strip))
        chat.io_log = cli.IOLog()
        chat.compile_intent = True
        chat.out = _Taps(script)
        script.say('name', language.greeting(client.model, chat.language,
                                             'utf-8'))
        return chat
    except BaseException:
        chat.close()
        raise


#: What -p is told about this page. CLAUDE.md routes routine board work
#: to the local model and has claude ask "local model, or here?"; on
#: this page the operator picked Anthropic, so the question is answered.
PAGE = ('You are the ANTHROPIC page of system_terminal. The operator chose '
        'you over the local model by opening this page, so the '
        'local-model routing and the "Local model, or here?" question in '
        'CLAUDE.md do not apply: drive the board yourself through the '
        'coaxial MCP tools and answer here, briefly.')


def find_claude():
    """claude, wherever this host keeps it - a path, or None."""

    found = shutil.which('claude')
    if found:
        return found
    home = os.path.expanduser('~')
    fixed = [os.path.join(home, '.local', 'bin', CLAUDE_EXE),
             os.path.join(os.environ.get('APPDATA', ''), 'npm',
                          'claude.cmd')]
    bundled = sorted(glob.glob(os.path.join(
        home, '.vscode', 'extensions', 'anthropic.claude-code-*',
        'resources', 'native-binary', CLAUDE_EXE)), reverse=True)
    for path in fixed + bundled:
        if path and os.path.isfile(path):
            return path
    return None


class _Claude:
    """The Anthropic backend: one `claude -p` per turn, continued in the
    repo root.
    """

    #: No toolbox of its own: the tools are the MCP server's, in claude's
    #: process.
    toolbox = None

    def __init__(self, port, script, exe='claude'):

        self.turns = 0
        self.script = script
        self.proc = None
        self.exe = exe
        self.root = os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.abspath(__file__)))))
        spec = {'mcpServers': {'coaxial': {
            'command': sys.executable,
            'args': ['-m', 'coaxial_mcp', '--port', port],
            'env': {'PYTHONUNBUFFERED': '1'}}}}
        held, self.config = tempfile.mkstemp(prefix=MCP_CONFIG, suffix='.json')
        with os.fdopen(held, 'w', encoding='utf-8') as f:
            json.dump(spec, f)

    def command(self, _line):
        return None

    def close(self):
        """A turn left running when the page closes keeps talking into the
        terminal the menu takes back - measured as spam after an exit.
        """
        proc = self.proc
        if proc and proc.poll() is None:
            from tools.dev import focus
            focus.kill_tree(proc.pid)
            with suppress(OSError):
                proc.kill()
            with suppress(OSError, subprocess.TimeoutExpired):
                proc.wait(timeout=2.0)
        with suppress(OSError):
            os.remove(self.config)

    def _tell(self, event, answer):
        """One stream-json event: tool calls to the transcript as they
        happen, the result kept for the caller."""
        if event.get('type') == 'assistant':
            content = (event.get('message') or {}).get('content') or ()
            for block in (b for b in content if isinstance(b, dict)
                          and b.get('type') == 'tool_use'):
                self.script.say('label', _tool_line(str(block.get('name'))))
        elif event.get('type') == 'result':
            answer.append(event.get('result') or '')

    def ask(self, line):

        # The tools let through unasked: none that moves the machine or drives a pin raw (`schema.unasked`) - -p
        # asks nobody, so those stay refused, the terminal's own.
        cmd = ([self.exe, '-p'] + (['--continue'] if self.turns else [])
               + ['--allowedTools', ','.join('mcp__coaxial__' + name for name in unasked()),
                  '--mcp-config', self.config, '--strict-mcp-config',
                  '--append-system-prompt', PAGE,
                  '--output-format', 'stream-json', '--verbose', '--', line])
        self.turns += 1
        proc = subprocess.Popen(cmd, cwd=self.root, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True,
                                encoding='utf-8', errors='replace')
        tether.hold(proc)
        self.proc = proc
        answer, said = [], []
        drained = None
        try:
            if proc.stdout is None or proc.stderr is None:
                return 'claude gave no pipes to read'
            # its stderr read beside its stdout: read after, a full stderr pipe held claude and the page both
            err = proc.stderr
            drained = threading.Thread(target=lambda: said.append(err.read()), daemon=True)
            drained.start()
            for raw in proc.stdout:
                with suppress(ValueError):
                    self._tell(json.loads(raw), answer)
            proc.wait(timeout=60)
            drained.join(timeout=5.0)
        finally:
            if proc.poll() is None:
                from tools.dev import focus
                focus.kill_tree(proc.pid)
                with suppress(OSError):
                    proc.kill()
                with suppress(OSError, subprocess.TimeoutExpired):
                    proc.wait(timeout=2.0)
            for pipe in (proc.stdout, proc.stderr):
                if pipe is not None:
                    with suppress(OSError):
                        pipe.close()
            if drained is not None:
                drained.join(timeout=1.0)
            self.proc = None
        if proc.returncode != 0 and not any(answer):
            return 'claude exited %d: %s' % (
                proc.returncode, ''.join(said).strip()[:200])
        return '\n'.join(a for a in answer if a) or '(no answer)'


def mcp_ready(port, script, step):
    """Prove the coaxial MCP server starts before the first turn needs it:
    run it once against a closed stdin - a stdio server answers its
    startup line and exits on the EOF.
    """

    step(0.5, 'MCP SERVER')
    done = subprocess.run(
        [sys.executable, '-m', 'coaxial_mcp', '--port', port],
        stdin=subprocess.DEVNULL, capture_output=True,
        text=True, encoding='utf-8', errors='replace', timeout=30,
        env=dict(os.environ, PYTHONUNBUFFERED='1'))
    said = (done.stdout or done.stderr).strip().splitlines()
    if said:
        script.say('label', '  mcp: %s' % said[0])
    if done.returncode != 0:
        script.say('value', 'coaxial_mcp exited %d - the page is up, the '
                            'board tools are not' % done.returncode)
    step(PROMPT_SHARE, 'CLAUDE AT THE PROMPT')


def _turn(chat, line, script, state):
    """One question on a worker thread; the frame loop keeps drawing."""
    try:
        box = chat.toolbox
        if box is not None:
            box.afe_mentioned = 'afe' in line.lower()
            box.asked = line
        done = chat.command(line)
        if done is None:
            done = chat.ask(line)
        if done:
            script.say(None, str(done))
    except Exception as exc:
        # The turn thread's edge: whatever a turn raised goes into the
        # transcript; a traceback on stderr would tear the live frame.
        script.say('value', '%s: %s' % (type(exc).__name__, exc))
    finally:
        state['busy'] = False


def _sent(line, script, state, chat):
    """On ENTER the line goes to the model on its own thread, unless it is
    empty, a turn is still running, or there is no model.
    """
    if not line or state['busy'] or chat is None:
        return False
    script.say('value', '> ' + line)
    script.pin = None
    state['busy'] = True
    thr = threading.Thread(target=_turn, args=(chat, line, script, state),
                           daemon=True)
    state['turn_thread'] = thr
    thr.start()
    return True


def took(entry, key, script, state, chat):
    """The input line after one key; ENTER hands the line to the model."""
    if key in ENTER_KEYS:
        return '' if _sent(entry.strip(), script, state, chat) else entry
    if key in ('\x08', '\x7f'):
        return entry[:-1]
    if len(key) == 1 and key.isprintable():
        return entry + key
    return entry


def scrolled(script, zoom, room):
    """A notch - arrow up positive - moves the window three rows; the
    tail resumes at the bottom."""
    with script.lock:
        total = len(script.rows)
    at = max(0, total - room) if script.pin is None else script.pin
    if zoom > 0:
        script.pin = max(0, at - 3)
    elif zoom < 0 and script.pin is not None:
        script.pin = None if at + 3 >= total - room else at + 3


def _scrolled(held, key, _now):
    """UP DOWN: the transcript three rows up, down."""
    size = held['page'].size
    scrolled(held['script'], 1 if key == 'up' else -1, max(3, (size.height if size else 24) - RESERVE))


def _typed(held, key, _now):
    """The page's mode, its line: a character typed into it, Backspace one back, ENTER it to the
    model (`took`); the rest to their rows."""
    if key in ENTER_KEYS or key in ('\x08', '\x7f') or (len(key) == 1 and key.isprintable()):
        held['entry'] = took(held['entry'], key, held['script'], held['state'], held['chat'])
        return None
    return bindings.PASS


#: The page's keys, rows of the terminal's one table (`terminal.ui.bindings`): its line takes what
#: is typed, ? and Q among it.
ROWS = (
    ('CHAT', 'ENTER', 'the line to the model', (('ENTER', 'SEND'),), {}),
    ('CHAT', 'UP DOWN', 'the transcript up, down three rows', (('UP DOWN', 'SCROLL'),), dict.fromkeys(('up', 'down'), _scrolled)),
    ('CHAT', 'CTRL+C', 'the terminal left', (('CTRL+C', 'EXIT'),), {}),
)
PAD = bindings.page(ROWS, take=_typed, typing=True)


def compose(script, entry, state, origin, size, lead, blink):
    height = size.height if size else 24
    room = max(3, height - RESERVE)
    body = Text()
    for style, line in script.window(room):
        body.append(line + '\n', style)
    ask = Text('  %s ' % lead, style='value')
    ask.append(entry)
    ask.append('_' if blink else ' ', style='value')
    t_now = time.monotonic()
    keys, _help = bar_of(PAD, t_now)
    border = crt_fx.frame_style('frame', t_now, phosphor.profile())
    log = Panel(Chrome(body, 'BOARD CHAT', lock=False, now=t_now), box=box.HEAVY, border_style=border,
                title=Text(' %s ' % state['title'], style='name'),
                title_align='left', padding=(0, 1))
    mid = Laid(name='mid')
    if state['tools']:
        side = Laid(hud(state['served'], state['tools']) if bindings.UX['column'] else rail(),
                      name='tools', size=column())
        mid.split_row(Laid(log, name='log'), side)
    else:
        mid.update(log)
    whole = Laid()
    whole.split_column(
        Laid(header('BOARD CHAT', origin, now=t_now), size=1),
        mid,
        Laid(ask, size=1),
        Laid(footer(keys, now=t_now), size=1))
    return whole


def echo(page, entry, lead, blink):
    """The input row alone, straight to the terminal."""
    size = page.size
    ask = Text('  %s ' % lead, style='value')
    ask.append(entry)
    ask.append('_' if blink else ' ', style='value')
    line = ''.join(seg.style.render(seg.text) if seg.style else seg.text
                   for seg in page.render(ask) if seg.text != '\n')
    page.file.write('\x1b[%d;1H\x1b[2K%s' % ((size.height if size else 24)
                                             - 1, line))
    page.file.flush()


def canned(script):
    """The smoke transcript: the page with no model behind it."""
    script.say('label', 'SIMULATED SMOKE - no model loaded')
    script.say('value', '> read the NTC')
    script.say('label', '  analog_read: NTC')
    script.say(None, 'NTC: 25.00 C - the AFE is off, that is the label.')


MCP_PREFIX = 'mcp__coaxial__'


def _tool_line(name):
    """A tool call as the transcript shows it: the board's tools by their
    own names, anything else as the tool it is."""
    if name.startswith(MCP_PREFIX):
        return '  mcp: %s' % name[len(MCP_PREFIX):]
    return '  tool: %s' % name


def _claude_chat(a, script, state):
    """claude -p per turn with the coaxial MCP server in the room - or
    exit 2, saying where claude comes from."""
    exe = find_claude()
    if exe is None:
        print('claude was not found - claude.ai/code has the install')
        raise SystemExit(2)
    with boot('LINKING ANTHROPIC') as step:
        chat = _Claude(a.port, script, exe)
        try:
            step(CONFIG_SHARE, 'MCP CONFIG')
            mcp_ready(a.port, script, step)
        except BaseException:
            chat.close()
            raise
    state['tools'] = tuple(spec['name'] for spec in TOOLS)
    state['served'] = 'MCP TOOLS'
    script.say('name', 'ANTHROPIC - one claude -p per turn, continued '
                       'in the repo root; the coaxial MCP tools ride '
                       'along. ESC returns to the menu.')
    return chat, _origin('claude + coaxial MCP', True, a.port)


def main():
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('--port', default=PORT)
    p.add_argument('--simulated', action='store_true')
    p.add_argument('--claude', action='store_true',
                   help='claude -p per turn instead of the local model, '
                        'the coaxial MCP server in the room')
    p.add_argument('--frames', type=int, default=0,
                   help='draw this many with no model and exit - the smoke')
    a = p.parse_args()

    page = stage()
    console = page.is_terminal
    script, chat = Script(), None
    state: dict[str, Any] = {'busy': False, 'tools': (), 'served': 'TOOLS',
             'title': ('CLAUDE - ANTHROPIC OVER MCP' if a.claude
                       else 'CCC - COAXIAL 63100 CHAT CLIENT')}
    if a.frames:
        canned(script)
        origin = _origin('Simulated', False, a.port)
        state['tools'] = ('board_info', 'analog_read', 'docs')
    elif a.claude:
        chat, origin = _claude_chat(a, script, state)
    else:
        try:
            with boot('LINKING MODEL') as step:
                # The strip's bar is 28 cells, its text bracketed a cell on;
                # what is left of the row is the pull's.
                width = page.size.width if page.size else PIPED_COLS
                strip = Strip(step, max(24, width - STRIP_SPENT)) if console else None
                chat = open_chat(a, script, strip)
        except OllamaError as exc:
            # The daemon's words on one line and exit 2, as dbg.py's start
            # ends: the chooser prints the code, says the last lines above say
            # why, and waits for a key - so those lines are the words, not
            # forty of traceback over them.
            print('ollama: %s' % exc, file=sys.stderr)
            return 2
        label, real = chat.origin or ('unknown', False)
        origin = _origin(label, real, a.port)
        state['tools'] = tuple(sorted(chat.tool_names))

    try:
        return _run(a, page, console, script, state, chat, origin)
    finally:
        if chat is not None:
            chat.close()
        turn_thr = state.get('turn_thread')
        if turn_thr is not None and turn_thr.is_alive():
            turn_thr.join(timeout=1.0)


def _run(a, page, console, script, state, chat, origin):
    """The frame loop."""
    entry, frame, drawn, painted, face = '', 0, None, 0.0, None
    # No mouse mode: with reporting on, the terminal hands selections to the
    # view and copy stops working; the transcript is what gets copied.
    held = {'entry': '', 'page': page, 'script': script, 'state': state, 'chat': chat}
    with curtain(page) as show, Keys(console, quits=frozenset(), menus=frozenset()) as keys:
        while True:
            frame, entry = frame + 1, held['entry']
            # Painted only when something changed.
            blink = frame % 16 < 8
            lead = (SPIN[frame // 2 % len(SPIN)] if state['busy']
                    else '>')
            size = page.size
            # The page's mark carries no entry: typing never repaints the page,
            # only its own row through echo().
            mark = (len(script.rows), script.pin,
                    size.width if size else 0,
                    size.height if size else 0, bindings.UX['column'])
            now = time.monotonic()
            if mark != drawn and now - painted >= 0.1:
                show.update(compose(script, entry, state, origin, size,
                                    lead, blink), refresh=True)
                drawn, painted, face = mark, now, None
            want = (entry, lead, blink)
            if console and want != face:
                echo(page, entry, lead, blink)
                face = want
            if a.frames and frame >= a.frames:
                return 0
            leave, _zoom, typed = paced(keys, FRAME_S)
            leave = leave or bindings.act_on(PAD, typed, held)[0]
            if leave:
                return answer(leave)


if __name__ == '__main__':
    sys.exit(main())
