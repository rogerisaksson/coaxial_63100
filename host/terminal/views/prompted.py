"""A page's prompt and its chat: typed on /, answered off the page's thread, told to its machine.

    DOCK = prompted.Dock(title, greeting, hint, plan, rules, send, offers)      # one a machine: the robot's, each craft's
    DOCK.open(state); DOCK.typed(state, key); DOCK.submit(state, 'do a flip')   # a prompt, by its keys or said whole
    DOCK.drain(state)                                    # each frame: a plan the model has landed, sent
    below = DOCK.drawer(state, now); box = DOCK.box(state, width)               # the chat under the view
    pad = DOCK.helped(state, PAD)                        # the page's keys, or what its machine can be told, on ?

The dock says who answers and who is told; where a prompt stands is in the page's `state`. What a machine can be told is its own
(`offers`): the words its model picks among, the rules' where none is here, the help's.
"""
import textwrap
import threading
import time
from typing import Callable, NamedTuple

from rich.text import Text

from terminal.ui import bindings
from terminal.ui.stage import hud
from terminal.ui.taskbar import HELP_S, slid

#: The chat's lines on the screen, its prompt's among them, and those kept; its braille's steps a second.
CHAT_ROWS, KEPT_ROWS, SPIN_HZ = 4, 24, 8.0
#: The drawer's narrowest line, cells.
CHAT_MIN_W = 20
#: Asked for in so many words, the help needs no model.
HELP_WORDS = frozenset(('help', 'commands', '?'))
#: The most rows a heading of the help has, a word a row; more words are laid side by side, so many cells of them a row: a third
#: of a wide terminal's, the robot's three headings.
HELP_ROWS, HELP_CELLS = 12, 56
#: A space no row is broken at.
HARD = '\u00a0'


def rows(state, *more):
    """`more` lines, (their style, their words) each, at the end of the page's chat."""
    state['chat_rows'] = (list(state.get('chat_rows') or ()) + list(more))[-KEPT_ROWS:]


def asks_help(text):
    """Whether `text` asks for the help in so many words."""
    return text.strip().lower() in HELP_WORDS


def side_by_side(words):
    """`words` in rows of HELP_CELLS, a comma between."""
    whole = ', '.join(word.replace(' ', HARD) for word in words)                 # no word of two broken in the middle
    return tuple(('', row.replace(HARD, ' ').rstrip(',')) for row in textwrap.wrap(whole, HELP_CELLS, break_long_words=False, break_on_hyphens=False))


class Dock(NamedTuple):

    """A machine's prompt: its chat's `title`, its `greeting` line (style, words), what its empty prompt says (`hint`); `plan` (what
    is typed, the state, the model) the model's plan of it, `rules` (what is typed, the state) the plain words' where there is
    none; `send` (state, plan) tells the machine; `offers` () what it can be told, {a heading: {a word: what it is}}; whether the
    model is loaded as the prompt opens (`warms`), or by the page."""

    title: str
    greeting: tuple
    hint: str
    plan: Callable
    rules: Callable
    send: Callable
    offers: Callable
    warms: bool = False

    def warm(self, state):
        """The model looked up and loaded off the page's thread (`gynoid.warm`), its name in `state['model']`; none here, nothing."""
        state['_chat_closed'] = False
        threading.Thread(target=self.warmed, args=(state,), daemon=True).start()

    def warmed(self, state):
        """... on that thread."""
        from coaxial_ollama import gynoid
        from coaxial_ollama.client import OllamaError
        if state.get('_chat_closed'):
            return
        name = state.get('model') or gynoid.model()
        if state.get('_chat_closed'):
            return
        state['model'] = name
        if name:
            try:
                gynoid.warm(name)
            except (OllamaError, OSError):
                pass

    def release(self, state):
        """The model's memory handed back as the page closes (`gynoid.release`); none asked, nothing."""
        from coaxial_ollama import gynoid
        from coaxial_ollama.client import OllamaError
        state['_chat_closed'] = True
        state['_ask_gen'] = state.get('_ask_gen', 0) + 1
        state.pop('plan_ready', None)
        if state.get('model'):
            try:
                gynoid.release(state['model'])
            except (OllamaError, OSError):
                pass

    def open(self, state):
        """The prompt opened, the model warmed while it is typed."""
        state['_chat_closed'] = False
        if self.warms or state.get('model'):
            self.warm(state)
        state['llm_prompt'] = {'open': True, 'text': ''}

    def is_open(self, state):
        """Whether the prompt takes the page's keys."""
        return bool((state.get('llm_prompt') or {}).get('open'))

    def typed(self, state, key):
        """`key` into the open prompt: Enter says it, Esc shuts it, Backspace takes a character back, another is one."""
        prompt = state['llm_prompt']
        if key in ('\r', '\n'):
            self.submit(state)
        elif key == '\x1b':
            prompt.update(open=False)
        elif key in ('\x08', '\x7f'):
            prompt.update(text=prompt['text'][:-1])
        elif isinstance(key, str) and len(key) == 1 and key.isprintable():
            prompt['text'] += key

    def submit(self, state, text=None):
        """A prompt said: the local model asked on a thread of its own when one is here, any language, its plan sent on the page's
        thread as it lands (`drain`); none here, the plain words' rules. The help asked for by name is shown at once."""
        from coaxial_ollama import gynoid
        q = (text if text is not None else (state.get('llm_prompt') or {}).get('text', '')).strip()
        state['llm_prompt'] = {'open': False, 'text': ''}
        if not q:
            return None
        state['_chat_closed'] = False
        state['llm_prompt_last'] = q
        gen = state['_ask_gen'] = state.get('_ask_gen', 0) + 1
        rows(state, ('value', '> ' + q))
        if asks_help(q):
            return self.sends(state, dict(gynoid.HELP_PLAN))
        name = state['model'] = state.get('model') or gynoid.model()
        if not name:
            return self.sends(state, self.rules(q, state))
        rows(state, ('label', '  thinking (%s) ...' % name))
        state['asking'] = threading.Thread(target=self.asked, args=(state, q, name, gen), daemon=True)
        state['asking'].start()
        return None

    def asked(self, state, q, name, gen=None):
        """The model's plan of `q` into `state['plan_ready']`; the model failing, the rules'."""
        from coaxial_ollama.client import OllamaError

        def over():
            """Whether the page has closed, or another prompt come since."""
            return state.get('_chat_closed') or (gen is not None and state.get('_ask_gen') != gen)
        if over():
            return
        try:
            plan = self.plan(q, state, name)
        except (OllamaError, OSError, ValueError, RuntimeError):
            plan = self.rules(q, state)
        if not over():
            state['plan_ready'] = plan

    def drain(self, state):
        """A plan the model has landed, sent on the page's thread; None with none."""
        plan = state.pop('plan_ready', None)
        return None if plan is None else self.sends(state, plan)

    def sends(self, state, plan):
        """A plan carried out: the machine told, or its help shown."""
        if not plan.get('help'):
            return self.send(state, plan)
        rows(state, (None, plan['thought']))
        state['words'] = self.offers()
        bindings.UX.update(help=True, keyed=time.monotonic())
        return plan

    def helped(self, state, pad):
        """`pad` as this frame's help has it: the page's keys, or after the help was asked for in the prompt what its machine can
        be told, a heading a column, till that is down again."""
        if not (bindings.UX['help'] or bindings.UX['up'] > 0.0):
            state.pop('words', None)
        if 'words' not in state:
            return pad
        return dict(pad, groups=tuple((heading, tuple(said.items()) if len(said) <= HELP_ROWS else side_by_side(said))
                                      for heading, said in state['words'].items()))

    def drawer(self, state, now):
        """The rows the chat takes under the viewport at the clock `now`: CHAT_ROWS and its frame as much as is up, slid as ?'s
        help (`taskbar.slid`) - up while the prompt is open and HELP_S after its last line, the greeting's as the page opens."""
        held = state.setdefault('drawer', {'up': 0.0, 'framed': now, 'last': None, 'said': now})
        last = (state.get('chat_rows') or [None])[-1]
        if last is not held['last']:
            held['last'], held['said'] = last, now
        wanted = self.is_open(state) or now - held['said'] < HELP_S
        held['rows'] = round(slid(held, wanted, now) * (CHAT_ROWS + 2))
        return held['rows']

    def box(self, state, width=80):
        """The chat's transcript and prompt, its lead a braille turning (`recorder.SPIN`)."""
        from terminal.ui.recorder import SPIN
        said: list = list(state.get('chat_rows') or (self.greeting,))
        tail = said[-(CHAT_ROWS - 1):]
        tail = [('label', '')] * (CHAT_ROWS - 1 - len(tail)) + tail
        room = max(CHAT_MIN_W, width - 4)
        body = Text.assemble(*(('%.*s\n' % (room, line), style or 'value') for style, line in tail), no_wrap=True, overflow='ellipsis')
        entry = str((state.get('llm_prompt') or {}).get('text', ''))
        clock = time.monotonic()
        body.append('  %s ' % SPIN[int(clock * SPIN_HZ) % len(SPIN)], style='value')
        if self.is_open(state) or entry:
            body.append(entry[:max(1, room - 6)], style='value')
            body.append('_' if self.is_open(state) and int(clock * 2.0) % 2 == 0 else ' ', style='value')
        else:
            body.append(self.hint[:max(1, room - 5)], style='label')
        return hud(self.title, [body])

