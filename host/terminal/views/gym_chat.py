"""LLM agent prompt bar, background Ollama plan dispatch, and sliding chat drawer for gym.py."""
import threading
import time

from rich.text import Text

from machine.way import tour
from terminal.ui.stage import hud
from terminal.ui.taskbar import HELP_S, slid

#: The robot's chat's lines, its prompt's among them; its braille's steps a second.
CHAT_ROWS, SPIN_HZ = 4, 8.0
CHAT_GREETING = ('name', 'GYNOID LLM AGENT - press / to prompt, H for autonomous house tour')
#: The drawer's narrowest line, cells.
CHAT_MIN_W = 20


def warm(state):
    """The page's model looked up and loaded off the page's thread (`gynoid.warm`), its name in
    `state['model']`; none here, nothing."""
    state['_chat_closed'] = False
    threading.Thread(target=warmed, args=(state,), daemon=True).start()


def warmed(state):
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


def release(state):
    """The page's model's memory handed back as the page closes (`gynoid.release`); none asked, nothing."""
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


def open_prompt(state):
    """The LLM prompt bar for the robot opened, held motion keys released, the page's
    model warmed while the prompt is typed."""
    state['_chat_closed'] = False
    if state.get('model'):
        warm(state)
    state['llm_prompt'] = {'open': True, 'text': ''}
    pad = state.get('pad')
    if isinstance(pad, dict):
        pad['keys'] = dict.fromkeys(pad.get('keys') or ('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
        pad['last_seen'] = {}
        if pad.get('setpoint') not in (None, (0.0, 0.0, 0.0)) and state.get('body') is not None:
            pad['setpoint'] = (0.0, 0.0, 0.0)
            state['body'].send(twist=(0.0, 0.0, 0.0))


def submit_prompt(state, text=None):
    """A prompt said: the local model asked on a thread of its own when one is here
    (`coaxial_ollama.gynoid`, any language), its plan dispatched on the page's thread as it
    lands (`drain_plan`); none here, the keyword rules (`tour.compile_prompt`)."""
    from coaxial_ollama import gynoid
    q = (text if text is not None else (state.get('llm_prompt') or {}).get('text', '')).strip()
    state['llm_prompt'] = {'open': False, 'text': ''}
    if not q:
        return None
    state['_chat_closed'] = False
    state['llm_prompt_last'] = q
    gen = state['_ask_gen'] = state.get('_ask_gen', 0) + 1
    rows: list = list(state.get('chat_rows') or ())
    rows.append(('value', '> ' + q))
    name = state['model'] = state.get('model') or gynoid.model()
    if name:
        state['chat_rows'] = (rows + [('label', '  thinking (%s) ...' % name)])[-24:]
        state['asking'] = threading.Thread(target=asked, args=(state, q, name, gen), daemon=True)
        state['asking'].start()
        return None
    state['chat_rows'] = rows[-24:]
    return dispatch(state, tour.compile_prompt(q, state.get('now')))


def asked(state, q, name, gen=None):
    """The model's plan of `q` into `state['plan_ready']`; the model failing, the keyword rules'."""
    from coaxial_ollama import gynoid
    from coaxial_ollama.client import OllamaError
    if state.get('_chat_closed') or (gen is not None and state.get('_ask_gen') != gen):
        return
    now = state.get('now') or {}
    try:
        plan = gynoid.plan(q, now.get('doing', 'rest'), name)
    except (OllamaError, OSError, ValueError, RuntimeError):
        plan = tour.compile_prompt(q, now)
    if state.get('_chat_closed') or (gen is not None and state.get('_ask_gen') != gen):
        return
    state['plan_ready'] = plan


def drain_plan(state):
    """A plan the model has landed, dispatched on the page's thread; None with none."""
    plan = state.pop('plan_ready', None)
    return None if plan is None else dispatch(state, plan)


def dispatch(state, plan):
    """A plan into the robot's body and the chat: the tour begun, else each command sent."""
    from terminal.views import gym
    rows: list = list(state.get('chat_rows') or ())
    if plan.get('tour'):
        tr = state['tour'] = tour.HouseTour(loop=True)
        entry = (plan['thought'], tr.last_cmd)
        state['llm_last'] = entry
        state['llm_feed'] = (state.get('llm_feed', []) + [entry])[-8:]
        rows.extend([('label', '  cmd: ' + tr.last_cmd), (None, plan['thought'])])
        state['chat_rows'] = rows[-24:]
        return plan
    gym.cancel_tour(state)
    pad = state.get('pad')
    if isinstance(pad, dict):
        pad['keys'] = dict.fromkeys(pad.get('keys') or ('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
        pad['last_seen'], pad['setpoint'] = {}, (0.0, 0.0, 0.0)
    for cmd in plan.get('cmds', ()):
        cm = tour.format_cmd(cmd, None)
        entry = (plan['thought'], cm)
        state['llm_last'] = entry
        state['llm_feed'] = (state.get('llm_feed', []) + [entry])[-8:]
        rows.append(('label', '  cmd: ' + cm))
        if state.get('body') is not None:
            state['body'].send(**cmd)
    rows.append((None, plan['thought']))
    state['chat_rows'] = rows[-24:]
    return plan


def refused_told(state, now):
    """A refusal into the chat pane, once per reason: the say's answer lives where the prompt was
    typed - on the status row alone, 25 characters, 'lay on floor' looked like nothing happening."""
    why = (now or {}).get('refused')
    if why and why != state.get('refused_shown'):
        state['refused_shown'] = why
        state['chat_rows'] = (list(state.get('chat_rows') or ()) + [('label', 'REFUSED: %s' % why)])[-24:]


def drawer(state, now):
    """The rows the robot's chat takes under the viewport at the clock `now`: CHAT_ROWS and its frame as
    much as is up, slid as ?'s help (`taskbar.slid`) - up while its prompt is open and HELP_S
    after its last line, the greeting's as the page opens."""
    held = state.setdefault('drawer', {'up': 0.0, 'framed': now, 'last': None, 'said': now})
    last = (state.get('chat_rows') or [None])[-1]
    if last is not held['last']:
        held['last'], held['said'] = last, now
    wanted = bool((state.get('llm_prompt') or {}).get('open')) or now - held['said'] < HELP_S
    held['rows'] = round(slid(held, wanted, now) * (CHAT_ROWS + 2))
    return held['rows']


def chat_box(state, width=80):
    """The robot's chat's transcript and prompt, its lead a braille turning (`recorder.SPIN`)."""
    from terminal.ui.recorder import SPIN
    rows: list = list(state.get('chat_rows') or (CHAT_GREETING,))
    tail = rows[-(CHAT_ROWS - 1):]
    while len(tail) < CHAT_ROWS - 1:
        tail.insert(0, ('label', ''))
    body = Text(no_wrap=True, overflow='ellipsis')
    room = max(CHAT_MIN_W, width - 4)
    for i, (style, line) in enumerate(tail):
        if i:
            body.append('\n')
        body.append(str(line)[:room], style=style or 'value')
    lp = state.get('llm_prompt') or {}
    open_p, entry = bool(lp.get('open')), str(lp.get('text', ''))
    blink = int(time.monotonic() * 2.0) % 2 == 0
    lead = SPIN[int(time.monotonic() * SPIN_HZ) % len(SPIN)]
    body.append('\n')
    body.append('  %s ' % lead, style='value')
    if open_p or entry:
        body.append(entry[:max(1, room - 6)], style='value')
        body.append('_' if (open_p and blink) else ' ', style='value')
    else:
        body.append('press / to talk to the robot (e.g. "lie on the bed", "sit in the chair", "tour")'[:max(1, room - 5)],
                    style='label')
    return hud('GYNOID CHAT  LLM / AGENT', [body])
