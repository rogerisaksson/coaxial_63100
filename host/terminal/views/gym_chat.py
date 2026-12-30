"""The robot's prompt on its page: what a plan sends its body, and what it can be told.

    DOCK.open(state) | DOCK.submit(state, 'lie on the bed') | DOCK.helped(state, PAD)       # `prompted.Dock`'s

The model asked is `coaxial_ollama.gynoid`'s, over the robot's catalog (`machine.texts.says`); with none here the plain words'
rules (`tour.compile_prompt`).
"""
import functools

from machine.way import tour
from terminal.views import prompted

CHAT_GREETING = ('name', 'GYNOID LLM AGENT - press / to prompt, H for autonomous house tour')
CHAT_ROWS, SPIN_HZ = prompted.CHAT_ROWS, prompted.SPIN_HZ
#: The help's headings over the robot's words, by their kind in its catalog.
HEADINGS = (('GO AND STAND', ('errand', 'gait', 'program')), ('MOVES', ('stunt', 'behavior')), ('TAKES', ('take',)))
#: The first heading's words told as the help's reader sees them done: the catalog has them as the code's own docstrings do.
SEEN = {'sit_chair': 'walks to the nearest chair and sits down', 'lie_bed': 'walks to the bed and lies down there',
        'leg_bed': 'sits down on the edge of the bed and swings both legs up', 'exit_door': 'walks out through the nearest door',
        'stand': 'stands still', 'sway': 'sways from sole to sole, taking no step', 'step': 'steps slowly ahead', 'walk': 'walks ahead at a normal pace',
        'walk_back': 'walks backwards', 'tour': 'a tour of the house, one thing done after another'}


@functools.lru_cache(maxsize=1)
def offers():
    """What the robot can be told, {a heading: {a word: what it is}}, off its catalog: the rows its model picks among."""
    from coaxial_ollama import gynoid
    rows = gynoid.choices().values()
    return {heading: {row['op'].replace('_', ' '): SEEN.get(row['op'], row['said']) for row in rows if row['kind'] in kinds}
            for heading, kinds in HEADINGS}


def _planned(text, state, name):
    """The model `name`'s plan of `text`, by what the robot is doing."""
    from coaxial_ollama import gynoid
    return gynoid.plan(text, (state.get('now') or {}).get('doing', 'rest'), name)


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


DOCK = prompted.Dock('GYNOID CHAT  LLM / AGENT', CHAT_GREETING,
                     'press / to talk to the robot (e.g. "lie on the bed", "sit in the chair", "tour", "help")',
                     _planned, lambda text, state: tour.compile_prompt(text, state.get('now')), dispatch, offers)
warm, warmed, release, submit_prompt, asked = DOCK.warm, DOCK.warmed, DOCK.release, DOCK.submit, DOCK.asked
drain_plan, drawer, chat_box = DOCK.drain, DOCK.drawer, DOCK.box


def open_prompt(state):
    """The robot's prompt opened, held motion keys released."""
    DOCK.open(state)
    pad = state.get('pad')
    if not isinstance(pad, dict):
        return
    pad['keys'] = dict.fromkeys(pad.get('keys') or ('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
    pad['last_seen'] = {}
    if pad.get('setpoint') not in (None, (0.0, 0.0, 0.0)) and state.get('body') is not None:
        pad['setpoint'] = (0.0, 0.0, 0.0)
        state['body'].send(twist=(0.0, 0.0, 0.0))
