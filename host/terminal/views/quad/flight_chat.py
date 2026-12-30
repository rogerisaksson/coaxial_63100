"""A craft's prompt on its page: its dock (`prompted.Dock`), over what that craft itself can be told.

    dock = flight_chat.dock('aerobat', repertoire.of(flown_mod))     # its words: its model's choice, its rules', its help's

What can be told is read off the craft's own show (`machine.aircraft.repertoire`), so a helicopter offers its funnel and an
aerobat its knife pass. A prompt's word is sent the craft's flight (`flying.Flight.apply`), that flies it after what it was told
before.
"""
from typing import Any

from machine.aircraft import repertoire
from terminal.views import prompted

#: A craft's noun, where its module's name is none.
NOUNS = {'heli700': 'helicopter'}
#: What a prompt of plain words that name nothing is answered.
NOTHING = 'Nothing I fly fits that. Type help for what I can be told.'


def _sent(state, plan):
    """A plan told to the craft's flight and in its chat: a figure after those it is still to fly."""
    ahead = tuple(state.get('told') or ())
    for cmd in plan.get('cmds', ()):
        state['send'](**cmd)
        after = ', after %s' % ', '.join(ahead) if ahead else ''
        prompted.rows(state, ('label', '  cmd: told=%s%s' % (cmd['told'], after)))
    thought = plan['thought']
    prompted.rows(state, (None, thought[:1].upper() + thought[1:]))
    return plan


def heard(state, told, stage):
    """The flight's newest word into the page's `state`: what its craft is still to fly (`told`), and its `stage`. The last of it
    flown, the chat says so: the craft waits for another before it goes back to its program."""
    if state.get('told') and not told:
        prompted.rows(state, ('label', 'Flown. Say another, or the program goes on.'))
    state.update(told=told, stage=stage)


def dock(name, rep):
    """The dock of the craft of the module `name` that can be told `rep` (`repertoire.of`)."""
    noun = str(NOUNS.get(name, name))
    said = {word: act.said for word, act in rep.acts.items()}
    figures = [word for word, act in rep.acts.items() if act.rows]

    def planned(text, state, model):
        """The model's plan of `text`, by the stage the craft is at."""
        from coaxial_ollama import pilot
        return pilot.plan(text, state.get('stage') or 'idle', model, 'model ' + noun, said)

    def ruled(text, _state):
        """The plan of the plain words of `text`."""
        word: Any = repertoire.meant(text, rep.acts)
        return {'thought': NOTHING if word is None else said[word], 'cmds': [] if word is None else [{'told': word}], 'tour': False}
    examples = [*dict.fromkeys(figures[k] for k in (0, len(figures) // 2) if figures), 'the obstacle course', 'help']
    return prompted.Dock(
        '%s CHAT  LLM / AGENT' % noun.upper(), ('name', '%s LLM AGENT - press / to say what to fly, help for all that can be told' % noun.upper()),
        'press / to tell the %s what to fly (e.g. %s)' % (noun, ', '.join('"%s"' % word for word in examples)),
        planned, ruled, _sent, lambda: repertoire.offers(rep.acts), warms=True)
