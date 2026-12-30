"""A craft's prompt in the operator's own words: the local chat model picks what it flies.

Any language; the choice held to what that craft can be told (`machine.aircraft.repertoire`), 'none' when nothing fits, the
help when that is asked for. The model, its load and its release are the robot's prompt's (`coaxial_ollama.gynoid`).

    plan = pilot.plan('two flips please', 'hover', name, 'helicopter', {'double-flip': 'two flips on end', ..})
"""
from coaxial_ollama import gynoid

#: An airman's Swedish the model puts into English wrong: "slå två volter" was heard as a pirouette, and as two rolls.
SWEDISH = 'volt: flip, somersault; dubbelvolt, två volter: double flip; roll, rolla: roll; dubbelroll, rolla två varv: double roll; dyk: dive; gunga: rock; sväva: hover, soar; snurra: spin'
SYSTEM = ('You map what an operator tells a %s, in any language, to exactly one of the things it can fly. Put what is said into English '
          'first, then pick the thing that comes nearest to it. Pick "none" only where no way of flying is meant (cooking, baking, chatter), '
          'and "%s" only for a question about what it can do or be told. Swedish words of flying - %s. What it can fly: %s. Answer JSON {"english": ..., "op": ...}.')


def plan(text, doing, name, craft, said, timeout=60.0):
    """The page's plan {'thought', 'cmds', 'tour'} of the operator's `text`, the `craft` at its stage `doing` now, as the model
    `name` chooses among the words of `said` {a word: what it flies}; none that fit, nothing told."""
    system = SYSTEM % (craft, gynoid.HELP, SWEDISH, '; '.join('%s: %s' % row for row in said.items()))
    op = gynoid.picked(name, system, '%s (the craft is now at: %s)' % (text, doing), said, timeout, englished=True)
    if op == gynoid.HELP:
        return dict(gynoid.HELP_PLAN)
    if op is None:
        return {'thought': 'Nothing I fly fits that. Type help for what I can be told.', 'cmds': [], 'tour': False}
    return {'thought': said[op], 'cmds': [{'told': op}], 'tour': False}
