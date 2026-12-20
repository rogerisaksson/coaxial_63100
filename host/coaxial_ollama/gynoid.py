"""The robot's prompt in the operator's own words: the local chat model picks one row of its catalog.

Any language; the catalog `machine.texts.says` - errands, stunts, behaviours, gaits, takes, the page's
programs, every one generated from the code that plays it -, the answer held to them by a JSON
Schema enum (ollama's structured outputs), null when nothing fits.

    name = gynoid.model()                                          # the model to ask, None with none
    gynoid.warm(name)                                              # loaded before the first prompt
    plan = gynoid.plan('lie down on the floor', 'rest', name)      # {'thought', 'cmds', 'tour'}
    gynoid.release(name)                                           # its memory back now
"""
import json
import urllib.request

from machine.rig import links

HOST = links.OLLAMA
#: The page's own models, the first pulled asked, else the chat's default (`model`).
MODELS = ('gemma4:e4b',)
#: The warm load and every ask alike - another num_ctx reloads the weights; the prompt 963 tokens.
#: A page killed before `release` frees its model after KEEP; the prompt bar's / warms it anew.
NUM_CTX, KEEP = 4096, '5m'
#: A row's clause in the prompt, characters at the most: every op's is sent with every ask, NUM_CTX holding them all.
CLAUSE = 110


def _names(path, timeout):
    with urllib.request.urlopen(HOST + path, timeout=timeout) as reply:
        return [m.get('name', '') for m in json.loads(reply.read().decode('utf-8')).get('models', [])]


def model(timeout=0.5):
    """The model to ask: the first of MODELS pulled, else the chat's own default; None with neither.
    One model loaded at a time here (OLLAMA_MAX_LOADED_MODELS 1): the page's evicts the chat's."""
    from coaxial_ollama.__main__ import DEFAULT_MODEL
    try:
        pulled = _names('/api/tags', timeout)
    except (OSError, ValueError):
        return None
    return next((m for m in MODELS + (DEFAULT_MODEL,) if m in pulled), None)


def warm(name):
    """`name` loaded and held KEEP, before a prompt waits on its load."""
    from coaxial_ollama.client import Ollama
    Ollama(name, num_ctx=NUM_CTX, keep_alive=KEEP).preload()


def release(name, timeout=5.0):
    """`name`'s memory handed back now, whatever KEEP was."""
    from coaxial_ollama.client import Ollama
    Ollama(name, num_ctx=NUM_CTX, timeout=timeout).unload()


def choices(rows=None):
    """{op: its row} a prompt may choose: every row of the robot's catalog but the loop's raw words."""
    from machine.texts import says
    return {r['op']: r for r in (says.catalog() if rows is None else rows) if r['kind'] != 'word'}


def command(row):
    """What the loop or the page hears for `row`: a take's rows as the bench says them (`takes.told`),
    else its catalog command."""
    from machine.texts import takes
    return takes.told(row['op']) if row['kind'] == 'take' else dict(row['command'])


def _brief(text):
    """First clause of a catalog row's `said` text, trimmed for the model's prompt."""
    head = text.split('. ')[0].split('; ')[0].strip()
    return head[:CLAUSE].rstrip(' ,:-') if len(head) > CLAUSE else head


def plan(text, doing, name, rows=None, timeout=60.0):
    """The page's plan {'thought', 'cmds', 'tour'} of the operator's `text`, the robot's `doing` now, as the
    model `name` chooses among `choices`; 'none' or null chosen, nothing moves."""
    from coaxial_ollama.client import Ollama
    from machine.law import se2
    rows = choices(rows)
    from_posture = {op: posture for posture, op in se2.RISE_OF.items()}
    # 'none' in a string enum alongside the ops: gemma4:e4b skips null in mixed-type enums when
    # think=False, while rows.get still treats both 'none' and JSON null as no-op. Each op's
    # description is trimmed to its opening clause with its RISE_OF posture noted; mocap takes
    # stay listed after so they never crowd out the robot's own rows.
    schema = {'type': 'object', 'properties': {'op': {'type': 'string', 'enum': ['none'] + list(rows)}},
              'required': ['op']}
    lines = []
    for op, r in rows.items():
        if r['kind'] == 'take':
            continue
        when = ' (when robot is %s)' % from_posture[op] if op in from_posture else ''
        lines.append('%s%s: %s' % (op, when, _brief(r['said'])))
    own = '; '.join(lines)
    system = ('You map what an operator tells a humanoid robot, in any language, to exactly one operation '
              'name or "none". Choose "none" for anything not in the robot\'s body operations (such as '
              'cooking, baking, questions, chatter). Use the robot\'s current posture to pick the matching '
              'rise operation (for example rise_floor when floor_rest, rise_chair when seated, rise_bed '
              'when bed_rest). Robot operations: ' + own + ". Mocap takes (only if the operator explicitly "
              'asks for that recorded take): '
              + ', '.join(op for op, r in rows.items() if r['kind'] == 'take') + '. Answer JSON {"op": ...}.')
    reply = Ollama(name, fmt=schema, timeout=timeout, num_ctx=NUM_CTX, think=False, keep_alive=KEEP).chat(
        [{'role': 'system', 'content': system}, {'role': 'user', 'content': '%s (the robot is now: %s)' % (text, doing)}])
    row = rows.get(json.loads(reply.get('content') or '{}').get('op'))
    if row is None:
        return {'thought': 'Nothing of mine fits that.', 'cmds': [], 'tour': False}
    cmd = command(row)
    tour = bool(cmd.pop('tour', False))
    return {'thought': row['said'], 'cmds': [cmd] if cmd else [], 'tour': tour}
