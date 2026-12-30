"""The gyms' entries: each stream and move of a gym's text compiled to its wire, said by name.

    rows = gym.entries()                              # the robot's own gym: [(label, wire, names)]
    rows = gym.entries(text='(stream_inject ..)')     # a text's alone
"""
import os

from machine.body import mechatronics
from machine.texts import ortho, ortho_read

#: The gyms: the robot's own build's, with the suite's stunts and the clocked gaits, and the dialect's examples.
GYMS = (mechatronics.ROBOT, 'examples')
#: The word a stream's sequence id is said by.
STREAM_NAMES = {201: 'stand', 202: 'sway', 203: 'step', 204: 'walk', 205: 'walk_back'}


def _gym_extra(suite):
    from machine.moves import clocked
    from machine.texts import maneuver
    return '\n' + maneuver.texts(suite) + '\n' + clocked.texts()


def _empty_extra(_suite):
    return ''


_EXTRA_TEXT = (_empty_extra, _gym_extra)


def _source_text(name, texts, suite):
    path = os.path.join(os.path.dirname(ortho_read.FILE), name + '.lisp')
    return ortho_read.source(path, texts) + _EXTRA_TEXT[name == GYMS[0]](suite)


def _use_text(text, _name, _texts, _suite):
    return text


def _load_text(_text, name, texts, suite):
    return _source_text(name, texts, suite)


_PICK_SRC = (_use_text, _load_text)


def _compile_entries(text, name, texts, suite):
    tables, phases = ortho.compiled(_PICK_SRC[text is None](text, name, texts, suite), texts=texts)
    sz = ortho.ROW.size
    stream = [tables[''][i:i + sz] for i in range(0, len(tables['']), sz)]
    return tuple([(STREAM_NAMES.get(ortho.rows(w)[0][0], '#%d' % ortho.rows(w)[0][0]), w,
                   (STREAM_NAMES.get(ortho.rows(w)[0][0], '#%d' % ortho.rows(w)[0][0]),)) for w in stream]
                 + [(n, tables[n], phases[n] + ('rest',)) for n in phases])


def _cached_entries(_text, name, _texts, _suite):
    from machine.texts import kept
    return kept.gym_entries(name, GYMS[0], lambda nm: _compile_entries(None, nm, None, None), (__file__,))


def _custom_entries(text, name, texts, suite):
    return list(_compile_entries(text, name, texts, suite))


_ENTRIES_OF = (_cached_entries, _custom_entries)


def entries(text=None, name=GYMS[0], texts=None, suite=None):
    """[(label, wire, names)]: the gym's entries of `text` - lisp/humanoid/`name`.lisp's, its own with the
    ortho-DSP suite's stunts played on it (`maneuver.texts`) and the kernel's clocked gaits (`clocked.texts`) -, of
    the robot's texts `texts` ({key: text}) and the suite `suite` where given, else their files'."""
    custom = (text is not None) or (texts is not None) or (suite is not None)
    return _ENTRIES_OF[custom](text, name, texts, suite)
