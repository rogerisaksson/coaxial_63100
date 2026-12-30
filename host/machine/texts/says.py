"""What the robot can be told, scanned from the sources themselves - no register written by hand.

    rows = says.catalog()          # [{op, kind, command, said, ..}], JSON-able, for the local LLM or MCP
    python -m machine.texts.says         # the catalog served as JSON

A row's kind and its source: 'errand' walks to a thing (`dock.docks`, what affords it
`furniture_boxes.GOES`); 'stunt' plays a suite patch where the robot stands (`maneuver.PLAYED`, the furniture
its eyes see its seat); 'gait' a stream of the robot's texts; 'behavior' any other text of the robot's
gym (`sprung.entries`, its phases); 'take' a mocap take said at its beats (`machine.texts.takes`); 'word' the
loop's own command vocabulary (`sprung.HEARD`); 'program' the page's own (`tour.HouseTour`). A row's `said` is
its source's own words: a text's comment above its (defbehavior ..), an affordance's docstring, a stunt's
patch. A row's `command` what hears it: a gait the robot's keys drive its twist (`se2.NOMINAL_TWIST`), the
rest a say. A say out of reach is refused by name at the say, the refusal text the answer.
"""
import functools
import glob
import json
import os
import re


@functools.lru_cache(maxsize=1)
def _comments():
    """{name: the ;; comment over its (defbehavior name ..) or (defpatch name ..)} of the robot's texts and
    the suite's (lisp/humanoid/*.lisp, lisp/humanoid/suite/*.lisp), its gym slot ('9: hop: ') cut; a (defbehavior
    hop (extends hop)) passed over, its comment the specialization's ('propulsion spring specialization')."""
    out, here = {}, os.path.dirname(os.path.dirname(__file__))
    for path in sorted(glob.glob(os.path.join(os.path.dirname(here), 'lisp', 'humanoid', '*.lisp')) + glob.glob(os.path.join(os.path.dirname(here), 'lisp', 'humanoid', 'suite', '*.lisp'))):
        with open(path, encoding='utf8') as f:
            lines = f.read().splitlines()
        for k, line in enumerate(lines):
            m = re.match(r'\((?:defbehavior|defpatch)\s+([\w-]+)(\s+\(extends\s+([\w-]+))?', line)
            if m is None or m.group(3) == m.group(1):
                continue
            j, said = k - 1, []
            while j >= 0 and lines[j].startswith(';;'):
                said.insert(0, lines[j][2:].strip())
                j -= 1
            if said:
                out.setdefault(m.group(1), re.sub(r'^\d+:\s*(%s:\s*)?' % re.escape(m.group(1)), '', ' '.join(said)))
    return out


def _errands(docks):
    """The rows of the errands the robot walks to a dock."""
    from machine.way import furniture_boxes
    rows = []
    for sc in docks:
        affords, _itself, faces = furniture_boxes.GOES.get(sc, furniture_boxes.NONE)
        doc = (affords.__doc__ or '').strip().split('\n')[0]
        rows.append({'op': sc, 'kind': 'errand', 'command': {'say': sc}, 'optional': {'at': 'the (x, z) of the thing meant'},
                     'affords': affords.__name__, 'faces': faces.__name__, 'source': 'dock.docks',
                     'said': 'walks to the nearest thing among the robot\'s own that affords it - %s' % doc})
    return rows


def _stunts(docks, said):
    """The rows of the stunts played where the robot is, each patch's words (`said`) told once."""
    from machine.texts import maneuver
    rows, seen_patch = [], set()
    for name, (patch, under, stages) in maneuver.PLAYED.items():
        if name in docks:
            continue
        desc = name.replace('_', ' ') if patch in seen_patch else said.get(patch, name.replace('_', ' '))
        seen_patch.add(patch)
        rows.append({'op': name, 'kind': 'stunt', 'command': {'say': name}, 'patch': patch,
                     'rises_from': under, 'phases': sorted(set(stages.values())), 'source': 'maneuver.PLAYED',
                     'said': desc})
    return rows


def _gym_rows(told, said, texts, suite):
    """The rows of the gym's entries but those `told` already: a gait by the twist that asks it, a behaviour by its name."""
    from machine.law import se2
    from machine.process import sprung
    rows = []
    for label, _wire, names in sprung.entries(texts=texts, suite=suite):
        if label in told:
            continue
        told.add(label)
        gait = len(names) == 1 and names[0] == label
        twist = se2.NOMINAL_TWIST.get(str(label))
        rows.append({'op': label, 'kind': 'gait' if gait else 'behavior',
                     'command': {'say': label} if twist is None else {'twist': twist},
                     **({} if gait else {'phases': list(names)}), 'source': 'sprung.entries',
                     'said': said.get(str(label), str(label).replace('_', ' '))})
    return rows


def catalog(texts=None, suite=None):
    """The rows of everything the robot can be told, scanned live from its texts, the suite, the docks,
    the takes and the loop's words; `texts` and `suite` its own where given, else their files'."""
    import numpy as np
    from machine.way import dock, tour
    from machine.texts import takes
    from machine.process import sprung
    said, docks = _comments(), dock.docks()
    rows = _errands(docks) + _stunts(docks, said)
    rows += _gym_rows({r['op'] for r in rows}, said, texts, suite)
    for name in sorted(set(k[:-2] for k in np.load(takes.FILE).files if k.endswith('_t'))):
        rows.append({'op': name, 'kind': 'take', 'command': {'take': name}, 'source': 'machine.texts.takes',
                     'said': 'the mocap take %s' % name.replace('_', ' ')})
    rows.append({'op': 'tour', 'kind': 'program', 'command': {'tour': True}, 'source': 'tour.HouseTour',
                 'said': (tour.__doc__ or 'the house tour').strip().split('\n')[0]})
    rows.append({'op': 'heard', 'kind': 'word', 'command': {w: '...' for w in sprung.HEARD}, 'source': 'sprung.HEARD',
                 'said': 'the loop\'s command words'})
    return rows


def main():
    print(json.dumps(catalog(), indent=1))


if __name__ == '__main__':
    main()
