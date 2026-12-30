#!/usr/bin/env python3
"""The crafts' mechanics held still, at a commit that changes one: what stands in what, what bends.

    lines = crafts_held.asked(paths)                  # what is wrong with each craft the changed `paths` reach, a line each: the pre-commit hook's
    python -X utf8 host/tools/dev/crafts_held.py      # every craft, changed or not; 1 where something is wrong

The heliquad and the 700 class helicopter by their solids (`tools.render.heliquad_held`, `heli_checked`): no part in another at rest or at the ends of its ways, no print that asks for a
support, no bare pole near another's, no lead that rubs, a frame that bears its rotors. The crafts drawn of primitives by their faces (`tools.render.crafts_drawn`): nothing that moves goes through the frame, the feet
are the lowest, a quad's arms bear its rotors. What they do moving is their suites', flown in MuJoCo. Each is tried in a process of its own that holds itself to its
memory, once for its files as they stand (KEPT); those of solids need the CAD kernel, and are told where this Python has none.
"""
import hashlib
import importlib.util
import json
import os
import subprocess
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO  # noqa: E402
from tools.dev.suites_views import CAD  # noqa: E402

#: What every craft is made of; what those of solids are cut and tried with, and tried by.
_ALL = ('host/machine/aircraft/crafts.toml', 'host/machine/library/', 'host/machine/body/structural.py')
_CUT = tuple('host/tools/render/%s.py' % name for name in (
    'cad', 'primitives', 'crossings', 'overhung', 'eased', 'craft_prints', 'shells', 'topo_rings', 'faceted', 'scooped', 'gimbal_eyes', 'domed', 'sketched', 'craft_boxes', 'board_parts', 'board_solid', 'board_sink'))
SOLID = {'heliquad': 'tools.render.heliquad_held', 'heli700': 'tools.render.heli_checked'}
#: {a craft: (the module that tries it, what that is told, the beginnings of its files' paths)}.
CRAFTS = {
    'heliquad': (SOLID['heliquad'], (), (
        'host/tools/render/heliquad_', 'host/machine/aircraft/heliquad_', 'host/machine/aircraft/heliquad/', 'host/coaxial/graphics/heliquad_moved.py',
        'host/coaxial/graphics/eyes_moved.py', *_CUT)),
    'heli700': (SOLID['heli700'], (), (
        'host/tools/render/heli_', 'host/machine/aircraft/heli_form/', *('host/tools/render/%s.py' % name for name in (
            'cad_shapes', 'fasteners', 'quarter_turn', 'ball_links', 'honeycombs', 'cabled', 'banded')), *_CUT)),
    **{name: ('tools.render.crafts_drawn', (name,), (
        'host/tools/render/crafts_drawn.py', 'host/tools/render/clips.py', 'host/machine/aircraft/%s' % name, 'host/coaxial/graphics/%s.py' % drawn))
       for name, drawn in (('quad', 'quadcopter'), ('helicopter', 'helicopter'), ('ornithopter', 'ornithopter'), ('aerobat', 'aerobat'))}}
#: Where what a craft's files were as nothing was found wrong is kept; how long one may take, s: the heliquad's parts cut anew and tried, on a loaded desk.
KEPT, MOST_S = os.path.join(REPO, '.cache', 'crafts_held.json'), 1800


def reached(paths):
    """The crafts the changed `paths` reach."""
    return [name for name, (_module, _told, begins) in CRAFTS.items() if any(path.startswith(begins + _ALL) for path in paths)]


def _digest(name):
    """What the files of the craft `name` are known by as they stand in the working tree."""
    begins, said = CRAFTS[name][2] + _ALL, hashlib.sha1()
    listed = subprocess.run(['git', 'ls-files', '-z', '--cached', '--others', '--exclude-standard', 'host'], cwd=REPO, capture_output=True, check=True).stdout.decode('utf-8').split('\0')
    for path in sorted(p for p in set(listed) if p and p.startswith(begins)):
        full = os.path.join(REPO, *path.split('/'))
        if os.path.exists(full):
            with open(full, 'rb') as f:
                said.update(path.encode() + b'\0' + f.read().replace(b'\r\n', b'\n'))
    return said.hexdigest()


def _held():
    """{a craft: what its files were as nothing was found wrong}, {} where none is kept."""
    try:
        with open(KEPT, encoding='utf-8') as f:
            return dict(json.load(f))
    except (OSError, ValueError):
        return {}


def tried(name):
    """[a line]: what is wrong with the craft `name`, tried now."""
    module, told, _begins = CRAFTS[name]
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in (HOST, os.environ.get('PYTHONPATH')) if p))
    try:
        run = subprocess.run([sys.executable, '-X', 'utf8', '-m', module, *told], cwd=HOST, env=env, capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=MOST_S)
    except subprocess.TimeoutExpired:
        return ['%s: not tried through in %d s' % (name, MOST_S)]
    if run.returncode == 0:
        return []
    lines = [line.rstrip() for line in (run.stdout + '\n' + run.stderr).splitlines() if line.strip() and 'nothing found wrong' not in line]
    return ['%s: %s' % (name, line) for line in lines] or ['%s: exit %d and no word' % (name, run.returncode)]


def asked(paths, say=print):
    """[a line]: what is wrong with each craft the changed `paths` reach; one whose files stand as they did when nothing was found wrong is not tried again."""
    kept, out = _held(), []
    for name in reached(paths):
        now = _digest(name)
        if kept.get(name) == now:
            continue
        if name in SOLID and importlib.util.find_spec(CAD) is None:
            say('crafts: the %s not held still here: this Python has no %s' % (name, CAD))
            continue
        lines = tried(name)
        out += lines
        kept.update({} if lines else {name: now})
    os.makedirs(os.path.dirname(KEPT), exist_ok=True)
    with open(KEPT, 'w', encoding='utf-8') as f:
        json.dump(kept, f, indent=1)
    return out


def main():
    wrong = [line for name in CRAFTS for line in tried(name)]
    print('\n'.join(wrong) or '%d crafts held still, nothing found wrong' % len(CRAFTS))
    return int(bool(wrong))


if __name__ == '__main__':
    sys.exit(main())
