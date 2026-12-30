#!/usr/bin/env python3
"""PreToolUse hook: a finite element solve that no check of its mesh stands before is denied.

The user's rule: no finite elements run on a mesh that has not been validated first. The tree's own solvers ask
`mesh_checked` themselves (`tools/render/topo_solve.py`, `shells.py`, `fe_sections.py`); what gets round them is a script of
one's own that brings in a solver. So the command is read: the Python it holds, each script it runs and what lies beside
that script and is brought in by it. One that brings in a solver and never calls `mesh_checked`, or runs a mesher or a
solver of another's, is denied. Reads the hook's JSON on stdin; silent on all else.

    from tools.dev import solver_first
    solver_first.brought(text)            # the first solver Python `text` brings in with no check asked, '' for none
"""
import json
import os
import re
import sys

#: What brings in a solver of a field, or a mesher or solver of another's, at the beginning of a statement.
SOLVER_RE = re.compile(
    r'(?m)(?:^|[;:\'"(])[ \t]*(?:from[ \t]+(scipy\.sparse\.linalg|dolfinx|fenics|sfepy|getfem|gmsh|pygmsh|tetgen|pygalmesh|solidspy|calfem)\b'
    r'|from[ \t]+(scipy\.sparse)[ \t]+import[^\n]*\blinalg\b|import[ \t]+(scipy\.sparse\.linalg|dolfinx|fenics|sfepy|getfem|gmsh|pygmsh|tetgen|pygalmesh|solidspy|calfem)\b'
    r'|from[ \t]+(skfem)[ \t]+import[^\n]*\b(?:solve|condense)\b)')
#: A mesher or a solver run as a program of its own.
PROGRAM_RE = re.compile(r'(?:^|[;&|(\n])[ \t]*(?:"[^"\n]*[\\/])?(ccx|gmsh|ElmerSolver|ElmerGrid|tetgen|netgen|abaqus|getdp)(?:\.exe)?"?(?=[ \t]|$)')
#: An interpreter, and a script's name in a command.
PYTHON_RE, SCRIPT_RE = re.compile(r'(?:^|[\s;&|(\\/])(?:py|python[\d.]*)(?:\.exe)?\b'), re.compile(r'"([^"\n]+\.py)"|\'([^\'\n]+\.py)\'|([^\s"\';&|()<>]+\.py)\b')
#: What asks the check; the modules whose solve is on no mesh, with why.
CHECKED_RE, APART = re.compile(r'\bmesh_checked\.(?:surface|bricks|frame|raster)\('), {'face_plates.py': "a spline's least squares"}
#: A module brought in from beside a script.
BESIDE_RE = re.compile(r'(?m)^[ \t]*(?:from[ \t]+(\w+)[ \t]+import|import[ \t]+(\w+))')
#: How much of a script is read, bytes.
READ = 2_000_000

REASON = (
    'No finite elements on a mesh that has not been validated first (CLAUDE.md): %s brings in %s with no check of its mesh. Solve through '
    'tools.render.topo_solve.moved or tools.render.shells.Frame, which check it themselves, or call tools.render.mesh_checked (surface, bricks, '
    'frame) on the mesh before a matrix is laid. A part is a closed solid of tools.render.cad, never loose triangles.')


def brought(text):
    """The first solver Python `text` brings in where it asks no check, '' for none."""
    hit = None if CHECKED_RE.search(text) else SOLVER_RE.search(text)
    return next(filter(None, hit.groups()), '') if hit else ''


def _text(path):
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            return f.read(READ)
    except OSError:
        return ''


def _windows(path):
    """A path as Windows opens it where the command told it Git Bash's way."""
    return re.sub(r'^/([a-zA-Z])/', lambda m: m.group(1) + ':/', path)


def _scripts(command, cwd):
    """The scripts a `command` run at `cwd` names, where they are."""
    folders = [cwd, *(os.path.join(cwd, _windows(m.strip('"\''))) for m in re.findall(r'\bcd[ \t]+("[^"\n]+"|\'[^\'\n]+\'|[^\s;&|]+)', command))]
    for names in SCRIPT_RE.findall(command):
        name = _windows(next(filter(None, names)))
        yield next((path for path in (os.path.join(folder, name) for folder in folders) if os.path.isfile(path)), '')


def denied(command, cwd='.'):
    """(where, which solver) of the first unchecked solve `command` asks, None for none."""
    program = PROGRAM_RE.search(command)
    if program:
        return 'the command', program.group(1)
    if not PYTHON_RE.search(command):
        return None
    texts = [('the command', command)]
    for path in filter(None, _scripts(command, cwd)):
        if os.path.basename(path) in APART:
            continue
        text, folder = _text(path), os.path.dirname(path)
        beside = (os.path.join(folder, (one or other) + '.py') for one, other in BESIDE_RE.findall(text))
        texts += [(path, text), *((p, _text(p)) for p in beside if os.path.basename(p) not in APART)]
    return next(((where, solver) for where, text in texts for solver in [brought(text)] if solver), None)


def main():
    try:
        event = json.load(sys.stdin)
    except ValueError:
        return 0
    hit = denied((event.get('tool_input') or {}).get('command') or '', event.get('cwd') or '.')
    if hit:
        print(json.dumps({'hookSpecificOutput': {'hookEventName': 'PreToolUse', 'permissionDecision': 'deny', 'permissionDecisionReason': REASON % hit}}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
