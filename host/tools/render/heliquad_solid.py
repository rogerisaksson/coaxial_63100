#!/usr/bin/env python3
"""The heliquad put together of its solids: each named, inked and in its place.

    python -X utf8 tools/render/heliquad_solid.py --step heliquad.step     # the whole craft for a CAD program
    told = heliquad_solid.told()                  # [(name, group, ink, corners m, normals, triangles)], kept a build

The printed frame (`heliquad_barrel`, `heliquad_hatch`, `heliquad_knot`) round the drives (`heliquad_parts`) and the boards with their sinks (`board_solid`), the hull's halves, its nose
and its tail on it (`heliquad_shells`), the bus in the robot's hose (`heliquad_wired`); the four arms with a belt in each, the heads on their ends (`heliquad_housing`,
`heliquad_head`), at the form's measures. A piece's group says when it is seen: 'skin' the hull's, the arms' and the housings', 'frame' the two barrels that bear all, 'inside' what
those hide, 'outside' what stands out of them, 'rotor' a rotor's blades and grips in the rotor's own frame.
"""
import argparse
import functools
import importlib
import io
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from machine.aircraft import heliquad_form as form  # noqa: E402
from machine.errors import MachineError  # noqa: E402
from tools.render import craft_inks as inks  # noqa: E402

#: The inks (`craft_inks`, both crafts' own theme) and what only this drawing has: the boards' mask, a motor's windings, the pack's wrap, a terminal's tin, a belt's rubber, a
#: capacitor's ceramic.
CARBON, STEEL, PRINT, BRASS, BLUED, ALUMINIUM = inks.CARBON, inks.STEEL, inks.PRINT, inks.BRASS, inks.BLUED, inks.ALUMINIUM
MASK, COPPER, WRAP, TINNED, BLACK, CERAMIC = (30, 118, 66), (188, 128, 58), (58, 92, 170), (206, 208, 212), (26, 26, 28), (176, 150, 112)
#: ... and by name what is on the plates and in the wiring: the boxes, their plugs and labels, a board's mask, a chip; the robot's
#: hose, its valleys and its black pipe (`tees`); the power's connector and each cable; the hull's skin, its panes, its marks, what is glued on it.
WIRED = {'carbon': CARBON, 'steel': STEEL, 'case': (30, 32, 38), 'plug': (222, 222, 214), 'label': (236, 120, 30), 'mask': (24, 92, 160),
         'chip': (28, 28, 30), 'hose': (255, 48, 200), 'hose deep': (186, 30, 142), 'pipe': (22, 22, 26), 'amber': (238, 176, 30),
         'red': (206, 34, 30), 'black': (26, 26, 28), 'yellow': (240, 206, 40), 'brass': BRASS, 'skin': inks.HULL, 'printed': PRINT, 'accent': inks.ORANGE, 'pane': inks.GOLD,
         'clear': inks.CLEAR, 'lens': inks.LENS, 'lit': inks.LIT, 'green': (40, 170, 80), 'blue': (44, 112, 214), 'brown': (122, 72, 38), 'phase': (54, 56, 62), 'lead': (150, 92, 40),
         'tin': (206, 208, 212), 'bright': inks.BRIGHT}
#: How near a face its triangles lie, mm, and how far they turn from it, rad: a terminal's dot is some millimetres.
FINE, ANGLE = 0.4, 0.4
#: ... of the bought dome, the largest round thing there is on the craft: its rim against the sky shows every corner.
FINER = {'eye dome': (0.05, 0.12)}
#: The most triangles one piece is drawn in: the longest lead takes 28 000, the whole craft 560 000. A broken solid's mesh is refused before a page or a solver is told it.
MOST_TRIANGLES = 60_000
#: The pieces a blade has, their inks.
BLADED = {'grip': STEEL, 'blade': CARBON, 'tip': inks.ORANGE, 'link': CARBON, 'bolt': inks.BRIGHT, 'weights': BRASS}
#: What a process that builds a part of the craft takes, GB.
WORKER_GB = 2.0
#: How far round the first blade of each rotor stands, deg: a front one a quarter turn off the one's behind it. Their discs cross along one line only, and there the
#: two are never at once: eighty degrees of a slip and more are left before a blade meets another.
SET_DEG = {'FL': 45.0, 'FR': 45.0, 'RR': 45.0, 'RL': 45.0}


def _at(solid, x=0.0, y=0.0, z=0.0):
    return solid.translate((x, y, z))


def _turned(solid, axis, deg):
    return solid.rotate((0.0, 0.0, 0.0), axis, deg)


def lean(end):
    """How far a rotor at that `end` leans about x, deg: the front pair's shafts back, the rear's ahead."""
    return -end * form.CANT_DEG


def bladed():
    """{name: (solid, ink)} of what each of a rotor's blades has, along x in the disc's own frame, the rotor turning counter-clockwise seen
    from over it: its grip and the weights on it, its blade and that's painted tip, its pitch's link."""
    from tools.render import heliquad_head as head
    return {name: (solid, BLADED[name]) for name, solid in {'grip': head.grip(), **head.tipped(), 'link': head.link(), 'bolt': head.bolt(), 'weights': head.weights()}.items()}


def hubbed(solid, k, j):
    """`solid`, a piece of a blade along x in its disc's frame, where rotor `k`'s blade `j` has it in the craft, at rest."""
    name, side, end, ahead = form.ROTORS[k]
    way = form.way(side, end)
    turned = _turned(solid if way > 0.0 else solid.mirror('XY'), (0, 1, 0), SET_DEG[name] + way * 360.0 / form.BLADES * j)
    return _at(_turned(_at(turned, 0.0, form.DISC, 0.0), (1, 0, 0), lean(end)), side * form.HUB_X, form.BOOM_Y, form.hub_z(end, ahead))


def _drive(out, name, end, ahead):
    """The drive of rotor `name` along the hull, put in `out`: its motor on its plate, its pulley in line with its arm, its board on
    its pillars behind it. The can, the board and the sink go by the names the page paints their heat by (`quadcopter.pose_meshes`)."""
    from tools.render import board_solid, heliquad_parts as parts, heliquad_placed as plates
    names = {'pcb': ('board', MASK), 'chips': ('chips', WIRED['chip']), 'capacitors': ('capacitors', CERAMIC), 'coils': ('coils', WIRED['case']),
             'plugs': ('plugs', WIRED['plug']), 'terminals': ('terminals', TINNED), 'sink': ('sink', ALUMINIUM), 'blocks': ('standing', ALUMINIUM),
             'base': ('base', CARBON), 'bell': ('can', STEEL), 'stator': ('stator', COPPER), 'shaft': ('spindle', STEEL), 'cap': ('magnet cap', ALUMINIUM),
             'magnet': ('magnet', inks.BRIGHT)}
    k, at = [row[0] for row in form.ROTORS].index(name), plates.driven(end, ahead)
    for made, off in ((board_solid.board(), form.BOARD_Z), (parts.motor(), form.BULK[1])):
        for part, solid in made.items():
            called, ink = names[part]
            out['%s%d' % (called, k)] = ('inside', ink, plates.placed(solid.translate((0.0, off, 0.0)), at))
    out['pinion%d' % k] = ('inside', STEEL, plates.placed(parts.pulley(form.TEETH[0]).translate((0.0, form.PINION_Z - 0.5 * (form.WIDE + 1.0), 0.0)), at))


def _head(out, k, name, side, end, ahead):
    """Rotor `k`'s arm and head, put in `out`: the tube, the belt and the pitch's rod in it, the housing and all it holds, the pitch over
    it, the hub, its first blade as SET_DEG has it. known(shape: the lean's pin's hole, how far a rod's shanks go into its eyes, their fit in it, mm)"""
    import cadquery as cq
    from tools.render import heliquad_belt, heliquad_head as head, heliquad_housing as housing, heliquad_knot as knot, heliquad_parts as parts, heliquad_placed as plates
    from tools.render.sketched import rod
    hand, boom_z, y, (high, aside) = form.way(side, end) > 0.0, form.hub_z(end, ahead), form.BOOM_Y, knot.ROD_AT

    def stood(solid, up=0.0):
        """A piece of the head from its own frame, `up` its shaft, its slack strand the way this rotor's is, leant with the rotor."""
        handed = solid if hand else solid.mirror('XY')
        there = _turned(_turned(_at(handed, 0.0, up, 0.0), (0, 1, 0), 0.0 if side > 0.0 else 180.0), (1, 0, 0), lean(end))
        return _at(there, side * form.HUB_X, y, boom_z)

    def set_(solid, up=form.DISC):
        """What turns with the rotor, as its first blade stands."""
        turned = _turned(solid if hand else solid.mirror('XY'), (0, 1, 0), SET_DEG[name])
        return _at(_turned(_at(turned, 0.0, up, 0.0), (1, 0, 0), lean(end)), side * form.HUB_X, y, boom_z)
    pulley = parts.pulley(form.TEETH[1], 5, housing.SHAFT[0])
    rows = [('cowl', 'skin', PRINT, stood(housing.cowl())), ('lid', 'skin', PRINT, stood(housing.lid())), ('pins', 'inside', BRASS, stood(housing.pins())),
            ('clamped', 'outside', BRASS, stood(housing.clamped())),
            ('lever', 'outside', STEEL, stood(head.lever())), ('slider', 'outside', STEEL, stood(head.slider())),
            ('shaft', 'outside', STEEL, set_(head.shaft(), 0.0)), ('pulley', 'inside', STEEL, stood(pulley, -0.5 * (form.WIDE + 1.0))),
            ('hub', 'outside', STEEL, set_(head.hub())), ('spider', 'outside', STEEL, set_(head.spider()))]
    rows += [('roller %s' % which, 'inside', STEEL, stood(solid)) for which, solid in head.rollers().items()]
    rows += [(piece, 'inside', {'arm': BRASS, 'spring': BLUED}[piece], stood(solid)) for piece, solid in head.sprung().items()]
    rows.append(('belt', 'inside', BLACK, _at(heliquad_belt.belt(side, end), 0.0, y, boom_z)))
    rows.append(('boom', 'skin', CARBON, _at(parts.arm(side, end, knot.SERVO_X, high), 0.0, y, boom_z).cut(stood(housing.pinned(1.55)))))
    a = math.radians(lean(end))
    far = (side * (form.HUB_X + housing.LEVER[0]), y + housing.ROD_Y * math.cos(a), boom_z + housing.ROD_Y * math.sin(a))
    near = (side * knot.SERVO_X, y + high, boom_z + end * aside)
    long, (_r, _thick, short, deep) = math.dist(near, far), head.EYE
    way = tuple((q - p) / long for p, q in zip(near, far))

    def along(off):
        """The point `off` from the rod's near pin on its way to the far one."""
        return tuple(p + off * w for p, w in zip(near, way))
    guides = []
    for x in parts.GUIDED:                                                  # glued in where the rod goes by, its top out from the tube's middle
        _x, up, by = along((x - knot.SERVO_X) / abs(way[0]))
        off, turned_ = math.hypot(up - y, by - boom_z), math.degrees(math.atan2(by - boom_z, up - y))
        guides += _at(_turned(parts.guide(off), (1, 0, 0), turned_), side * x, y, boom_z).vals()
    rows.append(('rod guides', 'inside', PRINT, cq.Workplane().newObject(guides)))
    rows.append(('rod', 'inside', CARBON, rod(along(short), along(long - short), parts.ROD_R).cut(rod(near, far, parts.ROD_BORE))))
    shanks = [rod(along(a), along(b), parts.ROD_BORE - 0.05) for a, b in ((head.EYE[0] - 0.4, short + deep), (long - short - deep, long - head.EYE[0] + 0.4))]
    eyes = _at(head.eye(), *near).add(stood(head.eye(*[housing.LEVER[0], housing.ROD_Y])))
    rows.append(('rod ends', 'inside', STEEL, eyes.add(shanks[0]).add(shanks[1])))
    rows.append(('lever pins', 'outside', STEEL, stood(head.lever_pins())))
    for part, solid in parts.servo().items():
        there = plates.placed(solid, knot.servo_at(side, end, ahead, part == 'case'))
        rows.append(('servo %s' % part, 'inside', PRINT if part == 'case' else STEEL, there))
    rows.append(('pin', 'inside', STEEL, rod((*near[:2], near[2] + end * head.EYE[1]), (*near[:2], boom_z + end * (knot.SERVO_W - 3.0)), parts.PIN_R)))
    for piece, group, ink, solid in rows:
        out['%s%d' % (piece, k)] = (group, ink, solid)


def _rotor(k):
    """Rotor `k`'s drive in the hull, its boom and its head."""
    out: dict = {}
    name, side, end, ahead = form.ROTORS[k]
    _drive(out, name, end, ahead)
    _head(out, k, name, side, end, ahead)
    return out


def _inked(rows):
    """`rows` {name: (its group, its ink's name, its solid)}, each ink its colour."""
    return {name: (group, WIRED[ink], solid) for name, (group, ink, solid) in rows.items()}


def _framed(*of):
    """The frame's knots, the hatch on it and the wiring, the modules `of` that lay them."""
    return {name: ('inside', WIRED[ink], solid) for made in of for name, (ink, solid) in importlib.import_module('tools.render.heliquad_' + made).laid().items()}


def _hung(*of):
    """The frame's barrels, and what hangs on it - its scoops and shrouds, its skids, its eyes -, the modules `of` that lay them."""
    out = {}
    for made in of:
        out.update(_inked(importlib.import_module('tools.render.heliquad_' + made).laid()))
    return out


def _packed(*of):
    """What hangs on the frame, the modules `of` that lay it, and the pack in it."""
    from tools.render import heliquad_parts as parts
    return {**_hung(*of), **{'pack %s' % part: ('inside', WRAP if part == 'cells' else CARBON, _at(solid, 0.0, form.PACK_Y, 0.0)) for part, solid in parts.pack().items()}}


def _hulled(which):
    """A part of the hull: the 'tub''s two ends, 'nose', 'tail' or what is on them, 'trim'."""
    from tools.render import heliquad_shells as shells
    if which == 'trim':
        return _inked(shells.trimmed())
    return _inked({'tub nose': ('skin', 'printed', shells.end(1.0)), 'tub tail': ('skin', 'printed', shells.end(-1.0))} if which == 'tub' else {'canopy %s' % which: ('skin', 'skin', shells.half(1.0 if which == 'nose' else -1.0))})


#: The craft in parts that are made apart from one another, the slowest first: (what makes it, of what).
PARTS = (*((_rotor, k) for k in range(4)), (_hung, 'scoops'), (_framed, 'wired'), *((_hulled, which) for which in ('tail', 'tub')), (_hung, 'barrel'), *((_hulled, which) for which in ('nose', 'trim')), (_framed, 'knot', 'hatch'),
         (_packed, 'gear', 'eyes'))
#: ... and those that are made one after the other in one process, for they are the same solids turned about or cut from one: the rotors, the tub's ends and the barrels.
TOGETHER = (tuple(range(4)), (4,), (5,), (6,), (7, 8), *((k,) for k in range(9, len(PARTS))))


def assembled():
    """{name: (its group, its ink, its solid)} of the whole craft but its rotors' blades, in the craft's axes, mm."""
    out: dict = {}
    for make, *of in PARTS:
        out.update(make(*of))
    return out


#: What each of PARTS is laid by: the modules its solids come from (`laid_by`), by its maker's name; a frame's and what hangs on it by those it is told.
LAID_BY = {'_hulled': ('shells',), '_rotor': ('belt', 'head', 'housing', 'knot', 'parts')}


def _shaded(name, bodies):
    """([(corners, normals, triangles)] of a piece's `bodies` as they are drawn, [each as the kernel writes it])."""
    import cadquery as cq
    from tools.render import cad
    drawn, held = [cad.shaded(cq.Workplane(obj=body), *FINER.get(name, (FINE, ANGLE))) for body in bodies], []
    many = sum(len(triangles) for _corners, _normals, triangles in drawn)
    if many > MOST_TRIANGLES:
        raise MachineError('refused: %s is drawn in %d triangles, %d at the most: is its solid whole?' % (name, many, MOST_TRIANGLES))
    for body in bodies:
        kept_ = io.BytesIO()
        body.exportBin(kept_)
        held.append(kept_.getvalue())
    return drawn, held


def _made(n):
    """The part `n` of PARTS as arrays: a row a piece, its name, its group, its ink, how many bodies; a row a body, how many corners, triangles and bytes; every corner, normal and
    triangle; every body as the kernel writes it."""
    import numpy as np
    make, *of = PARTS[n]
    rows, told, held = [], [], []
    for name, (group, ink, solid) in make(*of).items():
        bodies = [body for value in solid.vals() for body in value.Solids()]
        rows.append((name, group, ink, len(bodies)))
        drawn, written = _shaded(name, bodies)
        told += drawn
        held += written
    return {'names': np.array([row[0] for row in rows]), 'groups': np.array([row[1] for row in rows]), 'inks': np.array([row[2] for row in rows], np.uint8),
            'bodies': np.array([row[3] for row in rows]), 'many': np.array([(len(t[0]), len(t[2]), len(b)) for t, b in zip(told, held)]),
            'corners': np.concatenate([t[0] for t in told]).astype(np.float32), 'normals': np.concatenate([t[1] for t in told]).astype(np.float32),
            'triangles': np.concatenate([t[2] for t in told]).astype(np.int32), 'solids': np.frombuffer(b''.join(held), np.uint8)}


def _digest(n):
    """What the part `n` of PARTS is known by."""
    from tools.render import laid_by, roomed
    make, *of = PARTS[n]
    named = LAID_BY.get(make.__name__) or of
    return roomed.digest(laid_by.texts(__name__, *('tools.render.heliquad_' + name for name in named)) if __name__ != '__main__' else {}, make.__name__, of)


#: A part's name among what is kept in .cache/solids (`tools.render.roomed`).
KEPT = 'heliquad part %d'


def kept(n):
    """The part `n` of PARTS as `_made` tells it, made once a build and kept in .cache/solids (`roomed.kept`)."""
    from tools.render import roomed
    return roomed.kept(KEPT % n, _digest(n), lambda: _made(n), folder=roomed.SOLIDS)


def missing():
    """The numbers of PARTS that are not kept for the code as it stands."""
    from tools.render import roomed
    return [n for n in range(len(PARTS)) if not roomed.has(KEPT % n, _digest(n), roomed.SOLIDS)]


def built(jobs=None, step=None):
    """Every part that is not kept made, in processes of their own, the slowest first: the kernel works on one core. `step` is told (the share done, what) as each comes, in any order."""
    from concurrent.futures import as_completed
    from tools.dev import background
    late = missing()
    todo = [parts for parts in TOGETHER if any(n in late for n in parts)]
    if not todo:
        return
    with background.pooled(background.workers(WORKER_GB, jobs, len(todo)), 1.5 * WORKER_GB) as pool:
        for k, ended in enumerate(as_completed([pool.submit(_keeps, parts) for parts in todo])):
            ended.result()
            if step is not None:
                step((k + 1.0) / len(todo), '%d OF %d MADE' % (k + 1, len(todo)))


def _keeps(parts):
    """A worker's parts, made and kept: nothing of them is sent back."""
    for n in parts:
        kept(n)


def _bodied():
    """[(a piece's name, its group, its ink, [(corners, normals, triangles, the kernel's bytes) a body])] of every part; where more than one is to be made, side by side
    (`built`), but for a process that is itself another's."""
    import multiprocessing
    if multiprocessing.parent_process() is None and len(missing()) > 1:
        built()
    out: list[Any] = []
    for n in range(len(PARTS)):
        got = kept(n)
        ends, k = got['many'].cumsum(0), 0
        inks: list[Any] = got['inks'].tolist()
        for name, group, ink, bodies in zip(got['names'].tolist(), got['groups'].tolist(), inks, got['bodies'].tolist()):
            rows = []
            for m in range(k, k + bodies):
                (c1, t1, b1), (c0, t0, b0) = ends[m], ends[m - 1] if m else (0, 0, 0)
                rows.append((got['corners'][c0:c1], got['normals'][c0:c1], got['triangles'][t0:t1], got['solids'][b0:b1]))
            out.append((name, group, tuple(ink), rows))
            k += bodies
    return out


def bodies():
    """{a piece's name: [its bodies as `crossings.Body`]} of the whole craft but its blades, in its own axes, mm."""
    from tools.render import crossings

    def solid(held):
        """What gives a body's solid off its bytes, once."""
        @functools.cache
        def read():
            import cadquery as cq
            return cq.Shape.importBin(io.BytesIO(held.tobytes()))
        return read
    return {name: [crossings.Body(1e3 * corners[triangles], solid(held)) for corners, _normals, triangles, held in rows] for name, _group, _ink, rows in _bodied()}


def told():
    """[(name, group, ink, corners m, normals, triangles)] of the craft, and of one blade's along x in its disc's frame, group 'rotor'."""
    import numpy as np
    from tools.render import cad, laid_by, roomed
    out = []
    for name, group, ink, rows in _bodied():
        at = np.cumsum([0] + [len(row[0]) for row in rows])
        out.append((name, group, ink, *(np.concatenate([row[k] for row in rows]) for k in (0, 1)), np.concatenate([row[2] + base for row, base in zip(rows, at)])))

    def blades():
        """One blade's pieces as arrays, three a piece."""
        return {'%s %d' % (name, k): array for name, (solid, _ink) in bladed().items() for k, array in enumerate(cad.shaded(solid, FINE, ANGLE))}
    got = roomed.kept('heliquad blade', roomed.digest(laid_by.texts('tools.render.heliquad_head')), blades, folder=roomed.SOLIDS)
    return out + [(name, 'rotor', BLADED[name], *(got['%s %d' % (name, k)] for k in range(3))) for name in BLADED]


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--step', metavar='FILE', help='the whole craft as one STEP file')
    args = parser.parse_args(argv)
    if args.step:
        from tools.render import cad
        blades = [hubbed(solid, k, j) for k in range(len(form.ROTORS)) for j in range(form.BLADES) for solid, _ink in bladed().values()]
        cad.stepped([shape for solid in [row[2] for row in assembled().values()] + blades for shape in solid.vals()], args.step)
        print(args.step)
    return 0


if __name__ == '__main__':
    sys.exit(main())
