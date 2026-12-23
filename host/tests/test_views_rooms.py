"""The prints' rooms carry their loads at every place of their grid; a shaped print stands on its bed."""
import sys
from typing import Any

from tools.dev.focus import chosen
from views_built_kit import _told
from views_kit import Report


def _check_rooms(report, label, exprs):
    """Verify `exprs` {name: (module, expr of its grid's place `p`)} carry their loads all solid (`topo.whole`) at each
    place of their grid (`topo.PLACES`: a verdict no shift of the grid under the part moves) and, where cached,
    shaped as laid."""
    mods = ', '.join(sorted({mod for mod, _e in exprs.values()}))
    items = ', '.join('%r: lambda p: %s' % (k, e) for k, (_m, e) in exprs.items())
    got: Any = _told('from tools.render import solids, topo, %s; out = {}\n'
                     'for k, at in {%s}.items():\n'
                     '    c = at(topo.PLACES[0])\n'
                     '    w = {"margin": min(topo.whole(at(p))["margin"] for p in topo.PLACES)}\n'
                     '    s = topo.shaped(c) if topo.ready(c) else None\n'
                     '    layers = s["solid"].transpose(1, 0, 2) if s else None\n'
                     '    p = solids.printable(topo.faced(s, c)) if s else None\n'
                     '    sm = round(topo.surfaced_margin(s, c), 3) if s else None\n'
                     '    out[k] = {"whole": round(w["margin"], 3), "shaped": None if s is None else '
                     '{"grams": round(float(s["grams"]), 1), "room": round(float(s["room"]), 1), '
                     '"margin": round(float(s["margin"]), 3), "lost": int(s["lost"]), '
                     '"hung": int((layers & ~topo.stood(layers)).sum()), "print": p, "surf_margin": sm}}\n'
                     'print(json.dumps(out))' % (mods, items))
    wholes = {k: (got.get(k) or {}).get('whole') or 0.0 for k in exprs}
    report.check('%s carries its loads all solid at the margin, at every place of its grid' % label,
                 'failed' not in got and min(wholes.values()) >= 1.0, got if 'failed' in got else wholes)
    shaped = {k: got[k]['shaped'] for k in exprs if isinstance((got.get(k) or {}).get('shaped'), dict)}
    if shaped:
        report.check('cached, %s shaped weighs less than all solid, holds, keeps its seats and hangs nothing' % label,
                     all(0.0 < d['grams'] < d['room'] and d['margin'] >= 1.0 and d['lost'] == 0 and d['hung'] == 0
                         for d in shaped.values()), shaped)
        report.check('cached, %s drawn as its CAD prism stands closed on a flat bed within 45 deg and carries its '
                     'loads' % label,
                     all(d['print']['over_cm2'] <= 0.05 and d['print']['worst_deg'] <= 45.0
                         and d['print']['open'] == 0 and d['print']['bed_cm2'] >= 8.0 and d['surf_margin'] >= 1.0
                         for d in shaped.values()), shaped)


def test_a_print_shaped_by_its_loads_stands_on_its_bed(report):
    """The optimiser the prints are shaped with (`tools.render.topo`), on its own trial piece - a bracket held by
    one end's face, pushed down at its other end's top edge: what the optimiser keeps is less than the room it
    was given, carries the load within the printed polymer's allowable - the room all solid (`topo.whole`) no less
    -, keeps every voxel told to stay, and hangs no voxel over the bed - each stands on one of the nine under it;
    shaped extruded, as a load-bearing slab is,
    it is a prism up its bed - each column's own voxels all kept or all gone, its pockets through -, it keeps
    every voxel told to stay, and its outline is drawn smooth (`topo.outlined`)."""
    told: Any = _told('import numpy as np; from tools.render import solids, topo; g = topo.shaped(topo.trial(), fresh=True); '
                      'layers = g["solid"].transpose(1, 0, 2); c = dict(topo.trial(), extruded=True); '
                      'e = topo.shaped(c, fresh=True); s, own = e["solid"], ~c["kept"]; '
                      'pe = solids.printable(topo.faced(e, c)); '
                      'sm = round(topo.surfaced_margin(g, topo.trial()), 3); '
                      'print(json.dumps({"grams": g["grams"], "room": g["room"], "margin": g["margin"], '
                      '"whole": topo.whole(topo.trial())["margin"], "pe": pe, "sm": sm, '
                      '"lost": g["lost"], "hung": int((layers & ~topo.stood(layers)).sum()), '
                      '"prism": bool((((s & own).any(axis=1) == (s | ~own).all(axis=1)) | ~own.any(axis=1)).all()), '
                      '"extruded lost": e["lost"], "faces": len(topo.outlined(s, e["h"])), "margin x": e["margin"]}))')
    report.check('what the optimiser keeps is less than its room and carries the load within the allowable, the '
                 'room all solid no less',
                 0.0 < (told.get('grams') or 0.0) < 0.6 * (told.get('room') or 0.0)
                 and 1.0 <= (told.get('margin') or 0.0) <= (told.get('whole') or 0.0),
                 told.get('failed') or (told.get('grams'), told.get('room'), told.get('margin'), told.get('whole')))
    report.check('every voxel told to stay is kept, and none hangs over the bed',
                 told.get('lost') == 0 and told.get('hung') == 0, (told.get('lost'), told.get('hung')))
    pe: Any = told.get('pe') or {}
    report.check('the trial cut free-form carries its loads smoothed, and cut extruded its CAD prism stays closed on '
                 'a flat bed with <=45-deg overhangs',
                 (told.get('sm') or 0.0) >= 1.0 and pe.get('over_cm2', 1.0) <= 0.05 and pe.get('worst_deg', 90.0) <= 45.0
                 and pe.get('open', 1) == 0 and pe.get('bed_cm2', 0.0) >= 0.4, (pe, told.get('sm')))
    report.check('extruded, it is a prism up its bed that carries the load, keeps what it was told to and is drawn smooth',
                 bool(told.get('prism')) and told.get('extruded lost') == 0 and (told.get('faces') or 0) > 0
                 and (told.get('margin x') or 0.0) >= 1.0,
                 (told.get('prism'), told.get('extruded lost'), told.get('faces'), told.get('margin x')))


def test_the_hood_room_carries_its_loads(report):
    """The shoulder abduction hood's room (`shoulder_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the shoulder hood's room", {'hood': ('shoulder_shaped', 'shoulder_shaped.case(place=p)')})


def test_the_trunk_yoke_room_carries_its_loads(report):
    """The trunk's yoke's room (`trunk_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the trunk's yoke's room", {'trunk yoke': ('trunk_shaped', 'trunk_shaped.cases(p)["yoke"]')})


def test_the_trunk_lever_room_carries_its_loads(report):
    """The trunk's lever's room (`trunk_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the trunk's lever's room", {'trunk lever': ('trunk_shaped', 'trunk_shaped.cases(p)["lever"]')})


def test_the_hip_yoke_room_carries_its_loads(report):
    """The hip's yoke's room (`leg_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the hip's yoke's room", {'hip yoke': ('leg_shaped', 'leg_shaped.cases(p)["yoke"]')})


def test_the_hip_block_room_carries_its_loads(report):
    """The hip's block's room (`leg_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the hip's block's room", {'hip block': ('leg_shaped', 'leg_shaped.cases(p)["block"]')})


def test_the_thigh_arm_room_carries_its_loads(report):
    """The thigh's arm's room (`leg_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the thigh's arm's room", {'thigh arm': ('leg_shaped', 'leg_shaped.cases(p)["thigh arm"]')})


def test_the_thigh_knuckle_room_carries_its_loads(report):
    """The thigh's knuckle's room (`leg_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the thigh's knuckle's room",
                 {'thigh knuckle': ('leg_shaped', 'leg_shaped.cases(p)["thigh knuckle"]')})


def test_the_stator_clamp_room_carries_its_loads(report):
    """The knee's stator clamp's room (`leg_shaped`) carries its loads all solid and, where cached, shaped."""
    _check_rooms(report, "the knee's stator clamp's room",
                 {'stator clamp': ('leg_shaped', 'leg_shaped.cases(p)["stator clamp"]')})


ROSTER = (test_a_print_shaped_by_its_loads_stands_on_its_bed,
          test_the_hood_room_carries_its_loads, test_the_trunk_yoke_room_carries_its_loads,
          test_the_trunk_lever_room_carries_its_loads, test_the_hip_yoke_room_carries_its_loads,
          test_the_hip_block_room_carries_its_loads, test_the_thigh_arm_room_carries_its_loads,
          test_the_thigh_knuckle_room_carries_its_loads,
          test_the_stator_clamp_room_carries_its_loads)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
