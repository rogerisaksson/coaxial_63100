"""The robot's fall judged, the referee's: what of it touches its ground, beside its law and not of it.

    fallen = referee.fallen(g, world)                # a part of the robot's above its shins on its ground, untold
    paired, averaged, address = referee.passing()    # wbc_pass.c's referee and the page's averages, bound once
"""
import functools

from machine.world import floor, steps
from machine.senses import edge
from machine.body import figure
from machine.law import modal
from machine.senses import observer


_KNEE_H = figure.ANKLE_H + figure.SHANK


def fallen(g, world):
    """Fallen, the referee's: a part of the robot's above its shins - thighs, pelvis, trunk, head,
    arms, hands - touches its ground (`floor.grounds`) under its knees' height over the
    robot's floor (`modal.FLOOR`), unless its text tells it bears the robot (`observer.parts`): by the
    robot's doing's name it was fallen sat on its hands; a tilt past 45 deg on a bed was a
    fall, thrown back onto it the robot was down at 3.7 s; touched at any height, its hand on the loft
    by the chair, 0.75 m up, felled 25 of 33 errands."""
    m = world.model
    falls = g.get('_falls_by')
    if falls is None or falls[0] is not m:
        _paired, _averaged, address = passing()
        np = world._np
        down = {m.body(n).id for n in edge.SKIN if not n.endswith(('_shank', '_foot', '_toes'))}
        masks = (np.isin(m.geom_bodyid, list(down)), np.isin(m.geom_bodyid, list(floor.grounds(m))))
        falls = g['_falls_by'] = (m, masks, [address(mask) for mask in masks])
        g['_falls_down'] = down
        g['_falls_parts'] = observer.parts(m)     # each manifold's bodies, once a world
    # the robot's law lays g['told'] anew a law pass, written nowhere after (`motion.control`): said once a
    # law pass
    raw_told = g['told']
    said_of = g.get('_said_of')
    if said_of is None or said_of[0] is not raw_told:
        said_of = g['_said_of'] = (raw_told, observer.said(raw_told))
    told = said_of[1]
    # the most told the robot's entry long, laid anew where its law tells anew or its entry
    # changes: between, the same told's max over it is itself (nan's too), its numpy and its tuple 5 us a pass
    # for nothing
    entry, kept = g.get('active_entry'), g.get('_told_with')
    if kept is None or kept[0] is not told or kept[1] is not entry:
        was = g.get('_told_by', (object(), told))
        g['_told_by'] = (entry, world._np.maximum(told, was[1]) if was[0] is entry else told)
        kept = g['_told_with'] = (told, entry, tuple(g['_told_by'][1] > 0.0))
    on = kept[2]
    if g.get('_falls_of') != on:
        unborne = observer.unborne(g['_falls_parts'], on, g['_falls_down'])
        g['_falls_of'], falls[1][0][:] = on, world._np.isin(m.geom_bodyid, unborne)
    # MuJoCo's contacts read off its data in C (`steps.paired`): its contacts' views made a pass were 4 us of 12
    below = float(g['fr'][modal.FLOOR]) + _KNEE_H
    down_a, grounds_a = falls[2]
    return steps.paired(world, down_a, grounds_a, below)


@functools.cache
def passing():
    """wbc_pass.c's referee and the page's averages, bound once; `tools.cores.wbc.address`."""
    from tools.cores import wbc as cores
    lib = cores.library()
    return lib.wbh_pass_paired, lib.wbh_pass_averaged, cores.address
