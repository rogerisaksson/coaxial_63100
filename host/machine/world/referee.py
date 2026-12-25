"""The robot's fall judged, the referee's: what of it touches its ground, beside its law and not of it.

    fallen = referee.fallen(g, world)                # a part of the robot's above its shins on its ground, untold
    paired, averaged, address = referee.passing()    # wbc_pass.c's referee and the page's averages, bound once
"""
import functools
from typing import Any

from machine.world import floor, steps
from machine.senses import edge
from machine.body import figure
from machine.senses import observer


def below(g, world):
    """m, the world's height a part of the robot's above its shins on its ground is fallen under: its knees' over
    the floor it stands on, its lower ankle's (the world's) a shank up - standing, its floor's 0.455 m. The robot's
    estimate climbs as it walks, its floor (`modal.FLOOR`) with it (0.150 m up after 20 s of a flat walk): read off
    it, the line rose over a thigh that brushed the loft by the chair at 0.603 m, the standing robot let go and fell
    limp onto the loft's edge, face first. The robot's ankles' bodies are `fallen`'s laying (`g['_ref_st']`)."""
    left, right = g['_ref_st'][14]
    at = world.data.xpos
    return min(float(at[left, 1]), float(at[right, 1])) + figure.SHANK


def fallen(g, world):
    """Fallen, the referee's: a part of the robot's above its shins - thighs, pelvis, trunk, head,
    arms, hands - touches its ground (`floor.grounds`) under its knees' height over the
    floor it stands on (`below`), unless its text tells it bears the robot (`observer.parts`): by the
    robot's doing's name it was fallen sat on its hands; a tilt past 45 deg on a bed was a
    fall, thrown back onto it the robot was down at 3.7 s; touched at any height, its hand on the loft
    by the chair, 0.75 m up, felled 25 of 33 errands. What a text has told stays told while it goes on, but once none
    of the robot's is on its ground its soles alone may be, where they alone are told: up off the floor, all of it had
    been, and knocked over next it lay there unjudged."""
    m = world.model
    st = g.get('_ref_st')
    if st is None or st[0] is not m:
        _paired, _averaged, address = passing()
        np = world._np
        down = {m.body(n).id for n in edge.SKIN if not n.endswith(('_shank', '_foot', '_toes'))}
        masks = (np.isin(m.geom_bodyid, list(down)), np.isin(m.geom_bodyid, list(floor.grounds(m))))
        st: list[Any] = [m, masks, address(masks[0]), address(masks[1]), down, observer.parts(m),
                         None, None, None, object(), None, None, None, None,
                         (m.body('left_foot').id, m.body('right_foot').id), masks[0].copy()]
        g['_ref_st'] = st
        g['_falls_by'] = (m, masks, (st[2], st[3]))
    raw_told = g['told']
    entry = g.get('active_entry')
    if raw_told is not st[6] or entry is not st[8]:
        raw_changed = raw_told is not st[6]
        if raw_changed:
            st[6] = raw_told
            raw_bytes = raw_told.tobytes()
            if raw_bytes != st[13]:
                st[13] = raw_bytes
                st[7] = observer.said(raw_told)
            elif entry is st[8]:
                return steps.paired(world, st[2], st[3], below(g, world))
        told = st[7]
        st[8] = entry
        st[10] = world._np.maximum(told, st[10]) if st[9] is entry else told
        st[9] = entry
        if (st[10] > 0.0)[1:].any() and not told[1:].any() and not steps.paired(world, passing()[2](st[15]), st[3], below(g, world)):
            st[10] = told
        on = tuple(st[10] > 0.0)
        st[11] = on
        if st[12] != on:
            unborne = observer.unborne(st[5], on, st[4])
            st[12] = on
            st[1][0][:] = world._np.isin(m.geom_bodyid, unborne)
    # MuJoCo's contacts read off its data in C (`steps.paired`): its contacts' views made a pass were 4 us of 12
    return steps.paired(world, st[2], st[3], below(g, world))


@functools.cache
def passing():
    """wbc_pass.c's referee and the page's averages, bound once; `tools.cores.wbc.address`."""
    from tools.cores import wbc as cores
    lib = cores.library()
    return lib.wbh_pass_paired, lib.wbh_pass_averaged, cores.address
