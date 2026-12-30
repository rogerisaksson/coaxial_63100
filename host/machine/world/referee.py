"""The robot's fall judged, the referee's: what of it touches its ground, beside its law and not of it.

    fallen = referee.fallen(g, world)                # a part of the robot's above its shins on its ground, untold
    paired, averaged, address = referee.passing()    # wbc_pass.c's referee and the page's averages, bound once
"""
import functools
import math
from typing import Any

from machine.world import floor, steps
from machine.senses import edge
from machine.body import figure
from machine.senses import observer

#: The robot stands, whatever touches it, with its pelvis this far over its knees' height, m: as 64 falls were judged it was
#: 0.18 over at most, 73 deg off the plumb and more, and standing it is 0.44.
STANDS_M = 0.3


def below(g, world):
    """m, the world's height a part of the robot's above its shins on its ground is fallen under: its knees' over
    the floor it stands on, its lower ankle's (the world's) a shank up - standing, its floor's 0.455 m -, and none with
    its pelvis STANDS_M over that: turned on the spot beside the stairs its thigh met the second step's edge, 0.45 m up, and
    it was fallen as it stood, its drives let go. The robot's
    estimate climbs as it walks, its floor (`modal.FLOOR`) with it (0.150 m up after 20 s of a flat walk): read off
    it, the line rose over a thigh that brushed the loft by the chair at 0.603 m, the standing robot let go and fell
    limp onto the loft's edge, face first. The robot's ankles' bodies are `fallen`'s laying (`g['_ref_st']`)."""
    left, right = g['_ref_st'][14]
    at = world.data.xpos
    line = min(float(at[left, 1]), float(at[right, 1])) + figure.SHANK
    return line if float(world.data.qpos[1]) < line + STANDS_M else -math.inf


def _told_anew(raw_told, st, entry, world):
    """The robot's word on where it stands read anew, what bears it told with that."""
    st[6], raw_bytes = raw_told, raw_told.tobytes()
    if raw_bytes != st[13] or entry is not st[8]:
        st[13], st[7] = raw_bytes, observer.said(raw_told)
        _borne(world, st, world._np.maximum(st[7], st[10]) if st[8] is entry else st[7])
        st[8] = entry


def fallen(g, world):
    """Fallen, the referee's: a part of the robot's above its shins - thighs, pelvis, trunk, head,
    arms, hands - touches its ground (`floor.grounds`) under its knees' height over the
    floor it stands on (`below`), unless its text tells it bears the robot (`observer.parts`): by the
    robot's doing's name it was fallen sat on its hands; a tilt past 45 deg on a bed was a
    fall, thrown back onto it the robot was down at 3.7 s; touched at any height, its hand on the loft
    by the chair, 0.75 m up, felled 25 of 33 errands. What a text has told stays told while it goes on, but once the
    robot is up - no move played, its pelvis over that height, none of it on its ground - its soles alone may be, where
    they alone are told: up off the floor, all of it had been, and knocked over next it lay there unjudged; lying still, a
    bounce of a millimetre as its scoot was let go was taken for up, and its back on the floor again for a fall."""
    m = world.model
    st = g.get('_ref_st')
    if st is None or st[0] is not m:
        _paired, _averaged, address = passing()
        np = world._np
        down = {m.body(n).id for n in edge.SKIN if not n.endswith(('_shank', '_foot', '_toes'))}
        masks = (np.isin(m.geom_bodyid, list(down)), np.isin(m.geom_bodyid, list(floor.grounds(m))))
        st: list[Any] = [m, masks, address(masks[0]), address(masks[1]), down, observer.parts(m),
                         None, None, object(), False, None, None, None, None,
                         (m.body('left_foot').id, m.body('right_foot').id), masks[0].copy()]
        g['_ref_st'] = st
        g['_falls_by'] = (m, masks, (st[2], st[3]))
    raw_told, entry, line = g['told'], g.get('active_entry'), below(g, world)
    if raw_told is not st[6] or entry is not st[8]:
        _told_anew(raw_told, st, entry, world)
    if (st[9] and g.get('played') is None and float(world.data.qpos[1]) > line
            and not steps.paired(world, passing()[2](st[15]), st[3], line)):
        _borne(world, st, st[7])
    # MuJoCo's contacts read off its data in C (`steps.paired`): its contacts' views made a pass were 4 us of 12
    return steps.paired(world, st[2], st[3], line)


def _borne(world, st, told):
    """What of the robot may bear it, `told` (`observer.said`), laid in the referee's state `st`: its parts marked that may
    not, and whether more may than its soles, told alone now (`fallen`)."""
    st[10], soles = told, not (st[7][1:] > 0.0).any()
    st[9] = soles and bool((told[1:] > 0.0).any())
    on = tuple(told > 0.0)
    if st[12] != on:
        st[12] = on
        st[1][0][:] = world._np.isin(world.model.geom_bodyid, observer.unborne(st[5], on, st[4]))


@functools.cache
def passing():
    """wbc_pass.c's referee and the page's averages, bound once; `tools.cores.wbc.address`."""
    from tools.cores import wbc as cores
    lib = cores.library()
    return lib.wbh_pass_paired, lib.wbh_pass_averaged, cores.address
