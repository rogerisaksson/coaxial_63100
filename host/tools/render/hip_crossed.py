"""The hip's yaw's crossing: the bus's cross on the drive's lid, its riser, the hose's ends.

    pipe, riser, ends, inlet, foot = hip_crossed.crossed(yaw, crest)

The bus crosses the yaw in a hose from a T-cross on the yaw drive's holder (`hip_clamped.drive`, `tees`) to a riser
on the yaw's block. As the stock lays it: an arch over the drive's lid, the cross's arm and the riser's facing each
other across the axis at the middle of the yaw's travel, each leant back so the hose rises off the lid (`hung`).
Where a build states it (`[mounts]` hip_yaw's hose "loop"): a loop hung behind the drive - the cross on the lid's
rear edge, its arm and the riser's both out along the tangent the same way, the hose turning back between them at
its least bend, rolling as the yaw turns; nothing of it over the lid nor ahead of the drive, where the chest bows
down, and all of it under the trunk's rods' forks behind.
"""
import math
from typing import Any

from tools.render import hip_frame as hf
from tools.render import knee_mount as km
from tools.render import tees

#: The yaw's travel the arch's hose is hung through, deg; its riser's fitting off the yaw's axis, m.
YAWED, RISER_M = (-30.0, 30.0), 0.091
#: How far the arch stands turned about the yaw's axis, its riser's end out from the pelvis's middle, rad: straight across, the hose ran 4 mm
#: into the eye the trunk's rod's pin sits in on the pelvis's yoke, the leg turned out past 18 deg.
ASIDE = math.radians(18.0)
#: How far the arch's two pipes lean back, rad: their mouths rise, the hose an arch over the lid, never a straight
#: slack one that may bow down onto it.
LEANT = math.radians(15.0)
#: The way the trunk comes into the arch's cross, (y, z) across the yaw's axis: from behind and from the pelvis's
#: middle, half each - straight in from the middle it ran through what the chest sweeps as the trunk bows, and
#: straight back is the yaw's own span's way.
COME = (-math.sqrt(0.5), -math.sqrt(0.5))
#: The loop: how far its two arms are turned back off the tangent, rad - the riser's fitting clear of the trunk's
#: cross's arm beside it, the cross's under the forks -; how far the cross dips, rad; the riser's foot off the yaw's
#: axis, m: behind the trunk's cross, on its branch, short of the roll's guard; the way the trunk comes into the
#: cross, (y, z): straight from the pelvis's middle.
LOOP, LOOP_COME = (math.radians(-30.0), math.radians(10.0), 0.116), (-1.0, 0.0)


def looped():
    """Whether the build hangs its yaw's hose a loop behind the drive (LOOP), no arch over the lid."""
    from machine.body import mechatronics
    return mechatronics.robot().get('mounts', {}).get('hip_yaw', {}).get('hose') == 'loop'


def far():
    """The bearing the yaw drive's holder's pad stands across the axis from, rad (+y toward +z): the arch's
    riser's, behind; the loop's pad itself stands behind."""
    return 0.5 * math.pi if looped() else -0.5 * math.pi + ASIDE


def tilt(toward, lean):
    """The turn leaning what is aimed `toward` (y, z) across the axis `lean` rad back off the board."""
    import numpy as np
    u = np.cross(np.array([0.0, toward[0], toward[1]]), (-1.0, 0.0, 0.0))
    k = np.array([[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]])
    return np.eye(3) + math.sin(lean) * k + (1.0 - math.cos(lean)) * (k @ k)


def leant(pipe, fitting, at, toward, lean):
    """A pipe (`tees.pipe`: its triangles, its fitting's end) leant `lean` rad back about its foot `at`, its
    mouth - aimed `toward` (y, z) across the axis - rising that much off the board: (triangles, the fitting's end,
    the mouth's way)."""
    import numpy as np
    way, at, turn = np.array([0.0, toward[0], toward[1]]), np.asarray(at, float), tilt(toward, lean)
    return [((tri - at) @ turn.T + at, colour) for tri, colour in pipe], (fitting - at) @ turn.T + at, turn @ way


def crossed(yaw: dict[str, Any], crest) -> tuple[Any, Any, dict[str, Any], tuple[Any, Any], tuple[float, float, float]]:
    """The crossing from the drive `yaw` (`hip_clamped.drive`) to the riser on the block, `crest` how high that stands up the
    drive's axis so far aside of its middle, m: (the cross leant, the riser, the hose's span's ends and travel, the trunk's inlet - its mouth, its
    way, the hip's frame -, the trunk's cross's foot), the drive's frame. The arch - or the loop: the riser on a
    pipe's own stub, a pipe along the crest from the trunk's cross to its foot, the hose hung through all the
    pelvis's room sweeps the yaw through (`trunk_room.YAWED`) and marked a loop (`hung.spare`)."""
    import numpy as np
    from tools.render import trunk_room
    out, aside = RISER_M + tees.PIPE[0] + tees.PIPE_LEG, 0.0 if looped() else ASIDE
    along, across = hf.along('yaw'), (-math.sin(aside), math.cos(aside))                        # the arch's way from its riser to the cross
    top = crest(out * math.sin(aside))
    foot = (top, -out * across[0], -out * across[1])
    if looped():
        (turned, dip, off), come = LOOP, LOOP_COME
        way = back = (math.cos(turned), math.sin(turned))
        stood, lean, rise, stub = (top, 0.0, -off), -dip, 0.0, tees.STUB_M
        tee, into = tees.tee(yaw['at'], way, tees.STUB_M, come), tees.mouth(yaw['at'], way, tees.STUB_M, come)
        travel, link = (-trunk_room.YAWED[1], -trunk_room.YAWED[0]), km.rod(np.array(foot), np.array(stood), tees.PIPE[1], tees.PIPE_INK)
    else:
        way, back, stood, lean, rise, travel, link, come = (-across[0], -across[1]), across, foot, LEANT, LEANT, YAWED, [], COME
        tee, into, stub = (yaw['pipe'], yaw['fitting']), yaw['inlet'], foot[0] - tees.PIPE[0] - float(yaw['fitting'][0])
    pipe, mouth, leaves = leant(*tee, yaw['at'], way, lean)
    inlet = (along @ leant([], into, yaw['at'], way, lean)[1], along @ tilt(way, lean) @ np.array([0.0, come[0], come[1]]))
    riser, fit, enters = leant(*tees.pipe(stood, back, stub), stood, back, rise)
    ends = {'travel': travel, 'from': ('still', tuple(mouth), tuple(leaves)),
            'to': ('turning', tuple(fit), tuple(enters)), **({'loop': True} if link else {})}
    return pipe, riser + link, ends, inlet, foot
