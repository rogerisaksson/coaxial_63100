"""The trunk's guards - cups, sternum, belly slats, back - laid clear of the trunk's draft.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/trunk_worn.py OUT.png

The robot's guards on its trunk are the page's (`coaxial.graphics.guards.TRUNK`, where the build's `[guards]
torso` lays them): a cup a side, a sternum's, two slats down the belly, a back's over the shoulder blades and a
plate under that - the hips, the seat and the small of the back wear none, open all the way. Here they are laid on
the figure's torso as the legs' and the arms' are (`leg_worn.worn`): clear of what the chest carries - the trunk's
draft (`trunk_clamped`) and the torso's sketch, the neck's mount and its bay (`neck_mount`) - and of what turns on
the chest through the trunk's travel, the cranks and the rods; each guard's struts on to the spine's tube - or,
where the build clips them on carbon hoops, each hoop's legs in toward it -, stood on what they meet first.
`guards` gives them in the trunk's joint's frame, upright; `crossing` how many of their triangles cross what the
chest carries - none, by the page's rule; `cleared` how near what moves with the trunk, the guards with it, comes to
the legs' trunks out of the pelvis's frame and the guards to what stands with the pelvis through the trunk's travel.
"""
import argparse
import functools
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The trunk's travel's poses the cranks and the rods are swept through for the guards to clear, and those the
#: legs' trunks are held clear through - each across the roll's, across the pitch's: the chest's bow at 65 and 85
#: deg is where its clamp and its guards came down onto the trunks' first draft -; the pitch's step the guards are
#: held off what stands with the pelvis through, deg, a point every STEP_M on its parts, m.
STEPS, BUSED, BOW_DEG, STEP_M = (3, 5), (3, 7), 2.5, 0.003


@functools.lru_cache(maxsize=8)
def _carried_cached(robot):
    """Cached `{name: tuple(tris)}` of what the chest carries in the trunk joint's upright frame."""
    from tools.render import chest_plate as cp, neck_mount as nm, shoulder_rolled as sr
    from tools.render import trunk_clamped as tc
    from tools.render import trunk_laid as tl
    _ = robot
    out = {'trunk ' + name: tris for name, tris in tc.links()['chest'].items() if name != 'tube'}
    for name, tris in nm.posed(low=tc.seat()).items():
        if not name.endswith(' shoulder'):
            out['neck ' + name] = [(tri - (0.0, tl.raised(), 0.0), c) for tri, c in tris]
    out['chest plate'] = [(tri - (0.0, tl.raised(), 0.0), c) for tri, c in cp.whole()]
    for side, right in (('left', False), ('right', True)):
        out[side + ' pectoral'] = [(tri - (0.0, tl.raised(), 0.0), c)
                                   for tri, c in sr.chest(0.0, right=right)['pectoral']]
    return {k: tuple(v) for k, v in out.items()}


def _carried():
    """{name: tris} of what the chest carries, the trunk's joint's frame, upright: the trunk's chest's parts, the
    pectoral abduction drives, their plate and pushrods, and the torso's sketch - block, spine, drives, bay and shoulders."""
    from machine.body import mechatronics
    return {k: list(v) for k, v in _carried_cached(mechatronics.ROBOT).items()}


def _swept():
    """[(tri, colour)]: the cranks and the rods through the trunk's travel (STEPS), as the chest sees them."""
    import numpy as np
    from tools.render import hip_frame as hf
    from tools.render import trunk_clamped as tc
    from tools.render import trunk_laid as tl
    (r0, r1), (p0, p1) = tl.travel()
    out = []
    for roll in np.linspace(r0, r1, STEPS[0]):
        for pitch in np.linspace(p0, p1, STEPS[1]):
            chest = tl.turn(float(roll), float(pitch))[1]
            out += [t for (link, _name), tris in tc.posed(float(roll), float(pitch)).items()
                    if 'crank' in link or 'rod' in link for t in hf.put(tris, chest.T)]
    return out


def _stood():
    """(k, 3): what stands with the pelvis - the trunk's pelvis's parts, the legs' trunks among them, and the hips'
    yaw drives either side (`trunk_clamped.links`) -, a point every STEP_M, the trunk's joint's frame."""
    import numpy as np
    from tools.render import knee_mount as km
    from tools.render import trunk_clamped as tc
    links = tc.links()
    return np.concatenate([km.points(tris, STEP_M) for link in ('pelvis', 'hips') for tris in links[link].values()
                           if tris])


@functools.lru_cache(maxsize=8)
def _guards_cached(robot, like):
    """Cached tuple of `(tri, colour)` for the trunk's guards."""
    import numpy as np
    from tools.render import leg_worn as lw
    from tools.render import trunk_laid as tl
    _ = robot
    if not like:
        return ()
    got = lw.worn(_carried(), {'torso': np.array((0.0, -tl.raised(), 0.0))}, {'torso': 'neck spine'},
                  {'torso': _swept()})
    return tuple(got.get('torso', ()))


def guards() -> list[Any]:
    """[(tri, colour)]: the trunk's guards on the figure's torso, the trunk's joint's frame, upright - none where no
    likeness stands beside the tree."""
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    return list(_guards_cached(mechatronics.ROBOT, likeness.FOUND))


def cleared(steps=BUSED):
    """{'near': (m, the part, the roll, the pitch), 'guards': (m, the roll, the pitch), 'bend', 'free', 'most', 'own':
    m, 'held'}: the nearest what moves with the trunk (`trunk_clamped.moved`) and the guards with the chest come to the
    legs' trunks out of the pelvis's frame (`trunk_bused`) through the trunk's travel - `steps` poses across its
    roll's and its pitch's -, and the guards to what stands with the pelvis (`_stood`), the pitch BOW_DEG apart; the
    least radius a trunk's hose bends at, the longest stretch it lies free, the longest it may (`tees`), the hose's
    own least radius; and whether a trunk is held - a millimetre off what moves, bent no tighter than its own, free no
    longer than it may, or a pipe the whole way - and the guards a millimetre off what stands with the pelvis."""
    import numpy as np
    from machine.body import mechatronics
    from tools.render import knee_mount as km, tees
    from tools.render import trunk_clamped as tc
    from tools.render import trunk_laid as tl
    pelvis = tc.links()['pelvis']
    pts = km.points
    near = km.tree(pts(pelvis['left bus'] + pelvis['right bus'], 0.001))
    worn = pts(guards(), STEP_M) if guards() else np.zeros((0, 3))
    (r0, r1), (p0, p1) = tl.travel()
    out = (1.0, '', 0.0, 0.0)
    for roll in np.linspace(r0, r1, steps[0]):
        for pitch in np.linspace(p0, p1, steps[1]):
            at = (round(float(roll), 1), round(float(pitch), 1))
            for (link, name), tris in tc.moved(*at).items():
                if tris:
                    out = min(out, (float(near.query(pts(tris, STEP_M))[0].min()), link + ' ' + name) + at)
            if len(worn):
                out = min(out, (float(near.query(worn @ tl.turn(*at)[1].T)[0].min()), 'guards') + at)
    stood, gap = km.tree(_stood()), (1.0, 0.0, 0.0)
    for roll in np.linspace(r0, r1, steps[0]) if len(worn) else ():
        for pitch in np.r_[np.arange(p0, p1, BOW_DEG), p1]:
            at = (round(float(roll), 1), round(float(pitch), 1))
            gap = min(gap, (float(stood.query(worn @ tl.turn(*at)[1].T)[0].min()),) + at)
    bend, free, piped = tees.tightest(pelvis['left bus']), tees.loosest(pelvis['left bus']), not tees.lines(pelvis['left bus'])
    most, own = tees.unheld(), float(mechatronics.materials()['hoses']['bus'][4])
    return {'near': out, 'guards': gap, 'bend': bend, 'free': free, 'most': most, 'own': own,
            'held': bool(out[0] >= 0.001 and gap[0] >= 0.001 and (piped or bend >= own and 0.0 < free <= most))}


def crossing():
    """How many triangle pairs of the trunk's guards cross what the chest carries (`clips`)."""
    from tools.render import clips
    return clips.crossed(guards(), [t for tris in _carried().values() for t in tris])


def main(argv=None):
    """The trunk's sheet, its guards on: known(form: its tiles, px, its views, deg and m, and its inks)."""
    from PIL import Image
    from tools.render import mounting as m
    from tools.render import trunk_clamped as tc
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    tris = [t for (_link, _name), part in tc.posed().items() for t in part]
    tris += [t for part in _carried().values() for t in part] + guards()
    px, looks = 800, ((20.0, 8.0), (90.0, 4.0), (200.0, 8.0))
    sheet = Image.new('RGB', (px * len(looks), px), m.PAPER)
    for i, (yaw, pitch) in enumerate(looks):
        sheet.paste(m.draw(tris, yaw=yaw, pitch=pitch, px=px, half=0.26, centre=(0.0, 0.12, 0.0)), (px * i, 0))
    sheet.save(args.out)
    print(args.out, 'crossing', crossing())
    return 0


if __name__ == '__main__':
    sys.exit(main())
