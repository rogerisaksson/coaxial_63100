"""The robot bare of its clothes: its mechanism in its livery, bolted, its guards on it; and dressed.

The robot is its mechanism (`mechanism.parts`: carbon tubes, each drive's drum, rods on ball
joints, gimbals), every part of it a hard shell's in its livery's paints (`framed`: black
carbon tubes, magenta drives, steel) and each drive bolted - a ring of bolts on either face
of its motor's can -; on it its guards (`guards.laid`: honeycomb pads in carbon frames, stood
off its tubes), its seat (`seat.plate`: a black honeycomb net a side over its hip's roll drive, turning with it), its
hands and its head - a body's and a figure's where a likeness is worn, else as built - and its
shoes. No shell closes it: its tubes, its drives and the air between
them are what is seen. Dressed (`clothed.dressed`), it wears the likeness's clothes over that: what a
garment girds is not drawn, what is left of a triangle across its end a layer further
(`lit.UNDER`), and nothing of it stands out of them (`tools/sim/shown.py --out`).

    parts = plated.parts(meshes, extra, liked)   # [(name, parent, joints, offset, rest, mesh)]
    parts = clothed.dressed(parts, liked)        # in the likeness's tee and jeans
"""
import math
from typing import Any

from coaxial.graphics import drums, guards, mechanism, seat
from coaxial.graphics.clothed import WORN, at_rest
from coaxial.graphics.lit import PAINTED, paint
from coaxial.graphics.livery import BOARD, BOLT, FRAME, GEAR, PAD, SERVO, STEEL, TUBE
from coaxial.graphics.panels import OPEN, SHELL
from coaxial.graphics.mechanism_bones import CARBON, tube
from coaxial.graphics.shapes import UPRIGHT, faced, finer, loft
from machine.body import figure, mechatronics
from machine.body.guards import LIMB_SLIM, NEAR_M, clears

#: A likeness's part, the segment its corners bend into, the local y where the bend begins and
#: ends (`drape.BLENDS`' columns): the trunk's and the limbs' joints. A shoulder's by the share
#: each corner carries (`likeness.fitted`), whichever of the two parts it is cut into. A hem at
#: the ankle bends with the foot over the last HEM_M of it, all of it at the joint: with no bend
#: there a shin leant over its foot - a squat, a kneel - and the shoe's instep stood 72 to 77 mm
#: out of the jeans' front, the instep up to 47 mm over the ankle.
HEM_M = 0.06
ANKLE = next(seg[3][1] for seg in figure.SEGMENTS if seg[0] == 'left_foot')
BLENDS = (('like_torso', 'pelvis', 0.03, -0.035), ('like_pelvis', '{side}_thigh', -0.02, -0.11),
          ('like_{side}_shank', '{side}_thigh', -0.01, 0.035), ('like_{side}_shank', '{side}_foot', ANKLE + HEM_M, ANKLE),
          ('like_{side}_upper_arm', 'torso', None, None), ('like_torso', '{side}_upper_arm', None, None),
          ('like_{side}_forearm', '{side}_upper_arm', -0.03, 0.03),
          ('like_{side}_hand', '{side}_forearm', -0.015, 0.015),
          ('like_neck', 'torso', -0.02, 0.02), ('like_head', 'neck', -0.02, 0.02),
          ('skin_neck', 'torso', 0.025, -0.036), ('skin_neck', 'head', 0.040, 0.074))
#: The segments whose bones a likeness's hands stand for, and what of the robot's own head is kept
#: where no figure's is worn: by its name, or its name's end.
HANDS = ('left_hand', 'left_fingers', 'right_hand', 'right_fingers')
KEPT, ENDS = ('jaw', 'nose', 'lips'), ('_ear', '_eye')
#: A drive is bolted: BOLTS heads a face of its motor's can, on a circle CIRCLE of its radius, a
#: hexagon BOLT_R round stood BOLT_M proud.
BOLTS, CIRCLE, BOLT_R, BOLT_M = 6, 0.72, 0.005, 0.004
#: A guard clears what stands by its segment at rest - a drive's can and its gearbox, a tube
#: (CLEARED, a part's name's start) - within NEAR_M of the segment's axis (the build's,
#: `machine.body.guards`) and DRUM_M of its ends.
CLEARED, DRUM_M = ('drive_', 'inv_', 'gear_', 'hung'), 0.06


def faces(axis, corners, triangles, spots):
    """(over, under): how far along `axis` the can (`corners`, `triangles`) stands over and under each
    of `spots` (n, 3) seen down its axis - its face there either way, a turned motor's slope or hub
    (`bells`) as a drum's flat; -inf over and inf under where none of it is."""
    from coaxial.model.blocks import numpy as np
    e1 = np.cross(axis, (0.0, 0.0, 1.0) if abs(axis[2]) < UPRIGHT else (1.0, 0.0, 0.0))
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    flat = np.stack([corners @ e1, corners @ e2], 1)[triangles]            # (t, 3, 2)
    a, b, c = flat[:, 0], flat[:, 1], flat[:, 2]
    q = np.stack([spots @ e1, spots @ e2], 1)[:, None]                     # (n, 1, 2)
    den = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
    den = np.where(np.abs(den) < 1e-15, np.nan, den)
    u = ((b[:, 1] - c[:, 1]) * (q[..., 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (q[..., 1] - c[:, 1])) / den
    v = ((c[:, 1] - a[:, 1]) * (q[..., 0] - c[:, 0]) + (a[:, 0] - c[:, 0]) * (q[..., 1] - c[:, 1])) / den
    w = 1.0 - u - v
    height = (corners @ axis)[triangles]
    at = u * height[:, 0] + v * height[:, 1] + w * height[:, 2]
    inside = (u >= -1e-9) & (v >= -1e-9) & (w >= -1e-9)
    return np.where(inside, at, -np.inf).max(axis=1), np.where(inside, at, np.inf).min(axis=1)


def _bolts(axis, corners, triangles):
    """A drive's bolts' mesh: BOLTS heads on either face of the can (`corners`, `triangles`, its
    part's frame) along its `axis` on a circle CIRCLE of its radius, each on its face where it
    stands (`faces`), a hexagon's prism each, steel."""
    from coaxial.model.blocks import numpy as np
    along = corners @ axis
    radius = float(np.linalg.norm(corners - np.outer(along, axis), axis=1).max())
    e1 = np.cross(axis, (0.0, 0.0, 1.0) if abs(axis[2]) < UPRIGHT else (1.0, 0.0, 0.0))
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    turn = np.arange(6) * (math.pi / 3.0)
    head = BOLT_R * (np.outer(np.cos(turn), e1) + np.outer(np.sin(turn), e2))
    sides = [row for i in range(6) for row in ((i, (i + 1) % 6, i + 6), ((i + 1) % 6, (i + 1) % 6 + 6, i + 6))]
    one = np.array(sides + [(6, 7, 8), (6, 8, 9), (6, 9, 11), (9, 10, 11)])  # known(form: a hexagon's lid, its corners by their number)
    ring = 2.0 * math.pi * np.arange(BOLTS) / BOLTS
    spots = CIRCLE * radius * (np.outer(np.cos(ring), e1) + np.outer(np.sin(ring), e2))
    over, under = faces(axis, corners, triangles, spots)
    cs, ts = [], []
    for face, way in ((over, 1.0), (under, -1.0)):
        for k in range(BOLTS):
            centre = axis * float(face[k]) + spots[k]
            ts.append(one + 12 * len(cs))
            cs.append(np.vstack([centre + head, centre + head + axis * (way * BOLT_M)]))
    out = np.vstack(cs)
    return out, np.vstack(ts), np.zeros((len(out), 2)), np.full(len(out), BOLT)


def framed(gone=()):
    """[(name, parent, joints, offset, rest, mesh)]: the mechanism's parts (`mechanism.parts`), a
    hard shell's each (`lit.HARD`: a servo drawn solid reads as one) in the livery's paints - a
    tube's black carbon, a board's black, a drive's motor and its board anodised and its
    gearbox darker, the rest steel -, after each drive's motor its bolts ('bolts_' and
    its joint); those named in `gone` kept empty."""
    from coaxial.model.blocks import numpy as np
    carbon, laminate, out = paint(CARBON), paint(mechanism.PCB), []
    for *head, (corners, triangles, uv, materials) in mechanism.parts():
        name = head[0]
        ink = SERVO if name.startswith(('drive_', 'inv_')) else GEAR if name.startswith('gear_') else np.where(
            materials == carbon, TUBE, np.where(materials == laminate, BOARD, STEEL))
        mesh = (corners, triangles, uv, np.where(materials >= PAINTED, ink, materials))
        out.append((*head, tuple(each[:0] for each in mesh) if name in gone else mesh))
        if name.startswith('drive_') and name not in gone:
            joint = name[len('drive_'):]
            out.append(('bolts_' + joint, head[1], (), head[3], 0.0,
                        _bolts(np.array(drums.AXES[joint][0]), corners, triangles)))
    return out


def own(meshes, extra):
    """{segment: points}: the robot's own shell where its guards are laid with no body beside
    its figure - its limbs' and its trunk's lofts, its busts on that, each told over its faces
    (`shapes.faced`): by its corners alone a height with none behind took the bust's reach
    ahead for its back's (`guards._reach`), and a back's guard stood 49 mm behind what it covers."""
    from coaxial.model.blocks import numpy as np
    slim = {True: (1.0, 1.0, 1.0), False: (LIMB_SLIM, 1.0, LIMB_SLIM)}
    out = {seg: faced(*mesh[:2]) * slim[seg == 'torso']
           for seg, mesh in meshes.items() if seg == 'torso' or seg.partition('_')[2] in guards.LIMB}
    busts = [faced(*rest[1][:2]) + np.asarray(rest[0], float) for name, _parent, *rest in extra
             if len(rest) == 2 and name.endswith('_bust') and not name.startswith('cloth_')]
    out['torso'] = np.vstack([out['torso'], *busts])
    return out


def _skin_neck(figured):
    """Smooth closed neck and nape skin loft (`shapes.loft`), tinted to match `like_head` or coaxial neck sheath.

    known(form: its rings, its ends and where the sheath starts, m; its paints)."""
    from coaxial.model.blocks import numpy as np
    rings = [(-0.040, 0.056, 0.056, -0.005), (-0.020, 0.050, 0.054, -0.004),
             (-0.0082, 0.048, 0.053, -0.0036), (-0.0078, 0.048, 0.053, -0.0036),
             (0.000, 0.046, 0.052, -0.003), (0.025, 0.043, 0.048, -0.002),
             (0.042, 0.040, 0.036, 0.008), (0.058, 0.036, 0.032, 0.011),
             (0.068, 0.031, 0.027, 0.012), (0.074, 0.030, 0.026, 0.012)]
    mat = (paint((172, 138, 121)) if figured else
           (lambda c: np.where(c[:, 1] < -0.008, paint((236, 239, 246), hard=True), paint((30, 33, 40), hard=True))))
    return loft(finer(rings, -0.040, 0.074, 0.004), mat, poles=(-0.044, 0.076))


def standing(parts_, frames):
    """[(name, parent, corners, triangles)]: those of `parts_` with any, in the world, `frames` each one's
    (turn, spot) at rest."""
    return [(part[0], part[1], part[5][0] @ frame[0].T + frame[1], part[5][1]) for part, frame in zip(parts_, frames)
            if frame is not None and len(part[5][0])]


def seats(placed, rested):
    """[part]: each side's seat, its net and the rim about it, clear of the drives it turns with and of the
    pelvis - `placed` {name: (turn, spot)} at rest, `rested` what stands there (`standing`)."""
    from coaxial.model.blocks import numpy as np
    out, pelvis = [], [(c, t) for _n, parent, c, t in rested if parent == 'pelvis']
    for name, side in (('left', 1.0), ('right', -1.0)):
        joint = placed[name + '_hip_yaw'][1]
        drive = ([(n, c, t) for n, parent, c, t in rested if parent == name + '_hip_yaw'], joint)
        out.append((name + '_seat', name + '_hip_yaw', (), tuple(-joint), 0.0, seat.plate(side, drive, pelvis)))
        rc, rt, ru, rm = seat.rim(side, drive, pelvis)
        out.append(('rim_' + name + '_seat', name + '_hip_yaw', (), tuple(-joint), 0.0,
                    (rc, rt, ru, rm if (rm >= PAINTED).all() else np.full(len(rc), PAD))))
    return out


def _liked_parts(liked, body, skip_head):
    """What of the likeness's parts `liked` stands in the place of the robot's own (WORN): its head and hair, but with
    `skip_head`, and its hands - the body's, `body` {segment: its part}, where one is."""
    out = [part for part in liked if part[0] in WORN
           and not (skip_head and part[0] in ('like_head', 'like_hair', 'like_fall'))
           and not (body and part[0].endswith('_hand'))]
    return out + [part for seg, part in body.items() if seg.endswith('_hand')]


def _set_on(part):
    """A likeness's `part` as one of the robot's, its shell's paint a tube's, its head's open mouth cut out."""
    from coaxial.model.blocks import numpy as np
    name, parent, *rest = part
    joints, offset = (rest[0], rest[1]) if len(rest) == 3 else ((), rest[0])
    c, t, u, m = rest[-1]
    if name == 'like_head':
        t = t[~(m[t] == OPEN).any(axis=1)]
        used, inv = np.unique(t, return_inverse=True)
        c, t, u, m = c[used], inv.reshape(-1, 3), u[used], m[used]
    return name, parent, joints, offset, 0.0, (c, t, u, np.where(m == SHELL, TUBE, m))


def _shelled(meshes, extra, figured):
    """What of the robot's own shell is kept: its shoes and, with no figure's head (`figured`), its head and that one's
    parts (KEPT, ENDS)."""
    from coaxial.model.blocks import numpy as np
    out, z0 = [], (0.0, 0.0, 0.0)
    for seg, (corners, triangles, uv, materials) in meshes.items():
        if seg.endswith(('_foot', '_toes')):
            out.append(('shell_' + seg, seg, (), z0, 0.0, (corners, triangles, uv, np.full(len(corners), TUBE))))
        elif seg == 'head' and not figured:
            out.append(('shell_head', seg, (), z0, 0.0, (corners, triangles, uv, np.where(materials == SHELL, FRAME, materials))))
    return out + [('shell_' + name, parent, (), rest[0], 0.0, rest[1]) for name, parent, *rest in extra
                  if len(rest) == 2 and parent == 'head' and not figured and (name in KEPT or name.endswith(ENDS))]


def _bridges(body):
    """The tubes that bridge the bare arms of a `body` {segment: its part}, each side's upper arm's and forearm's."""
    from coaxial.model.blocks import numpy as np
    out = []
    if not body:
        return out
    for s, side in ((1.0, 'left_'), (-1.0, 'right_')):
        ua = tube((0.0, -0.065, 0.0), (-0.014 * s, -0.150, -0.016), 0.0125, paint(CARBON))  # known(form: the upper arm's bridge, m)
        fa = tube((0.0, -0.085, 0.0), (0.0, -0.146, -0.015), 0.010, paint(CARBON))  # known(form: the forearm's, m)
        out += [('hung_bridge_' + side + seg, side + seg, (), (0.0, 0.0, 0.0), 0.0, (*mesh[:3], np.full(len(mesh[0]), TUBE)))
                for seg, mesh in (('upper_arm', ua), ('forearm', fa))]
    return out


def _gone(worn, coax):
    """The mechanism's parts a likeness's hands and the coaxial build's own neck stand for."""
    out = HANDS if any(part[0].endswith('_hand') for part in worn) else ()
    if not coax:
        return out
    return out + tuple(p[0] for p in mechanism.parts()
                       if p[0] not in ('head', 'board_neck', 'board_head')
                       and p[0].endswith(('_neck', '_neck_frame', '_head')))


def parts(meshes, extra, liked: Any = None, own_head=False):
    """[(name, parent, joints, offset, rest, mesh)]: mechanism (`framed`), head, hands, shoes and
    guards on `meshes`/`extra` and optional `liked` (`likeness.worn` / `form.worn`), laid over the
    body or own shell."""
    liked = list(liked or ())
    body = {part[1]: part for part in liked if part[0].startswith('form_')}
    coax = mechatronics.ROBOT != mechatronics.BASE
    skip_head = own_head and coax
    worn = _liked_parts(liked, body, skip_head)
    figured = skip_head or any(part[0] == 'like_head' for part in worn)
    out = framed(_gone(worn, coax))
    if skip_head:
        out = [(*p[:5], tuple(a[:0] for a in p[5])) if p[0] == 'head' else p for p in out]
    elif coax:
        out.append(('skin_neck', 'neck', (), (0.0, 0.0, 0.0), 0.0, _skin_neck(figured)))
    out += [_set_on(part) for part in worn] + _shelled(meshes, extra, figured)
    placed, frames = at_rest(out)
    if skip_head:
        from coaxial.graphics import head_coax
        out.extend(head_coax.terminal_parts(placed['torso'][1], placed['neck'][1], placed['head'][1]))
        placed, frames = at_rest(out)
    out += seats(placed, standing(out, frames)) + _bridges(body)
    return out + [(name, parent, (), offset, 0.0, mesh) for name, parent, offset, mesh in guards.laid(cleared(out, body, meshes, extra))]


def beside(corners, frame, hard, reach=NEAR_M, aside=math.inf):
    """(`corners`, what of `hard` [corners in the world] stands by them): both in the segment's `frame` (turn, spot) -
    within `reach` of its axis and `aside` of its middle, a limb's NEAR_M round."""
    from coaxial.model.blocks import numpy as np
    turn, spot = frame
    low, high = float(corners[:, 1].min()) - DRUM_M, float(corners[:, 1].max()) + DRUM_M
    by = [at[(at[:, 1] > low) & (at[:, 1] < high) & (np.hypot(at[:, 0], at[:, 2]) < reach) & (np.abs(at[:, 0]) <= aside)]
          for at in ((world - spot) @ turn for world in hard)]
    return corners, np.vstack([np.zeros((0, 3)), *by])


def cleared(parts_, body, meshes, extra):
    """{segment: (corners, the mechanism's by it), its frame}: the surfaces the robot's guards
    are laid on - a body's parts' (`body` {segment: its 'form_' part}) or, with none, its own
    shell's (`own`) -, and with each what of its own limb's mechanism (`clears`) in `parts_` stands by its segment at
    rest (CLEARED): a guard clears the drum it lies over, a knee's cup its knee's."""
    surfaces = {seg: faced(*part[-1][:2]) for seg, part in body.items()} or own(meshes, extra)
    placed, frames = at_rest(parts_)
    hard = [(part[1], part[5][0] @ frame[0].T + frame[1]) for part, frame in zip(parts_, frames)
            if frame is not None and len(part[5][0]) and part[0].startswith(CLEARED)]
    return {seg: beside(corners, placed[seg], [at for par, at in hard if par in clears(seg)]) for seg, corners in surfaces.items()}

