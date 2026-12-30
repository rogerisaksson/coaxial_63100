"""The build whole: every mount on the figure, bare or dressed, with head, face and hands.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/robot_built.py OUT_DIR [--px N] [--dressed]

The sketches lie each in a frame of its own: the leg's and the hip's in the knee's (`leg_worn`, `leg_shaped`), the arm's
and the shoulder's in the elbow's (`arm_worn`), the neck's, the head's and the bay's in the torso's (`neck_mount`,
`neck_hosed`), the trunk's in its joint's (`trunk_clamped`, `trunk_shaped`, `trunk_worn`). The page's body (`gynoid.body`
with `likeness.FOUND` when present) supplies the head, face, hair, 5-fingered carbon hands, and posed garments (`tee`,
`sleeves`, `jeans`, `shoes`) over the mechanism. `whole(roll, dressed, turn, flex)` draws all regions bare or clothed;
`clasped()` verifies front and back hand-clasp reach and clearance.
"""
import argparse
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import mounting as m  # noqa: E402

#: Legacy fallback colour when `likeness.FOUND` is absent, and raw segment names for hands and head.
GHOST = (62, 84, 116)
UNDRAWN = ('left_hand', 'left_fingers', 'right_hand', 'right_fingers')
HEAD_SHELL = ('shell_head', 'shell_jaw', 'shell_nose', 'shell_lips', 'shell_left_ear', 'shell_right_ear',
              'shell_left_eye', 'shell_right_eye')
#: Canonical horizontal T-pose abduction roll (deg): adds to the 6-deg rest upper arm for 90-deg horizontal.
T_POSE_ROLL = 84.0
#: Hand-clasp poses (Stage-2 shoulder pitch `turn`, Stage-1 pectoral `roll`, elbow `flex`, deg): front & behind.
CLASP_FRONT = (64.0, -25.75, 0.0)
CLASP_BACK = (-38.0, -18.0, 8.0)
#: The arm's parts cut where the body hides them: the clevis's innermost x, and how far up from the elbow the bare upper
#: arm's tube and its guard are kept dressed, m.
CLEVIS_X, TUBE_Y, GUARD_Y = 0.0415, 0.165, 0.125
#: The clasp's simpler arm: the wrist's collar past the forearm's tube's radius and its end off the wrist, the elbow's
#: drum past its saddles, m.
WRIST_PAST_M, WRIST_AIR_M, ELBOW_PAST_M = 0.0022, 0.002, 0.004
#: A sheet's picture, px; the room round the whole as a share of its longest side; what stands within of a region drawn
#: close, shares of its half width.
SHEET_PX, WHOLE_HALF, CLOSE_BY = 2400, 0.52, 1.6
#: The whole's views: (name, yaw deg, pitch deg); the regions drawn close: {name: (segments, half width m, views)}.
VIEWS = (('ahead', 20.0, 6.0), ('side', 90.0, 4.0), ('behind', 200.0, 6.0))
CLOSE = {'hip': (('left_thigh', 'pelvis'), 0.20, (('ahead', 35.0, 10.0), ('behind', 215.0, 10.0))),
         'knee': (('left_shank', 'left_shank'), 0.20, (('ahead', 35.0, 10.0), ('behind', 215.0, 10.0))),
         'foot': (('left_foot', 'left_foot'), 0.18, (('side', 90.0, 8.0), ('behind', 215.0, 10.0))),
         'shoulder': (('left_upper_arm', 'left_upper_arm'), 0.18, (('ahead', 35.0, 10.0), ('behind', 215.0, 10.0))),
         'elbow': (('left_forearm', 'left_forearm'), 0.16, (('ahead', 35.0, 10.0), ('behind', 215.0, 10.0))),
         'neck': (('neck', 'neck'), 0.20, (('ahead', 25.0, 10.0), ('behind', 205.0, 10.0))),
         'trunk': (('torso', 'neck'), 0.26, (('ahead', 35.0, 10.0), ('side', 90.0, 4.0), ('behind', 215.0, 10.0)))}


@functools.lru_cache(maxsize=8)
def _figure_cached(robot, dressed, like):
    """Cached `(body, names, rest_frames, rest_corners)` for `robot`, `dressed`, and `like`."""
    import numpy as np
    from coaxial.graphics import gynoid
    _ = robot
    body = gynoid.body(dressed, None, like, True)
    names = [part[0] for part in body.parts]
    root = ((0.0, 0.0, 0.0), np.eye(3))
    frames = body.frames_at({}, root)
    pos, _n = body.pose({}, root=root, _frames=frames)
    return body, names, frames, pos


def _figure(dressed=False):
    """(the page's plated body with likeness when present, part names, rest frames, rest corners)."""
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    return _figure_cached(mechatronics.ROBOT, bool(dressed), likeness.FOUND)


def _put(tris, segment, pivot):
    """`tris` of a sketch in `segment`'s frame at `pivot`'s origin, laid where the figure stands them."""
    _body, names, frames, _pos = _figure(False)
    turn, spot = frames[names.index(segment)][0], frames[names.index(pivot)][1]
    return [(tri @ turn.T + spot, colour) for tri, colour in tris]


def _mirrored(tris):
    """`tris` on the robot's other side: mirrored in its middle, their faces kept outward."""
    return [((tri * (-1.0, 1.0, 1.0))[::-1], colour) for tri, colour in tris]


def _extract(body, names, pos, wanted):
    """[(tri, rgb)] in root frame from `body` for every part name in `wanted` found in `names`."""
    import numpy as np
    from tools.render import leg_worn as lw
    owner = np.repeat(np.arange(len(names)), [len(part[5][1]) for part in body.parts])
    index = body.index.astype(int)
    return [t for n in wanted if n in names
            for t in lw.tris(pos, index[owner == names.index(n)], body.materials)]


def _pose_arm_local(tris, turn=0.0, roll=0.0):
    """Transform `tris` in left `arm_worn` elbow frame by Stage-2 pitch `turn` deg and Stage-1 `roll` deg."""
    import numpy as np
    from tools.render import arm_worn as aw, knee_mount as km, shoulder_rolled as sr
    if not (turn or roll):
        return tris
    _p, shoulder, _w = aw.laid(False, ())
    out = tris
    if turn:
        rx = km.rx(-turn)
        out = [((t - shoulder) @ rx.T + shoulder, col) for t, col in out]
    if roll:
        piv_a = shoulder + np.array([-sr.X_ABD, 0.0, 0.0])
        c_r, s_r = math.cos(math.radians(roll)), math.sin(math.radians(roll))
        rz = np.array([[c_r, -s_r, 0.0], [s_r, c_r, 0.0], [0.0, 0.0, 1.0]])
        out = [((t - piv_a) @ rz.T + piv_a, col) for t, col in out]
    return out


def _left_hand_local(flex=0.0, turn=0.0, roll=0.0):
    """[(tri, rgb)] of the left 5-fingered hand coaxial on `forearm tube` in `arm_worn` elbow frame, posed."""
    import numpy as np
    from tools.render import arm_worn as aw, knee_mount as km
    body, names, frames, pos = _figure(False)
    part_names = ('form_left_hand',) if 'form_left_hand' in names else ('left_hand', 'left_fingers')
    raw = _extract(body, names, pos, part_names)
    turn_fa, spot_fa = frames[names.index('left_forearm')]
    turn_p, shift_p, bend_p = aw.placing()
    off = np.array([float(shift_p[0] * turn_p[0, 0]), 0.010, 0.0])
    coax = [((t - spot_fa) @ turn_fa + off, col) for t, col in raw]
    bent = km.turn(coax, bend_p * flex) if flex else coax
    return _pose_arm_local(bent, turn, roll)


def _head_and_hands(roll=0.0, turn=0.0, flex=0.0) -> dict[str, Any]:
    """{'head', 'hands': [(tri, rgb)]} in root frame with unified mecha-gynoid head and coaxial posed hands."""
    from tools.render import robot_worn as rw
    left_hand = _put(_left_hand_local(flex, turn, roll), 'left_upper_arm', 'left_forearm')
    return {'head': rw.symbolic_head(), 'hands': left_hand + _mirrored(left_hand)}


def clip_x_min(tris, x_min):
    """Clip `tris` [(tri, colour)] cleanly against half-space `x >= x_min`."""
    import numpy as np
    out = []
    for tri, col in tris:
        xs = tri[:, 0]
        if float(xs.min()) >= x_min:
            out.append((tri, col))
            continue
        if float(xs.max()) <= x_min:
            continue
        poly = []
        for i in range(3):
            a, b = tri[i], tri[(i + 1) % 3]
            ia, ib = a[0] >= x_min, b[0] >= x_min
            if ia:
                poly.append(a)
            if ia != ib:
                t = (x_min - a[0]) / (b[0] - a[0])
                poly.append(a + t * (b - a))
        for k in range(1, len(poly) - 1):
            out.append((np.stack([poly[0], poly[k], poly[k + 1]]), col))
    return out


def _posed_arm_cad(flex, turn, roll, bare_guards=True):
    """[(tri, rgb)] of the left arm CAD in `arm_worn` elbow frame, posed at `(flex, turn, roll)`."""
    from tools.render import arm_worn as aw, knee_mount as km
    _turn_p, _s, bend_p = aw.placing()
    arm_d, gd = aw.arm(flex, roll, turn), aw.guarded()
    if bare_guards:
        gf = km.turn(gd['left_forearm'], bend_p * flex) if flex else gd['left_forearm']
        ga = _pose_arm_local(gd['left_upper_arm'] + gf, turn, roll)
        clevis = clip_x_min(_put(arm_d['shoulder clevis'] + arm_d['shoulder crossbar'],
                                  'left_upper_arm', 'left_forearm'), CLEVIS_X)
        rest = _put([t for k, part in arm_d.items() if k not in ('shoulder clevis', 'shoulder crossbar')
                     for t in part] + ga, 'left_upper_arm', 'left_forearm')
        return clevis + rest
    low = [t for k in ('elbow', 'hose', 'forearm tube') for t in arm_d[k]]
    low += [(t, c) for t, c in arm_d['upper arm tube'] if t[:, 1].min() < TUBE_Y]
    gu_low = [(t, c) for t, c in gd['left_upper_arm'] if t[:, 1].min() < GUARD_Y]
    gf = km.turn(gd['left_forearm'], bend_p * flex) if flex else gd['left_forearm']
    return low + _pose_arm_local(gu_low + gf, turn, roll), [t for part in arm_d.values() for t in part] + _pose_arm_local(
        gd['left_upper_arm'] + gf, turn, roll)


_UNSET = object()


@functools.lru_cache(maxsize=8)
def _static_pelvis_torso(robot, like_found):
    """Cached rest-pose `(foot_y, leg_l, leg_r, trunk_root, guards_t_root, nm_nh)` independent of `dressed`/`like`."""
    import numpy as np
    from tools.render import leg_clamped as lc, leg_shaped as ls, leg_worn as lw
    from tools.render import neck_hosed as nh, neck_mount as nm
    from tools.render import trunk_clamped as tc, trunk_laid as tl, trunk_shaped as ts, trunk_worn as tw
    _ = (robot, like_found)
    _b, _nb, _fb, _pb = _figure(False)
    foot_y = float(_fb[_nb.index('left_foot')][1][1])
    leg = _put(ls.posed(lc.stated(), 0.0) + [t for part in lw.guards(lc.stated()).values() for t in part],
               'left_thigh', 'left_shank')
    nm_nh = {k: tuple(v) for k, v in dict(nm.posed(low=tc.seat()), **nh.posed()).items()}
    at = np.asarray(tl.joint()[0], float)
    trunk_rel = [t for (link, name), part in ts.posed().items() if link != 'hips' and name != 'tube' for t in part]
    trunk_root = _put([(tri + at, colour) for tri, colour in trunk_rel], 'pelvis', 'pelvis')
    guards_root = _put([(tri + at, colour) for tri, colour in tw.guards()], 'pelvis', 'pelvis')
    return foot_y, tuple(leg), tuple(_mirrored(leg)), tuple(trunk_root), tuple(guards_root), nm_nh


@functools.lru_cache(maxsize=16)
def _whole_cached(robot, like_found, roll, dressed, turn, flex, nod, *, head_yaw, like):
    """Cached `{name: tuple(tris)}` of the build in root frame."""
    from tools.render import chest_plate as cp, pack_laid, robot_worn as rw, shoulder_rolled as sr
    _ = (robot, like_found)
    foot_y, leg_t, leg_rt, trunk_rt, guards_rt, nm_nh = _static_pelvis_torso(robot, like_found)
    leg, leg_r = list(leg_t), list(leg_rt)
    pec = sr.chest(roll, False)['pectoral'] + sr.chest(roll, True)['pectoral'] + cp.whole()
    pack = _put([t for part in pack_laid.drawn().values() for t in part], 'torso', 'torso')
    neck = rw.trim_neck(nm_nh, nod=nod)
    shoes = rw.symbolic_shoes(dressed=dressed)
    if dressed:
        arm_low_l, arm_full_l = rw.arm_parts_dressed(flex=flex, turn=turn, roll=roll)
        arm_full_root = _put(arm_full_l, 'left_upper_arm', 'left_forearm')
        obs = (_put(pec, 'torso', 'torso') + pack + list(trunk_rt) + list(guards_rt)
               + rw.seat_nets() + leg + leg_r + arm_full_root + _mirrored(arm_full_root))
        cloth = rw.draped_clothes(roll=roll, turn=turn, flex=flex, obs_tris=obs, like=like, t_pose_roll=T_POSE_ROLL)
        leg_low = rw.trim_leg(leg, foot_y, dressed=True)
        arm = _put(arm_low_l, 'left_upper_arm', 'left_forearm')
        cad = {'left arm': arm, 'right arm': _mirrored(arm), 'left ankle': leg_low, 'right ankle': _mirrored(leg_low)}
    else:
        leg_bare = rw.trim_leg(leg, foot_y, dressed=False)
        arm = _posed_arm_cad(flex, turn, roll, bare_guards=True)
        cad = {'left leg': leg_bare, 'right leg': _mirrored(leg_bare), 'left arm': arm, 'right arm': _mirrored(arm),
               'pectoral': _put(pec, 'torso', 'torso'), 'neck': _put(neck, 'torso', 'torso'),
               'trunk': list(trunk_rt), 'trunk guards': list(guards_rt), **({'pack': pack} if pack else {})}
    out: dict[str, Any] = {k: rw.apply_livery(v) for k, v in cad.items()}
    if dressed:
        out['garments'] = cloth
    else:
        out['seat'] = rw.seat_nets()
    out['shoes'] = shoes
    out['neck skin'] = rw.neck_skin(nod=nod, head_yaw=head_yaw, like=like)
    out['head'] = rw.symbolic_head(nod=nod, head_yaw=head_yaw, like=like)
    out['hands'] = rw.symbolic_hands(roll=roll, turn=turn, flex=flex, like=like)
    return {k: tuple(v) for k, v in out.items()}


def whole(roll=0.0, dressed=False, turn=0.0, flex=0.0, nod=0.0, head_yaw=0.0, like=_UNSET):
    """{name: tris} of the build in root frame (`pelvis`), standing (`turn` deg shoulder pitch, `roll` deg pectoral
    abduction, `flex` deg elbow bend, `nod`/`head_yaw` deg head pose), bare or `dressed`, with Robot 1.0
    shoes, buttock honeycomb nets (`seat`), smooth clothes, magenta livery and closed C1 `neck skin`."""
    from coaxial.graphics import likeness
    from machine.body import mechatronics
    like = likeness.FOUND if like is _UNSET else like
    got = _whole_cached(mechatronics.ROBOT, likeness.FOUND, float(roll), bool(dressed),
                        float(turn), float(flex), float(nod), head_yaw=float(head_yaw), like=like)
    return {k: list(v) for k, v in got.items()}


def _in_the_way(figure):
    """[(tri, colour)] of what the clasping arms keep off, the root's frame: the `figure`'s guards, seat and drives
    (`_figure`), the trunk and its guards, both legs' thighs and hips."""
    import numpy as np
    from machine.body.figure import THIGH
    from tools.render import hip_clamped as hc, trunk_clamped as tc, trunk_laid as tl, trunk_worn as tw
    body, names, _frames, pos = figure
    stands = ('drive_spine', 'gear_spine', 'inv_spine', 'drive_waist', 'drive_left_hip', 'drive_right_hip', 'gear_left_hip',
              'gear_right_hip', 'hung_torso', 'hung_pelvis', 'hung_left_thigh', 'hung_right_thigh')
    wanted = [n for n in names if n in ('guard_torso', 'guard_left_thigh', 'guard_right_thigh', 'left_seat', 'right_seat')
              or n.startswith(stands)]
    at = np.asarray(tl.joint()[0], float)
    trunk = _put([(t + at, c) for (link, name), part in tc.posed().items()
                  if link != 'hips' and name != 'tube' for t, c in part], 'pelvis', 'pelvis')
    guards = _put([(t + at, c) for t, c in tw.guards()], 'pelvis', 'pelvis')
    hip = [((t + (0.0, THIGH, 0.0)), c) for group in ('thigh', 'roll', 'yaw', 'pelvis')
           for ts in hc.links()[group].values() for t, c in ts]
    hip = _put(hip, 'left_thigh', 'left_shank')
    return _extract(body, names, pos, wanted) + trunk + guards + hip + _mirrored(hip)


def _simple_arm(figure):
    """([(tri, colour)] of the upper arm down to the elbow, [...] of the forearm - straight -, where the shoulder stands) of
    the left arm as plain tubes, the elbow a drum, with the `figure`'s guards on both, `arm_worn`'s elbow's frame."""
    import numpy as np
    from tools.render import arm_worn as aw, elbow_mount as em, shoulder_rolled as sr
    body, names, frames, pos = figure
    turn_p, shift_p, _bend = aw.placing()
    _p, shoulder, wrist = aw.laid(False, ())
    _still, _gear, arm_in, arm_out = em.stack()
    over = em.laid()[12]
    face_t, face_s = over + em.ARM_SADDLE_M + em.ARM_SEAT_M, -(over + em.ROTOR_AIR + em.ROTOR_M + em.ARM_SEAT_M)
    top, spot_x = float(shoulder[1]) - sr.laid()['down'] - em.ARM_FLANGE_M, (float(shift_p[0] * turn_p[0, 0]), 0.0)
    ua = m.prism(m.circle(arm_in, 32, spot_x), face_t + em.ARM_FLANGE_M, top, em.CARBON)
    fa = m.prism(m.circle(arm_out + WRIST_PAST_M, 32, spot_x), float(wrist[1]) + WRIST_AIR_M, face_s - em.ARM_FLANGE_M, em.CARBON)
    eb = [((t + shift_p) @ turn_p, c) for t, c in em.drum(over + ELBOW_PAST_M, face_s, face_t, em.SERVO)]
    turn_ua, _spot_ua = frames[names.index('left_upper_arm')]
    turn_fa, spot_fa = frames[names.index('left_forearm')]
    gua = [((t - spot_fa) @ turn_ua, c) for t, c in _extract(body, names, pos, ('guard_left_upper_arm',))]
    gfa = [((t - spot_fa) @ turn_fa + np.array([spot_x[0], 0.0, 0.0]), c)
           for t, c in _extract(body, names, pos, ('guard_left_forearm',))]
    return ua + gua + eb, fa + gfa, shoulder


def clasped():
    """{'front_gap', 'back_gap', 'front_lap', 'back_lap', 'front_z', 'back_z', 'in_travel', 'crossing'}: verify both
    front and back hand-clasp poses stay within shoulder/elbow travel, bring left & right hands to touch at x = 0, and
    cross no body, pectoral or contralateral arm triangles."""
    import numpy as np
    from machine.body import drives
    from tools.render import arm_worn as aw, chest_plate as cp, clips, knee_mount as km
    from tools.render import shoulder_laid as sl, shoulder_mount as sm, shoulder_rolled as sr
    figure = _figure(False)
    body_obs, (upper, lower, shoulder), bend_p = _in_the_way(figure), _simple_arm(figure), aw.placing()[2]
    travel = (sl.travel(), sr.TRAVEL, drives.TRAVEL['elbow'])
    pec_still = _put(sr.pectoral_still() + _mirrored(sr.pectoral_still()) + cp.whole(), 'torso', 'torso')
    out: dict[str, Any] = {'in_travel': True, 'crossing': 0}
    for tag, (turn, roll, flex) in (('front', CLASP_FRONT), ('back', CLASP_BACK)):
        out['in_travel'] &= all(lo <= at <= hi for at, (lo, hi) in zip((turn, roll, flex), travel))
        lh_root = _put(_left_hand_local(flex, turn, roll), 'left_upper_arm', 'left_forearm')
        corners = np.vstack([t for t, _c in lh_root])
        x_min, zs = float(corners[:, 0].min()), corners[:, 2]
        out[tag + '_gap'] = round(max(0.0, 2e3 * x_min), 2)          # known(both hands' way to the middle, m to mm)
        out[tag + '_lap'] = round(max(0.0, -2e3 * x_min), 2)         # known(both hands' way past it, m to mm)
        out[tag + '_z'] = (round(float(zs.min()), 3), round(float(zs.max()), 3))
        distal = km.turn(lower, bend_p * flex) if flex else lower
        sm_p = sm.posed(turn, roll)
        sh_stage2 = [(t * (-1.0, 1.0, -1.0) + shoulder, c) for k, v in sm_p.items()
                     if k not in ('crossbar', 'clevis', 'span', 'pectoral', 'yoke') for t, c in v]
        sh_yoke = _put([(t * (-1.0, 1.0, -1.0) + shoulder, c) for t, c in sm_p['yoke']],
                       'left_upper_arm', 'left_forearm')
        l_arm = _put(_pose_arm_local(upper + distal, turn, roll) + sh_stage2, 'left_upper_arm', 'left_forearm') + lh_root
        l_move = l_arm + sh_yoke
        pec = _put(sr.chest(roll, False)['pectoral'] + sr.chest(roll, True)['pectoral'] + cp.whole(), 'torso', 'torso')
        out['crossing'] += (clips.crossed(l_move, body_obs) + clips.crossed(l_arm, pec)
                            + clips.crossed(sh_yoke, pec_still) + clips.crossed(l_move, _mirrored(l_move)))
    return out


def t_posed():
    """{'dy', 'hand_dy', 'hand_x', 'pec_cross'}: verify horizontal collinear T-pose geometry and pectoral clearance."""
    import numpy as np
    from tools.render import arm_worn as aw, shoulder_checked as sc
    _p, sh, wr = aw.laid(False, ())
    pts = _put(_pose_arm_local([(np.array([sh, np.zeros(3), wr]), (0, 0, 0))], 0.0, T_POSE_ROLL),
               'left_upper_arm', 'left_forearm')[0][0]
    lh = np.vstack([t for t, _c in _head_and_hands(T_POSE_ROLL)['hands'] if t[:, 0].mean() > 0])
    return {'dy': abs(float(pts[1, 1] - pts[0, 1])), 'hand_dy': abs(float(lh[:, 1].mean() - pts[0, 1])),
            'hand_x': float(lh[:, 0].max()), 'pec_cross': int(sc.checked()['crossing'])}


def sheets(out, px=SHEET_PX, dressed=False):
    """[path]: the whole from each of VIEWS and each region of CLOSE from its own, a PNG each in `out`, `px` a side."""
    import numpy as np
    _body, names, frames, _pos = _figure(False)
    tris = [t for part in whole(dressed=dressed).values() for t in part]
    corners = np.vstack([t for t, _c in tris])
    low, high = corners.min(axis=0), corners.max(axis=0)
    shots = [('whole from ' + name, 0.5 * (low + high), WHOLE_HALF * float((high - low).max()), yaw, pitch)
             for name, yaw, pitch in VIEWS]
    for region, ((a, b), half, views) in CLOSE.items():
        centre = 0.5 * (frames[names.index(a)][1] + frames[names.index(b)][1])
        shots += [('%s from %s' % (region, name), centre, half, yaw, pitch) for name, yaw, pitch in views]
    os.makedirs(out, exist_ok=True)
    paths = []
    for title, centre, half, yaw, pitch in shots:
        near = [(t, c) for t, c in tris if np.abs(t.mean(axis=0) - centre).max() < CLOSE_BY * half]
        path = os.path.join(out, title.replace(' ', '_') + '.png')
        m.draw(near, yaw=yaw, pitch=pitch, px=px, half=half, centre=tuple(centre)).save(path)
        paths.append(path)
    return paths


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    parser.add_argument('--px', type=int, default=2400)
    parser.add_argument('--dressed', action='store_true')
    args = parser.parse_args(argv)
    for path in sheets(args.out, args.px, args.dressed):
        print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
