#!/usr/bin/env python3
"""The robot's posture as what bears it holds it (`postures.poses`, `postures.seat`).

The kernel's `canonical_posture_bundle.lisp`: the seat's chain against its landing, the blend over what bears the
robot, the atlas read, its ask sat on the chair. The stance's hollow back, whole stood and gone sat."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report


#: How far ahead of where a straight back has it the stance may stand the robot's mass over its soles, m: standing still
#: alone - its walk is a straight back's, and stumbled with its mass 13 mm ahead.
MASS_M = 0.020
#: ... and where its legs' lean is found, how near its soles' middle its mass is laid, m.
MIDDLE_M = 0.001


def _seated(hips, behind, trunk):
    """(y, fr, knee, ankle) of the robot's sensed sat, its soles flat on the floor, its hip joints `hips` m up
    and `behind` m behind its ankles (`seated.legs`), its pelvis pitched `trunk` rad forward, its way along
    the world's z."""
    import numpy as np
    from machine.law import modal
    from machine.moves import seated
    from machine.body.figure import ANKLE_H
    from machine.moves.leap import MIDDLE
    knee, ankle = seated.legs(hips, behind)
    hx, hy = seated.hips(knee, ankle)
    y, fr = np.zeros(modal.SENSED), np.zeros(modal.FRAME)
    fr[modal.ROT] = (0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0)
    y[modal.QUAT] = (math.cos(0.5 * trunk), math.sin(0.5 * trunk), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    y[modal.SOLE] = (0.09, 0.0, 0.0, -0.09, 0.0, 0.0)
    y[modal.HIP] = (0.09, ANKLE_H + hy, hx - MIDDLE, -0.09, ANKLE_H + hy, hx - MIDDLE)
    return y, fr, knee, ankle


def test_the_seat_holds_the_robots_legs_as_it_sits(report):
    """`postures.seat`: the robot's hips where a seat lands them (`seated.legs`: 0.40-0.55 m up, 0.10-0.30 m
    behind its ankles), its pelvis pitched -0.3 to 0.3 rad, its knee as landed - each leg's hip and ankle the
    landing's (`seated.posed`)."""
    import numpy as np
    from machine.law import modal, postures
    from machine.stack import rounds
    from machine.moves import seated
    worst = 0.0
    for hips in (0.40, 0.47, 0.55):
        for behind in (0.10, 0.20, 0.30):
            for trunk in (-0.3, 0.0, 0.3):
                y, fr, knee, ankle = _seated(hips, behind, trunk)
                pose = np.zeros(len(rounds.DRIVEN))
                pose[modal.CHAIN[:, 1]] = knee
                deg = seated.posed(knee, ankle, trunk)
                want = np.radians([[deg[side + j] for j in ('hip', 'knee', 'ankle')] for side in ('left_', 'right_')])
                worst = max(worst, float(np.abs(postures.seat(y, fr, pose) - want).max()))
    report.check("sat, each leg's hip and ankle the landing's, 27 seats and pitches", worst < 1e-9, '%.1e rad' % worst)


def test_the_robots_legs_as_what_bears_its_holds_them(report):
    """`postures.poses` over what bears the robot (`ortho.MANIFOLDS`): its soles alone, the crouch's pose bit for
    bit (its walk's), its side, its back and its hands the same; the seat alone, `postures.seat`'s legs, the
    rest of it the crouch's; half on each, half way; its knees as asked whatever bears it; a let-go
    leg on the same, an open chain (`machine.moves.emancipation`)."""
    import numpy as np
    from machine.body import bends
    from machine.law import modal, postures
    from machine.texts import ortho
    from machine.stack import rounds
    names = rounds.DRIVEN
    y, fr, knee, _ankle = _seated(0.47, 0.2, 0.1)
    bend, arms, reaches, folds = columns = (bends.crouch(names), bends.swing(names), bends.reach(names), bends.fold(names))
    posture, knees = np.linspace(-0.3, 0.3, len(names)), tuple(modal.CHAIN[:, 1])
    posture[list(knees)] = 0.0
    a = np.zeros(modal.ASK)
    a[modal.BEND], a[modal.SWUNG], a[modal.REACHED], a[modal.ELBOWED] = knee, 0.1, -0.2, 0.3
    crouch = posture + bend * a[modal.BEND] + arms * a[modal.SWUNG] + reaches * a[modal.REACHED] + folds * a[modal.ELBOWED]
    hot, seat_at = np.eye(len(ortho.MANIFOLDS)), ortho.MANIFOLDS.index('ischial')

    def posed(w, let_go=(0.0, 0.0)):
        a[modal.LET_GO] = let_go
        return postures.poses(a, y, fr, posture, *columns, knees, w)[1]

    seat = postures.seat(y, fr, crouch)
    alone = {m: posed(hot[k]) for k, m in enumerate(ortho.MANIFOLDS)}
    rest = np.ones(len(names), bool)
    rest[modal.CHAIN.ravel()] = False
    report.check('its soles, the robot\'s side, its back and its hands alone: the crouch bit for bit',
                 all(np.array_equal(alone[m], crouch) for m in ('plantar', 'trochanter', 'dorsal', 'palmar')))
    sat = alone['ischial']
    report.check("the seat alone: the robot's legs the seat's, its knees and the rest of it the crouch's",
                 np.allclose(sat[modal.CHAIN], seat, rtol=0.0, atol=1e-12) and np.array_equal(sat[rest], crouch[rest])
                 and np.array_equal(sat[list(knees)], crouch[list(knees)]),
                 'legs %.1e rad off' % float(np.abs(sat[modal.CHAIN] - seat).max()))
    half = posed(0.5 * (hot[0] + hot[seat_at]))
    report.check('half on the robot\'s soles and half on the seat: its legs half way',
                 np.allclose(half[modal.CHAIN], 0.5 * (crouch[modal.CHAIN] + seat), rtol=0.0, atol=1e-12))
    hung = posed(hot[seat_at], (1.0, 0.0))
    report.check("a leg let go: on the seat's posture as the other, an open chain", np.array_equal(hung, sat),
                 '%.1e rad off' % float(np.abs(hung - sat).max()))


def test_the_posture_atlas_reads_whole(report):
    """The kernel's 1-jet posture atlas (`canonical_posture_bundle.lisp`) and its specializers
    (`posture_specializers.lisp`): seven postures, each its origin, its three modal columns and its hang
    law - the seat's shank plumb, its soles unloaded -; the blend, the reconstruction, the synthesizer
    and the five specializers its stages."""
    from machine.texts import dsp
    got = dsp.read(dsp.KERNEL)
    atlas = got['canonical-posture-soa-atlas']
    layout, postures = atlas['memory-layout'], atlas['postures']
    report.check('seven postures, each its origin, three columns and a hang law',
                 len(postures) == layout['num-canonical-postures'] == 7.0
                 and all(len(p['modal-basis-columns']) == layout['num-modal-columns'] and 'origin-q0' in p
                         and 'gravity-hang-law' in p for p in postures.values()), str(sorted(postures)))
    hang = postures['ischial-seated']['gravity-hang-law']
    report.check("the seat's hang: its shank plumb, on its soles unloaded",
                 hang['enabled'] is True and hang['dangling-q0']['tibiofemoral'] == 1.5708
                 and ':plantar-bilateral' in hang['trigger-on-unloaded-patch'], str(hang))
    stages = ('blend-manifold-posture-jet', 'reconstruct-modal-pose', 'xform-posture-manifold-synthesizer',
              'specialize-posture-dangling-crural-hang', 'specialize-posture-appendage-brace',
              'specialize-posture-seated-archetype', 'specialize-posture-recumbent-archetype',
              'specialize-posture-protective-breakfall')
    report.check('the blend, the reconstruction, the synthesizer and the five specializers its stages',
                 all(isinstance(got.get(k), dsp.Stage) for k in stages),
                 str([k for k in stages if not isinstance(got.get(k), dsp.Stage)]))


def test_sat_the_robots_legs_are_asked_as_the_seat_holds_them(report):
    """Down onto the chair and up (`chair`), sat - the seat 0.8 of what bears the robot or more, felt -: the
    robot's ask's hips and ankles (`postures.poses`, `cascade.opening`) within 1 deg of its legs where the crouch's
    column asks 34-43 deg off them (`bends.crouch`, hip and ankle half the knee, findings/support.md). Judged by the median
    of five sittings begun a hair apart: one of them alone reads 0.7 to 1.6 deg at the same code, 2 of 9 past 1."""
    import numpy as np
    from machine.law import modal
    from machine.texts import ortho
    from tools.sim import scenarios
    seat, legs = ortho.MANIFOLDS.index('ischial'), modal.CHAIN[:, [0, 2]]
    knees, runs = modal.CHAIN[:, [1, 1]], []

    def laid(s):
        g = s['g']
        if g['n'] % g['every'] == 1 and 'posture' in g.get('ask', {}) and g['weighed_w'][seat] >= 0.8:
            q, posture = np.asarray(g['s']['q']), g['posture']
            crouch = posture[legs] + g['bend'][legs] * (q[knees] - posture[knees])
            runs[-1].append((np.abs(np.asarray(g['ask']['posture'])[legs] - q[legs]), np.abs(crouch - q[legs])))
    rose = [(runs.append([]), scenarios.ran('chair', wobble=turned, laid=laid)['met'])[1] for turned in (-2e-4, -1e-4, 0.0, 1e-4, 2e-4)]
    sat = min(len(offs) for offs in runs)
    asked, crouched = (np.degrees(np.median([np.mean([o[k] for o in offs], axis=0) for offs in runs], axis=0)) if sat
                       else np.full((2, 2), np.nan) for k in (0, 1))
    report.check("sat, the robot's hips and ankles asked within 1 deg of its legs, and the robot rose",
                 all(rose) and sat > 100 and bool(np.all(asked < 1.0)),
                 '%d passes sat at the least; asked off (hip, ankle) %s deg, the crouch %s' % (
                     sat, np.round(asked, 2).tolist(), np.round(crouched, 1).tolist()))


def _faces(placed, name):
    """How far the segment `name` of the frames `placed` leans ahead of plumb, deg."""
    turn = placed[name][1]
    return math.degrees(math.atan2(turn[2][1], turn[1][1]))


def test_the_robot_stands_with_a_hollow_back(report):
    """`figure.stand` and `figure.rest`, laid as one (`World.stand_at`): each sole level, its ankle as far behind its hip as the legs
    lean, the pelvis tipped and the trunk leant back, the head level and the arms plumb on it; its mass over its soles'
    middle, where its law holds it, within MIDDLE_M - or, its legs' lean told, no more than MASS_M ahead of where a straight
    back has it; and its pelvis off its stance (`tipped.leant`) none, whatever way it faces."""
    from machine import libm
    from machine.body import build, figure, tipped
    segs, ahead = build.segments(), {}
    for hollow in (0.0, 1.0):
        placed = figure.frames(figure.stand(hollow), *figure.rest(hollow))
        mass = sum(kg for kg, _at, _about in segs.values())
        ahead[hollow] = sum(segs[n][0] * figure.add(placed[n][0], figure.apply(placed[n][1], segs[n][1]))[2] for n in segs) / mass - placed['left_foot'][0][2]
    leans = {name: _faces(placed, name) for name in ('pelvis', 'torso', 'head', 'left_upper_arm', 'left_foot')}
    want = {'pelvis': figure.STAND_PELVIS, 'torso': -figure.STAND_BACK, 'head': 0.0, 'left_upper_arm': 0.0, 'left_foot': 0.0}
    behind = placed['left_thigh'][0][2] - placed['left_foot'][0][2]
    lean = (figure.THIGH + figure.SHANK) * math.sin(math.radians(tipped.legs_lean()))
    low = placed['left_foot'][0][1] - figure.ANKLE_H
    report.check('its pelvis %+.0f deg, its trunk %+.0f, its head level, its arms plumb, its soles flat, its hips %.0f mm ahead' % (
        figure.STAND_PELVIS, -figure.STAND_BACK, 1e3 * lean),
        all(abs(leans[n] - want[n]) < 0.1 for n in want) and abs(behind - lean) < 1e-3 and abs(low) < 1e-3,
        '%s, the ankle %.1f mm behind its hip, its sole %.2f mm off the floor' % ({n: round(v, 3) for n, v in leans.items()}, 1e3 * behind, 1e3 * low))
    middle, found = (figure.BALL - figure.HEEL) / 2.0, bool(figure.STAND_BACK) and figure.STOOD_LEGS is None
    report.check("its mass over its soles' middle within %.0f mm, its legs' lean found; told, no more than %.0f mm ahead of where a "
                 'straight back has it' % (1e3 * MIDDLE_M, 1e3 * MASS_M),
                 abs(ahead[1.0] - middle) < MIDDLE_M if found else abs(ahead[1.0] - ahead[0.0]) < MASS_M,
                 '%.1f mm ahead of its ankle, its soles\' middle %.1f, straight %.1f' % (1e3 * ahead[1.0], 1e3 * middle, 1e3 * ahead[0.0]))
    off = [tipped.leant(tipped.rested(libm.cos(0.5 * yaw), libm.sin(0.5 * yaw))) for yaw in (0.0, 1.0, -2.5)]
    report.check('stood, its pelvis is off its stance by none whatever way it faces; upright, by its tip',
                 max(off) < 1e-5 and abs(tipped.leant((1.0, 0.0, 0.0, 0.0)) - figure.STAND_PELVIS) < 1e-9, '%s deg' % off)


def _framed_straight(world, body, limbs, dt):
    """The frame the robot's statics lay of `world` set down with a straight back (`figure.stand(0.0)`), its soles on the
    floor, as `sprung.statics_laid` lays its stance's: the plant's own, at `hollow.FRAMED`."""
    import numpy as np
    from machine.body import figure
    from machine.law import hollow, modal, statics
    from machine.process import sprung
    from machine.senses import edge, estimate
    from machine.stack import wbc
    world.reset(figure.stand(0.0), where=(0.0, 1.0, 0.0))
    low = min(float(f['pts'][:, 1].min()) for f in wbc.sense(body, world.data.qpos, world.data.qvel)['feet'])
    world.reset(figure.stand(0.0), where=(0.0, 1.0 - low, 0.0))
    s = sprung.sensed(body, estimate.laid(body, world.data.qpos[0:3]), edge.laid(world), limbs)
    y = modal.sensed(s, (0.0, 0.0), np.zeros(modal.SENSED))
    return statics.frame(y, body.mass, 0.0, 0.0, 0.0, 0.0, float(np.mean(s['q'][list(body.knees)])), dt=dt)[hollow.FRAMED]


def test_the_back_straightens_as_the_robot_sits(report):
    """`hollow.kept` on the frame (`hollow.FRAMED`) and the posture's joints: whole in a walk's height and a hop's, a straight
    back's (`figure.stand(0.0)`, what a seat, a bed and a floor are laid out for) on a seat, lain back and borne - the frame it
    goes to the one the robot's world lays set down straight -; and nowhere a jump."""
    import numpy as np
    from machine.body import figure
    from machine.law import hollow, latent, modal
    from machine.process import sprung
    from machine.stack import rounds
    from machine.texts import ortho
    world, body, _m, _driven, limbs, _sense, _est, _s, _y, fr, _rest, _rest_y = sprung.statics_laid()
    names, framed = list(rounds.DRIVEN), fr[hollow.FRAMED].copy()
    stood, straight = (np.radians([figure.stand(whole)[n] for n in names]) for whole in (1.0, 0.0))
    g = {'joints': [figure.JOINTS.index(n) for n in names], 'posture': stood.copy(), 'fr': fr, 'st': np.zeros(3 * latent.P),
         'y': np.zeros(modal.SENSED)}
    hollow.laid(g)
    flat = framed if g['hollow'] is None else framed + g['hollow'][1]

    def told(axial=0.0, lean=0.0, seat=0.0, paced=0.0, speed=(0.0, 0.0)):
        out, bears = np.zeros(latent.OUT), np.zeros(len(ortho.MANIFOLDS))
        out[latent.REF][[modal.AXIAL, modal.PITCH]] = axial, lean / modal.PITCH_RAD
        bears[ortho.FURNITURE.start] = seat
        g['st'][latent.NOW][latent.GAIN] = paced
        g['y'][modal.VCOM], g['_hollow_sped'] = (speed[0], 0.0, speed[1]), 0.0
        hollow.kept(g, out, bears)
        return np.concatenate([g['posture'], fr[hollow.FRAMED]])
    still = (0.0, 0.0)
    stands = [float(np.abs(told(speed=speed, **kw) - np.concatenate([stood, framed])).max())
              for kw, speed in (({}, still), ({'axial': 0.1}, still), ({'lean': 0.36}, still), ({}, (0.06, 0.10)))]
    sits = [float(np.abs(told(speed=speed, **kw) - np.concatenate([straight, flat])).max())
            for kw, speed in (({'axial': 1.57}, still), ({'lean': -1.57}, still), ({'axial': 1.0, 'seat': 0.45}, still),
                              ({'axial': 0.065, 'paced': 1.0}, still), ({'axial': 0.6, 'lean': 0.36}, still),
                              ({}, (0.0, -0.6)), ({}, (0.3, 0.3)))]
    report.check('stood still its back is hollow whole; walking, crouched to hop, sat, lain back, on an edge and going over the '
                 'floor by a pull or a shove it is straight',
                 max(stands + sits) < 1e-15, 'off %s and %s rad' % (stands, sits))
    # the knees' bend is laid off the frame's knee and added to the posture's: the frame left at a stance's 2 degrees
    # under a posture gone to 6, a crouch asked 0.60 stood at 0.68 and a walk asked 0.25 strode at 0.34
    plant = _framed_straight(world, body, limbs, float(fr[modal.DT]))
    report.check('and its frame then - its pitch, its knees\' rest, its legs\' reach, its arms\' hang - is the one its world '
                 'lays set down straight, within 1e-6',
                 float(np.abs(flat - plant).max()) < 1e-6 and (g['hollow'] is None or float(np.abs(flat - framed).max()) > 1e-4),
                 'gone %s, the world\'s %s, stood %s' % (np.round(flat, 6).tolist(), np.round(plant, 6).tolist(),
                                                        np.round(framed, 6).tolist()))
    # gone by its speed it comes back over a second: back at once it came and went with a stand's sway after a stop
    dt, back = float(fr[modal.DT]), []
    for speed in (0.6, 0.0, 0.0):
        back.append(hollow.sped(back[-1] if back else 0.0, speed, dt))
    report.check('sped up it is gone at once, and slowed it comes back over %.0f s, not at once' % hollow.BACK_S,
                 back[0] == 1.0 and 1.0 - 3.0 * dt / hollow.BACK_S < back[2] < back[1] < 1.0, 'gone %s' % np.round(back, 4).tolist())
    way = np.linspace(0.0, 2.0, 2001)
    most = max(float(np.abs(np.diff([hollow.gone(*(x if k == i else 0.0 for i in range(4))) for x in way])).max()) for k in range(4))
    most = max(most, float(np.abs(np.diff([hollow.sped(0.0, x, 0.001) for x in way])).max()))
    report.check('and it goes smoothly', most < 0.02, 'at most %.4f of it in a thousandth of a unit' % most)
    # a floor is told from where the robot stands: laid from its pelvis, the stairs' risers lay 49 mm on and its toe met one
    from machine.process import worker
    from machine.world import floor
    at, back = (0.3, 0.9, -1.2), figure.ahead() if g['hollow'] is not None else 0.0

    def anchored(heading, **kw):
        told(**kw)
        g['est'], g['heading'] = {'pos': at}, heading
        worker.told_floor(g, floor.told_stairs())
        return float(fr[modal.MAP_AT][0]) - at[0], float(fr[modal.MAP_AT][1]) - at[2]
    got = [anchored(0.0), anchored(0.5 * math.pi), anchored(0.0, axial=1.57)]
    worker.told_floor(g, None)
    report.check('a floor told the robot is laid from its ankles: %.0f mm behind its pelvis as it stands hollow, whichever way it '
                 'heads; under its pelvis, its back straight' % (1e3 * back),
                 max(abs(a - b) for one, want in zip(got, ((0.0, -back), (-back, 0.0), (0.0, 0.0))) for a, b in zip(one, want)) < 1e-9,
                 'laid %s m off its pelvis' % [tuple(round(v, 4) for v in one) for one in got])


ROSTER = [test_the_seat_holds_the_robots_legs_as_it_sits, test_the_robots_legs_as_what_bears_its_holds_them,
          test_the_robot_stands_with_a_hollow_back, test_the_back_straightens_as_the_robot_sits,
          test_the_posture_atlas_reads_whole, test_sat_the_robots_legs_are_asked_as_the_seat_holds_them]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
