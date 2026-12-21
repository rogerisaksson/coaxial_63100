#!/usr/bin/env python3
"""A full-pace walk told to turn: its way turns as told, and it brakes into a turn it cannot carry."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report

#: How long the robot walks before it is told to turn, and how long the turn is watched, s.
WALK_S, TOLD_S = 4.0, 3.0


def _walked(told):
    """(the robot's session, its worker) on an open floor: stood a moment, then at the walk's pace `WALK_S`, then
    `told` (vx, vy, wz) as an errand tells it."""
    from machine.world import physics
    from machine.process import worker
    from machine.law import se2
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    s = worker.session()
    for _ in range(round(0.8 / worker.DT)):
        worker.stepped(s)
    worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0), '_errand_cmd': True})
    for _ in range(round(WALK_S / worker.DT)):
        worker.stepped(s)
    worker.apply(s, {'twist': told, '_errand_cmd': True})
    return s, worker


def test_a_walk_told_a_slight_turn_turns_its_way_that_fast(report):
    """Told a turn under the turn gait's (`rhythm`'s still_rad_s) the walk goes on and its way turns at the rate told:
    its way followed its pelvis' own turn, 0.14 rad a step each way, at up to 1.4 rad/s, and the robot fell 3.5 s on
    in 5 of 6 walks told 0.02-0.045 rad/s."""
    from machine.law import rhythm, se2
    wz = 0.5 * rhythm.R['still_rad_s']
    s, worker = _walked((se2.WALK_SPEED, 0.0, wz))
    g, h0, n = s['g'], float(s['g']['heading']), round(TOLD_S / worker.DT)
    for _ in range(n):
        worker.stepped(s)
    rate = se2.wrap_angle(float(g['heading']) - h0) / (n * worker.DT)
    report.check('a walk told %.3f rad/s turns its way %.3f rad/s and stands' % (wz, rate),
                 s['fallen_at'] is None and abs(rate - wz) <= 0.5 * wz, 'fell at %s' % s['fallen_at'])


def test_a_fast_walk_brakes_into_a_turn(report):
    """Told an arc at the walk's pace the robot brakes as its stop does and turns once slowed to a turn's pace
    (`rhythm`'s spin_fast_m_s): handed to the turn gait at 1.2 m/s its surety sank to 0.57-0.64 in each of 75 entries,
    under what a brake's splice asks of it (`se2_gaits.SE2`'s surety_min)."""
    from machine.law import rhythm, se2
    from machine.process import gait_rows, sprung
    s, worker = _walked((se2.WALK_SPEED, 0.0, se2.YAW_RATE))
    g, sure, turned_at = s['g'], 1.0, None
    for _ in range(round(TOLD_S / worker.DT)):
        worker.stepped(s)
        sure = min(sure, float(g.get('surety', 1.0)))
        if turned_at is None and g.get('active_entry') == 'turn_left':
            turned_at = float(g['twist_actual'][0])
        if s['fallen_at'] is not None:
            break
    report.check('braked into its turn: turned at %s m/s, its surety %.2f at the least, its way turning'
                 % (turned_at if turned_at is None else round(turned_at, 2), sure),
                 s['fallen_at'] is None and turned_at is not None and turned_at <= rhythm.R['spin_fast_m_s']
                 and sure >= gait_rows.SE2['surety_min'] and sprung.doing(g) == 'turn',
                 'fell at %s, doing %s' % (s['fallen_at'], sprung.doing(g)))


def test_dynamic_furniture_clearance_and_creep(report):
    """Dynamic velocity-dependent cocoon: shrinks the furniture halo, leaves tangential walking unattenuated,
    scales speed monotonically with gap and grip, and glides at creep speed right up to the bed."""
    from machine.law import se2
    from machine.process import sprung, worker
    from machine.way import cocoon
    from machine.world import physics, room
    mono = (cocoon.speed_cap(0.08) < cocoon.speed_cap(0.30) < cocoon.speed_cap(1.00)
            and cocoon.speed_cap(0.40, mu=0.35) < cocoon.speed_cap(0.40, mu=1.0)
            and cocoon._vel_stop(0.12) < cocoon._vel_stop(0.60) < cocoon._vel_stop(1.20))
    report.check('dynamic cocoon speed_cap and emergency stopping distance scale monotonically with gap, grip, and speed',
                 mono, (round(cocoon.speed_cap(0.08), 3), round(cocoon.speed_cap(0.30), 3),
                        round(cocoon.speed_cap(1.00), 3), round(cocoon._vel_stop(0.60), 3)))
    prev_room, prev_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        s = worker.session()
        g = s['g']
        bed_face_z = room.BED_AT[1] - room.BED[2]
        bed_east_x = room.BED_AT[0] + room.BED[0]
        sprung.relaid(g, (bed_east_x + 0.22, room.BED_AT[1] - 0.6), 0.0)
        tang = cocoon.governed(g, (se2.WALK_SPEED, 0.0, 0.0))
        report.check('parallel walk beside the bed stays unattenuated by the dynamic cocoon',
                     tang == (se2.WALK_SPEED, 0.0, 0.0), tang)
        sprung.relaid(g, (room.BED_AT[0], bed_face_z - 0.95), 0.0)
        for _ in range(int(round(0.4 / worker.DT))):
            worker.stepped(s)
        m, d = g['world'].model, g['world'].data
        bed_bid = m.body('free_bed').id if 'free_bed' in [m.body(i).name for i in range(m.nbody)] else m.body('bed').id
        bed_p0 = d.xpos[bed_bid].copy()
        worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
        min_gov = math.inf
        for _ in range(int(round(7.5 / worker.DT))):
            worker.stepped(s)
            gov_x = float(g.get('governed', (0.0,))[0])
            if gov_x > 0.0 and float(g.get('asked', (0.0,))[0]) > 0.0:
                min_gov = min(min_gov, gov_x)
        gap_far = bed_face_z - float(g['world'].data.qpos[2])
        spd_far = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
        bed_moved = float(math.dist(d.xpos[bed_bid], bed_p0))
        report.check('approaching bed 0.95 m away slows smoothly and halts close without falling',
                     s['fallen_at'] is None and 0.95 - gap_far >= 0.65 and 0.05 < min_gov <= 0.45
                     and gap_far <= 0.28 and sprung.doing(g) in ('stand', 'rest') and spd_far < 0.05
                     and bed_moved < 0.02,
                     'gap=%.3fm min_gov=%.3f doing=%s spd=%.3f bed_moved=%.3f fell=%s'
                     % (gap_far, min_gov, sprung.doing(g), spd_far, bed_moved, s['fallen_at']))
        g['_cocoon_cut'] = False
        worker.apply(s, {'twist': (0.0, 0.0, 0.0)})
        sprung.relaid(g, (room.BED_AT[0], bed_face_z - 0.38), 0.0)
        for _ in range(int(round(0.4 / worker.DT))):
            worker.stepped(s)
        bed_p0 = d.xpos[bed_bid].copy()
        worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
        peak_creep = 0.0
        for _ in range(int(round(4.5 / worker.DT))):
            worker.stepped(s)
            gov_x = float(g.get('governed', (0.0,))[0])
            if gov_x > 0.0 and float(g.get('asked', (0.0,))[0]) > 0.0:
                peak_creep = max(peak_creep, gov_x)
        gap_close = bed_face_z - float(g['world'].data.qpos[2])
        spd_close = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
        bed_moved = float(math.dist(d.xpos[bed_bid], bed_p0))
        report.check('starting 0.38 m from the bed creeps forward smoothly and halts close without falling',
                     s['fallen_at'] is None and 0.38 - gap_close >= 0.10 and 0.05 < peak_creep <= 0.28
                     and gap_close <= 0.26 and sprung.doing(g) in ('stand', 'rest') and spd_close < 0.05
                     and bed_moved < 0.02,
                     'gap=%.3fm peak_creep=%.3f doing=%s spd=%.3f bed_moved=%.3f fell=%s'
                     % (gap_close, peak_creep, sprung.doing(g), spd_close, bed_moved, s['fallen_at']))
    finally:
        physics.ROOM, physics.SIGHT = prev_room, prev_sight


def test_walk_start_shifts_weight_right_without_left_stumble(report):
    """The robot shifts weight onto the right stance sole before lifting the left sole at walk start."""
    from machine.law import modal, se2
    from machine.process import worker
    from machine.world import physics
    prev_room, prev_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    try:
        s = worker.session()
        for _ in range(300):
            worker.stepped(s)
        g, d = s['g'], s['g']['world'].data
        x0, z0 = float(d.qpos[0]), float(d.qpos[2])
        worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
        lift_x, init_left, init_right = None, -1.0, 1.0
        init_steps = int(round(1.2 / worker.DT))
        for k in range(int(round(3.0 / worker.DT))):
            worker.stepped(s)
            px = float(d.qpos[0]) - x0
            if k < init_steps:
                init_left, init_right = max(init_left, px), min(init_right, px)
            if lift_x is None and tuple(int(v) for v in g['a'][modal.STANCE]) == (0, 1):
                lift_x = px
        went = float(d.qpos[2]) - z0
        report.check('the robot shifts weight right before left liftoff without a leftward stumble',
                     s['fallen_at'] is None and lift_x is not None and lift_x <= -0.015
                     and init_left <= 0.045 and abs(init_left + init_right) <= 0.015 and went >= 1.5,
                     'lift_x=%s init_left=%+.4f init_right=%+.4f went=%.3f fell=%s'
                     % (None if lift_x is None else '%+.4f' % lift_x, init_left, init_right, went, s['fallen_at']))
    finally:
        physics.ROOM, physics.SIGHT = prev_room, prev_sight


ROSTER = [test_a_walk_told_a_slight_turn_turns_its_way_that_fast, test_a_fast_walk_brakes_into_a_turn,
          test_dynamic_furniture_clearance_and_creep, test_walk_start_shifts_weight_right_without_left_stumble]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
