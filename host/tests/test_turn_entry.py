#!/usr/bin/env python3
"""A walk told to turn turns as told or brakes into it; an errand turns where a turn clears."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from phases_kit import (test_a_chair_lost_behind_the_robot_is_sought, test_a_phase_out_of_time_ends,
                        test_a_phase_that_stands_ends_a_tread,
                        test_a_turn_goes_where_it_clears_first, test_an_errand_that_flips_is_given_up,
                        test_an_unchanged_world_settles_the_errand, test_beside_the_bed_the_robot_treads_out_to_turn,
                        test_every_phase_states_its_body_and_its_end, test_the_nearest_place_to_turn_is_found_either_way)
from stops_kit import test_a_slow_walk_stops_short_of_a_stool
from steady_kit import (test_a_turn_in_place_begins_once_the_robot_has_stopped,
                        test_a_turn_in_place_ends_by_what_it_began_by, test_a_turns_gait_is_let_go_after_a_step,
                        test_a_turns_gait_lasts_a_step, test_a_walk_a_little_fast_takes_its_turn_straight,
                        test_a_walk_begins_alike_whatever_hair_it_stands_off,
                        test_no_turn_in_place_for_a_far_aim_where_a_near_one_is_ahead)
from turn_entry_fusta_kit import (test_humanoid_fusta_playback_wasd_moves_robot,
                                    test_walk_and_spin_transitions_stay_smooth)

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


def test_a_turn_in_place_lifts_its_inner_sole_first(report):
    """Told to turn on the spot from still, the robot lifts its inner sole first, its left to turn left and its right to turn
    right, and a half turn ends where it began either way. With the right lifted first both ways, past a quarter turn to
    the left it went up to 2.05 m astray and fell in 2 of 15 turns."""
    from machine.law import modal, se2
    from machine.process import worker
    from machine.world import physics
    physics.ROOM, physics.SIGHT = 0.0, 0.0
    lifted, astray, fell = [], [], []
    for way in (1.0, -1.0):
        s = worker.session()
        g = s['g']
        for _ in range(round(0.5 / worker.DT)):
            worker.stepped(s)
        at, to, first = tuple(float(v) for v in g['est']['pos']), se2.wrap_angle(float(g['heading']) + math.pi), None
        worker.apply(s, {'twist': (0.0, 0.0, way * se2.YAW_RATE), '_errand_cmd': True})
        far = 0.0
        for _ in range(round(8.0 / worker.DT)):
            worker.stepped(s)
            loads, pos = [float(v) for v in g['loads']], g['est']['pos']
            first = loads.index(0.0) if first is None and min(loads) == 0.0 else first
            far = max(far, math.hypot(float(pos[0]) - at[0], float(pos[2]) - at[2]))
            if s['fallen_at'] is not None or abs(se2.wrap_angle(to - float(g['heading']))) < modal.LIST_RAD:
                break
        lifted.append(first)
        astray.append(round(far, 2))
        fell.append(s['fallen_at'])
    report.check('to turn left the robot lifts its left sole first, to turn right its right', lifted == [0, 1], str(lifted))
    report.check('a half turn on the spot stays within 0.25 m either way', max(astray) <= 0.25 and fell == [None, None],
                 '%s m, fallen %s' % (astray, fell))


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


def test_cocoon_allows_directional_turn_out_and_sway(report):
    """Directional cocoon escape: corner halo exit never traps diagonal escape, both spins clear near a bed,
    holding W+A pivots out and resumes forward walk, and backing sway parallel to a chair never triggers a cut."""
    import numpy as np
    from machine.law import se2
    from machine.process import sprung, worker
    from machine.way import cocoon
    from machine.world import physics, room

    up = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    box = [('chair', (0.0, 0.3, 0.0), (0.5, 0.3, 0.5), up)]
    boxes = cocoon._boxes(box)
    # Near the (+x, +z) corner inside the WIDE_HALF halo: walking diagonally outward (+0.707, +0.707) must be inf.
    hx, hz = float(boxes[2][0, 0]), float(boxes[2][0, 1])
    corner = (hx - 0.02, hz - 0.02)
    diag_out = (math.sqrt(0.5), math.sqrt(0.5))
    diag_in = (-math.sqrt(0.5), -math.sqrt(0.5))
    rm_out = cocoon.ahead(boxes, corner, diag_out)
    rm_in = cocoon.ahead(boxes, corner, diag_in)
    report.check('diagonal exit from a grown box corner halo finds open room while inward reads zero',
                 math.isinf(rm_out) and rm_in == 0.0, (rm_out, rm_in))

    # Trichotomy: in a tight corner of two perpendicular walls, at most one spin direction can ever be blocked.
    corner_walls = [
        ('wall', (0.0, 1.0, 0.30), (2.0, 1.0, 0.05), up),
        ('wall', (0.30, 1.0, 0.0), (0.05, 1.0, 2.0), up),
    ]
    mock_g = {'heading': 0.0, 'things': corner_walls, 'est': {'vel': [0.0, 0.0, 0.0]},
              'world': None, '_cocoon_cut': True, 'eyes': False, '_errand': None,
              'labels': [], 't': 0.0}
    prev_room, prev_sight = physics.ROOM, physics.SIGHT
    physics.ROOM, physics.SIGHT = 1.0, 0.0
    try:
        from types import SimpleNamespace as SN
        mock_g['world'] = SN(data=SN(qpos=np.array([0.0, 0.9, 0.0])))
        sp_l = cocoon.spun(mock_g, se2.YAW_RATE, cut=True)
        sp_r = cocoon.spun(mock_g, -se2.YAW_RATE, cut=True)
        report.check('tight two-wall corner never blocks both spin directions simultaneously',
                     not (sp_l and sp_r), (sp_l, sp_r))

        # Live closed-loop: walk up to bed until halted, then hold W+A without releasing: must pivot and escape.
        s = worker.session()
        g = s['g']
        bed_face_z = room.BED_AT[1] - room.BED[2]
        sprung.relaid(g, (room.BED_AT[0], bed_face_z - 0.55), 0.0)
        for _ in range(int(round(0.4 / worker.DT))):
            worker.stepped(s)
        worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, 0.0)})
        for _ in range(int(round(4.5 / worker.DT))):
            worker.stepped(s)
        gap0 = bed_face_z - float(g['world'].data.qpos[2])
        yaw0 = float(g['heading'])
        # Hold W+A (turn left + forward) from nose-against-bed: pivots out and walks away!
        worker.apply(s, {'twist': (se2.WALK_SPEED, 0.0, se2.YAW_RATE)})
        for _ in range(int(round(5.0 / worker.DT))):
            worker.stepped(s)
        dyaw = abs(se2.wrap_angle(float(g['heading']) - yaw0))
        dx_end = float(g['world'].data.qpos[0]) - room.BED_AT[0]
        dz_end = float(g['world'].data.qpos[2]) - bed_face_z
        dist_end = math.hypot(dx_end, dz_end)
        report.check('holding W+A from halted nose-against-bed pivots out and resumes walking clear without falling',
                     s['fallen_at'] is None and dyaw >= 0.45 and dist_end >= 0.55,
                     'gap0=%.3f dyaw=%.2f rad dist_end=%.3f fell=%s doing=%s asked=%s'
                     % (gap0, dyaw, dist_end, s['fallen_at'], sprung.doing(g), g.get('asked')))

        # Live closed-loop: backing parallel to the lodge chair never triggers a lateral sway false-cut.
        s2 = worker.session()
        g2 = s2['g']
        chair_edge_x = room.CHAIR_AT[0] - room.SEAT[0]
        sprung.relaid(g2, (chair_edge_x - 0.45, room.CHAIR_AT[1]), math.pi)
        for _ in range(int(round(0.4 / worker.DT))):
            worker.stepped(s2)
        worker.apply(s2, {'twist': (-se2.BACK_SPEED, 0.0, 0.0)})
        cuts = 0
        for _ in range(int(round(3.0 / worker.DT))):
            worker.stepped(s2)
            cuts += int(bool(g2.get('_cocoon_cut')))
        drift_x = abs(float(g2['world'].data.qpos[0]) - (chair_edge_x - 0.45))
        report.check('walking backward past the lodge chair never fires a lateral-sway cocoon cut',
                     s2['fallen_at'] is None and cuts == 0 and drift_x < 0.20,
                     'cuts=%d drift_x=%.3f fell=%s' % (cuts, drift_x, s2['fallen_at']))
    finally:
        physics.ROOM, physics.SIGHT = prev_room, prev_sight


def _steered(err, aim_m, gain, *, arcing=False, corridor_m=0.0, clear=False, vy=0.0, held=0.0):
    """The twist `steer` tells the robot, its aim `err` rad off and `aim_m` m away at the walk's pace, its rhythm's
    gain `gain`, on an arc already where `arcing`, its corridor's slack `corridor_m`, an arc onto its aim `clear`; told
    each pass `held` s on as it stands, the last twist told."""
    from machine.law import latent, se2
    from machine.process import worker
    from machine.senses import edge
    from machine.way import steer
    s = worker.session()
    for _ in range(30):
        worker.stepped(s)
    g, told = s['g'], []
    py = float(edge.yaw(g['sense']))
    g.update(asked=None, has_heading=0.0, _steer=steer.ARCS if arcing else steer.GOES, heading=py)
    g['st'][latent.NOW][latent.GAIN] = gain
    heard = lambda g_, _m, c: (told.append(c['twist']), g_.update(asked=c['twist']))
    for _ in range(1 + round(held / worker.DT)):
        steer.steer(g, s['gym'], heard, err, 1.0, se2.WALK_SPEED, err, aim_m=aim_m, pyaw=py, corridor_m=corridor_m, clear=clear, vy=vy)
        worker.stepped(s)
    return told[-1]


def test_an_arc_is_told_at_the_pace_its_turn_rounds(report):
    """`steer`'s arcs: within its departure cone the robot sets off walking and turning at once, a corridor's slack
    holds an arc where none spins in place, each at the pace its turn rounds the pursuit's circle (`steer.arc_pace`)."""
    from machine.law import se2
    from machine.way import route, steer
    dep = _steered(1.4 * route.CONE, 2.0, 0.0)
    report.check('setting off within the open departure cone walks and turns simultaneously instead of spinning still',
                 dep[2] > 0.0 and 0.9 * se2.WALK_SPEED < dep[0] == steer.arc_pace(1.4 * route.CONE, 2.0, se2.WALK_SPEED, route.TURN),
                 dep)
    tight, slack = (_steered(0.75, 1.2, 1.0, arcing=True, corridor_m=cm) for cm in (0.0, 0.70))
    report.check("a corridor's slack holds an arc where none spins in place, at the pace its turn rounds it",
                 tight[0] == 0.0 and slack[2] == se2.YAW_RATE
                 and route.CORNER_SPEED < slack[0] == steer.arc_pace(0.75, 1.2, se2.WALK_SPEED, route.TURN), (tight, slack))


def test_an_arc_in_a_spins_place(report):
    """Where an arc onto its aim clears its things the robot spins in place no more (`corridor.lazy`): the pursuit's
    arc on free floor, a slower one that fits beside a wall, none in a corner; told from a stand (`steer`)."""
    import numpy as np
    from machine.law import se2
    from machine.way import corridor, free_floor, route, steer
    free = np.zeros(route.grid()[1], bool)
    walled = free.copy()
    _ic, jc = route.cell(0.0, 0.0)
    walled[:, jc + 9:] = True
    tight = walled.copy()
    tight[:, :jc - 1] = True
    open_arc, beside, cornered = (
        corridor.lazy({'held': free_floor.built(cells)}, (0.0, 0.0), 0.0, 1.5, aim_m=1.2, pace=se2.WALK_SPEED, bend=0.0,
                      going=0.0, steer_m=steer) for cells in (free, walled, tight))
    v_arc = steer.arc_pace(1.5, 1.2, se2.WALK_SPEED, route.TURN)
    field = free_floor.field(free_floor.built(walled))
    room, fits = free_floor.clear_at(field, 0.0, 0.0), free_floor.arc_fits(field, (0.0, 0.0), 1.5, 0.0)
    report.check('an arc onto an aim abeam at the pace its turn rounds it, slower than the walk, the same behind',
                 route.CORNER_SPEED < v_arc < 0.5 * se2.WALK_SPEED
                 and math.isclose(steer.arc_pace(3.0, 1.2, se2.WALK_SPEED, route.TURN),
                                  steer.arc_pace(0.5 * math.pi, 1.2, se2.WALK_SPEED, route.TURN))
                 and steer.arc_pace(0.05, 1.2, se2.WALK_SPEED, route.TURN) == se2.WALK_SPEED, '%.3f m/s' % v_arc)
    report.check("the pursuit's arc on free floor, a slower one that fits beside a wall, its bend its own, none in a corner",
                 open_arc == (True, se2.WALK_SPEED, 0.0) and beside[0] and not cornered[0]
                 and route.CORNER_SPEED <= beside[1] == fits < v_arc and fits * free_floor.ARC_LAG_S < room
                 and math.isclose(beside[2] * beside[1], route.TURN * math.sin(1.5))
                 and free_floor.arc_fits(field, (0.0, 0.0), 1.5, se2.WALK_SPEED) < fits,
                 '%s, %s, %s; room %.2f m' % (open_arc, beside, cornered, room))
    glided, turned = _steered(0.0, 1.2, 0.0, vy=0.2), _steered(1.5, 1.2, 0.0, clear=True, vy=0.2)
    report.check("the dock's glide is told with the walk's own twist and none with a turn's",
                 glided == (se2.WALK_SPEED, 0.2, 0.0) and turned == (v_arc, 0.0, se2.YAW_RATE), '%s, %s' % (glided, turned))
    spun, arced = _steered(1.5, 1.2, 0.0, held=0.5 * se2.BRAKE_S + 0.05), _steered(1.5, 1.2, 0.0, clear=True)
    report.check('from a stand the robot is told the arc where one clears; where none does the turn in place, once it stands '
                 'settled (a stop till then: `steady_kit`)',
                 spun == (0.0, 0.0, se2.YAW_RATE) and arced == (v_arc, 0.0, se2.YAW_RATE), '%s, %s' % (spun, arced))


ROSTER = [test_a_walk_told_a_slight_turn_turns_its_way_that_fast, test_a_fast_walk_brakes_into_a_turn,
          test_dynamic_furniture_clearance_and_creep, test_a_slow_walk_stops_short_of_a_stool,
          test_walk_start_shifts_weight_right_without_left_stumble,
          test_cocoon_allows_directional_turn_out_and_sway, test_walk_and_spin_transitions_stay_smooth,
          test_humanoid_fusta_playback_wasd_moves_robot, test_an_arc_is_told_at_the_pace_its_turn_rounds,
          test_a_walk_begins_alike_whatever_hair_it_stands_off, test_an_arc_in_a_spins_place, test_a_turn_in_place_lifts_its_inner_sole_first,
          test_every_phase_states_its_body_and_its_end, test_a_phase_out_of_time_ends,
          test_a_turn_goes_where_it_clears_first, test_the_nearest_place_to_turn_is_found_either_way,
          test_an_unchanged_world_settles_the_errand, test_an_errand_that_flips_is_given_up,
          test_a_phase_that_stands_ends_a_tread, test_a_turn_in_place_ends_by_what_it_began_by,
          test_a_turn_in_place_begins_once_the_robot_has_stopped,
          test_a_turns_gait_is_let_go_after_a_step, test_a_turns_gait_lasts_a_step,
          test_a_walk_a_little_fast_takes_its_turn_straight,
          test_no_turn_in_place_for_a_far_aim_where_a_near_one_is_ahead,
          test_beside_the_bed_the_robot_treads_out_to_turn, test_a_chair_lost_behind_the_robot_is_sought]


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
