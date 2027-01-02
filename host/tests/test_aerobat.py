"""The aerobat on its airfield, its routine and its gate course in wind; every craft's variants flown."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report
from aerobat_kit import test_aerobat_keeps_its_deck
from aerobat_rounds_kit import test_it_knows_its_wheels_bear_it, test_its_page_flies_the_laps
from aerobat_wing_kit import TESTS as WINGS


def _routine():
    """The aerobat's card flown on its airfield: `{stage: [rows]}`, stages, sky, step records."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, se3mpc
    dt, by_stage, stages, recs, prev_c, prev_w = 1.0 / 120.0, {}, [], [], None, None
    top = aerobat.PULL_MAX
    rest, foot = se3mpc.points(aerobat)[2], aerobat.SKID_M + aerobat.FOOT_M
    rc, rs = math.cos(airfield.RUNWAY_RAD), math.sin(airfield.RUNWAY_RAD)
    sky, core, law = aerobat.Sky(airfield.solids()), aerobat.Core(), aerokin.fresh()
    sky.stand(False)
    route = aerobatics.routine(aerobat.CARD)
    for k in range(int(160.0 / dt)):
        state = sky.state()
        route['seen'] = dict(aerokin.seen(law, state, dt, aerobat.PULL_MAX, top), spent=False)
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        ans = core.step(law, row, state, dt, aerobat.PULL_MAX)
        sky.step(ans.speeds + ans.controls, dt)
        ctrl, spin = ans.controls, tuple(float(x) for x in state['spin'])
        dc = 0.0 if prev_c is None else max(abs(a - b) for a, b in zip(ctrl, prev_c))
        aa = 0.0 if prev_w is None else max(abs(a - b) / dt for a, b in zip(spin, prev_w))
        recs.append((stage, dc, aa))
        prev_c, prev_w = ctrl, spin
        shown = aerokin.FALL if stage == 'burn' and law['doing'] == aerokin.FALL else stage
        turned = not stages or stages[-1] != shown
        stages += [shown] * turned
        if turned and stages[-2:] == ['land', 'idle']:
            break
        turn, vel = state['turn'], state['vel']
        by_stage.setdefault(stage, []).append({
            'h': state['h'], 'v': state['v'], 'r11': float(turn[1][1]), 'lift': state['lift'],
            'tilt': math.degrees(math.acos(max(-1.0, min(1.0, float(turn[1][1]))))),
            'held': law['held'], 'along': float(state['at'][0]) * rs + float(state['at'][2]) * rc,
            'across': float(state['at'][0]) * rc - float(state['at'][2]) * rs,
            'vz': float(vel[2]), 'hdg': law['heading'][0], 'span': abs(float(turn[1][0])),
            'tip': state['h'] + foot + float(min(rest @ turn[1])),
            'w': core.wingborne, 'knife': row.get('knife', 0.0), 'roll': row.get('roll', 0.0),
            'roll_ang': core.roll_ang, 'sp0': abs(float(state['spin'][0])),
            'belly': float(turn[1][2]), 'ahead': float(vel @ turn[:, 1])})
        if sky.hit is not None:
            break
    return by_stage, stages, sky, recs


def _opening_in_wind():
    """The routine's opening (`idle` .. `prop-hang`) flown with `core.plan` at 50 Hz and 10x
    `core.step` at 500 Hz in `weather.air(3)`, as the live page flies it."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, weather
    dt, tick = 0.02, 0.002
    rc, rs = math.cos(airfield.RUNWAY_RAD), math.sin(airfield.RUNWAY_RAD)
    sky, core, law = aerobat.Sky(airfield.solids()), aerobat.Core(), aerokin.fresh()
    sky.stand(False)
    opened = [row[0] for row in aerobat.CARD].index('prop-hang') + 1
    route, air = aerobatics.routine(aerobat.CARD[:opened]), weather.air(3)
    max_roll, max_across, stage = 0.0, 0.0, 'idle'
    for k in range(int(55.0 / dt)):
        st = sky.state()
        route['seen'] = dict(aerokin.seen(law, st, dt, aerobat.PULL_MAX, aerobat.PULL_MAX), spent=False)
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        along = core.plan(law, row, st, dt, aerobat.PULL_MAX)
        for _ in range(10):
            ans = core.step(law, row, sky.state(), tick, aerobat.PULL_MAX, None, along)
            weather.blown(air, tick)
            sky.step(ans.speeds + ans.controls, tick, air)
        if core.roll_ang > 0.0:
            max_roll = max(max_roll, core.roll_ang)
            st = sky.state()
            max_across = max(max_across, abs(float(st['at'][0]) * rc - float(st['at'][2]) * rs))
        if sky.hit is not None or (stage == 'prop-hang' and law['held']):
            break
    return sky.hit, stage, bool(law['held']), max_roll, max_across


def test_aerobat_routine(report):
    """The aerobat's routine on its airfield: takeoff, teardrop, knife-edge, rolling harrier, 3D figures, landing."""
    from cores_kit import transition_violations
    from machine.aircraft import aerobat, airfield
    c, stages, sky, recs = _routine()
    hit_w, stage_w, held_w, roll_w, across_w = _opening_in_wind()
    hov, ft, burn, hold, land = (c[k] for k in ('prop-hang', 'full tilt', 'burn', 'hold', 'land'))
    ke = [p for p in c['knife pass'] if abs(p['knife']) > 0.99]
    tr = c['torque-roll']
    rh = [p for p in c['rolling harrier'] if p['roll_ang'] > 0.0]
    # the opening's turns are the knife pass's: the rolling harrier's line is straight, begun off a box turn
    turns = [p for p in c['knife pass'] if abs(p['knife']) < 0.1 and p['roll_ang'] == 0.0]
    gl, gd = [p['along'] for p in c['lift'] if p['h'] < 0.03], [p['along'] for p in land if p['h'] < 0.03]
    lo_a, hi_a = airfield.RUNWAY_ALONG
    report.check('aerobat rolls its runway, flies a knife-edge and low rolling harrier back and forth, and its 3D figures',
                 c['spool'][0]['tilt'] > 55.0 and len(gl) > 20 and max(gl) - min(gl) > 3.0
                 and min(p['along'] for p in ke) <= lo_a and max(p['along'] for p in ke) >= hi_a
                 and min(p['along'] for p in tr) <= lo_a + 0.5 and max(p['along'] for p in tr) >= hi_a - 0.5
                 and sorted(p['tip'] for p in ke)[len(ke) // 2] < 0.06
                 and all(p['tip'] > 0.0 and p['span'] > 0.94 and abs(p['belly']) < 0.35 and p['ahead'] > 16.0
                         for p in ke)
                 and max(p['sp0'] for p in turns) < 2.7 and 'rolling harrier' in stages
                 and len(rh) > 250 and max(p['roll_ang'] for p in rh) > 7.8
                 and max(p['belly'] / max(1e-6, math.sqrt(max(0.0, 1.0 - p['r11'] ** 2))) for p in rh) > 0.98
                 and min(p['belly'] / max(1e-6, math.sqrt(max(0.0, 1.0 - p['r11'] ** 2))) for p in rh) < -0.98
                 and max(p['r11'] for p in rh) > 0.70
                 and all(0.35 < p['h'] < 2.7 and abs(p['across']) < 1.5 and p['tip'] > 0.10 for p in rh)
                 and hit_w is None and stage_w == 'prop-hang' and held_w and roll_w > 7.8 and across_w < 1.5
                 and abs(hov[-1]['h'] - aerobat.STUNTS['hover']['height']) < 0.06 and hov[-1]['held']
                 and c['harrier'][-1]['h'] > aerobat.STUNTS['climbing_harrier']['height'] - 0.5
                 and min(p['tilt'] for p in c['waterfall']) < 65.0 and max(p['tilt'] for p in c['waterfall']) > 115.0
                 and min(p['r11'] for p in c['snap-roll']) < -0.80 and max(p['v'] for p in ft) > 9.0,
                 'stages %s, wind opening (%s, %s, roll %.2f, across %.2f m)' % (
                     stages[-4:], hit_w, stage_w, roll_w, across_w))
    report.check('aerobat arrests its burn over the floor and lands on its runway',
                 max(p['tilt'] for p in ft + burn) < 10.0 and max(p['h'] for p in burn) > 12.0
                 and min(p['lift'] for p in burn if p['r11'] > 0.5) < 2.0 and stages.count('fall') == 1
                 and abs(hold[-1]['h'] - aerobat.FLOOR_M) < 0.05 and c['final'][-1]['w'] > 0.5
                 and len(gd) > 20 and min(p['v'] for p in land if p['h'] < 0.03) > -1.0
                 and max(p['h'] for p in land[-60:]) < 0.025 and abs(land[-1]['vz']) < 0.02
                 and land[-1]['tilt'] > 55.0 and land[-1]['hdg'] > 0.60 and sky.hit is None,
                 'hit %s, touch %.2f m/s' % (sky.hit, min(p['v'] for p in land if p['h'] < 0.03)))
    v_dc, v_aa = transition_violations(recs)
    land_dc = max(r[1] for r in recs if r[0] == 'land')
    report.check('aerobat stage changes stay within adjacent maxima and land step < 0.5',
                 not v_dc and not v_aa and land_dc < 0.5, 'dc=%s aa=%s land=%.4f' % (v_dc, v_aa, land_dc))


def test_aerobat_airfield_laps(report):
    """The aerobat laps its airfield course in gusty wind and lands along the runway."""
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, senses, weather
    dt, tick, foot = 0.02, 0.002, aerobat.SKID_M + aerobat.FOOT_M
    rc, rs = math.cos(airfield.RUNWAY_RAD), math.sin(airfield.RUNWAY_RAD)
    sky, core, law = aerobat.Sky(airfield.solids()), aerobat.Core(), aerokin.fresh()
    route, air, eyes = aerobatics.routine(airfield.CARD), weather.air(7, 'gusty'), senses.eyes(7)
    top = aerobat.PULL_MAX
    stages, misses, crossed, touches = [], [], 0, []
    sides: list[bool | None] = [None] * len(airfield.GATES)
    for k in range(int(130.0 / dt)):
        st = senses.told(eyes, sky.state(False))
        route['seen'] = dict(aerokin.seen(law, st, dt, aerobat.COURSE_SPHERE, top), spent=False)
        stage, row = aerobatics.fly(route, k * dt, ('held', 'fit') if law['held'] else ('fit',))
        if not stages or stages[-1] != stage:
            stages.append(stage)
        along = core.plan(law, row, st, dt, aerobat.COURSE_SPHERE)
        for _ in range(10):
            ans = core.step(law, row, senses.told(eyes, sky.state(False), tick), tick, aerobat.COURSE_SPHERE, None, along)
            weather.blown(air, tick)
            sky.step(ans.speeds + ans.controls, tick, air)
        st = sky.state()
        (x, y, z), belly = (float(v) for v in st['at']), abs(float(st['turn'][1][2]))
        if stage == 'land' and st['h'] < 0.03:
            touches.append((abs(x * rc - z * rs), st['v']))
        for g, (gx, gy, gz, heading, wide, high) in enumerate(airfield.GATES):
            s, c = math.sin(math.radians(heading)), math.cos(math.radians(heading))
            side, across = (x - gx) * s + (z - gz) * c > 0.0, (x - gx) * c - (z - gz) * s
            if sides[g] is False and side and abs(across) < 10.0:
                crossed += 1
                lx, lz = airfield.placed(*airfield.TRACK[int(airfield.S_GATES[g])][:2])
                kept = ((lx - gx) * c - (lz - gz) * s) * across > 0.0 and abs(across) > wide / 2 + aerobat.HALF_M
                knife = wide == airfield.SLOT_M
                inside = (abs(across) < wide / 2 - (0.3 if knife else aerobat.HALF_M)
                          and gy - high / 2 + 0.3 < st['h'] + foot < gy + high / 2 - 0.3 and (belly < 0.35 or not knife))
                misses += [g] * int(not (kept if wide == airfield.PYLON_M else inside))
            sides[g] = side
        if sky.hit is not None or (len(stages) > 3 and stage == 'idle'):
            break
    st = sky.state()
    ahead = float(st['at'][0]) * rs + float(st['at'][2]) * rc
    report.check('aerobat laps its airfield in gusty wind through every gate and lands on its runway',
                 sky.hit is None and route['lap']['laps'] == airfield.LAPS and not misses
                 and crossed >= airfield.LAPS * len(airfield.GATES) and stages[-2:] == ['land', 'idle']
                 and st['h'] < 0.025 and math.hypot(*st['vel']) < 0.03
                 and airfield.RUNWAY_ALONG[0] < ahead < airfield.RUNWAY_ALONG[1]
                 and law['heading'][0] * rc + law['heading'][1] * rs > 0.98,
                 'hit %s, laps %s, crossed %d, missed %s, %s, %.1f m along' % (
                     sky.hit, route['lap']['laps'], crossed, misses, stages[-2:], ahead))
    report.check('wing-low flare holds gusty crosswind touchdown within 0.5 m of the runway centreline',
                 bool(touches) and max(a for a, _v in touches) < 0.50 and min(v for _a, v in touches) > -0.50,
                 'across %.3f m, touch %.3f m/s' % (
                     max((a for a, _v in touches), default=math.nan),
                     min((v for _a, v in touches), default=math.nan)))


def test_every_craft_flies_as_built(report):
    """Each craft's variants (`machine.aircraft.variants`) fly its card to landing."""
    import importlib
    from machine import aircraft
    from tools.sim import flights
    got = flights.rows(variants_only=True)
    named = [(kind, text) for kind in aircraft.CRAFTS for text in aircraft.variants(kind)[1:]]
    own = {kind: importlib.import_module('machine.aircraft.' + ('quad' if kind == 'quad' else kind + '.airframe'))
           .MANIFEST['vehicle'] for kind in aircraft.CRAFTS}
    report.check('every craft variant flies its card to its landing, its own vehicle: %s' % ', '.join(t for _k, t in named),
                 len(named) > 0 and [(r['kind'], r['text']) for r in got] == named
                 and all(r['landed'] and r['vehicle'] != own[r['kind']] for r in got),
                 '; '.join('%s %s' % (r['text'], r.get('error') or '%s %.2f kg, %d stages in %.1f s%s' % (
                     r['vehicle'], r['mass'], r['stages'], r['seconds'], '' if r['landed'] else ', not landed'))
                     for r in got))


def test_aeroblocks_static_scaling(report):
    """AeroLisp `(use ...)` blocks scale rotor, flapping-wing and monoplane polars from geometry."""
    from typing import Any
    from machine.aircraft import aeroblocks, aerolisp, compile as aircraft_compile
    c = aerolisp.AeroLispCompiler()
    blocks: dict[str, Any] = aircraft_compile.blocks()
    mr_base = blocks['swashplate_550_3d'][1]
    mr = aeroblocks.kv_block([['use', 'swashplate_550_3d'], ['radius', 2.0 * mr_base['radius']]],
                             aeroblocks.AERO_BLOCKS['main_rotor'], c, None, None, blocks, 'main_rotor')
    tr_base = blocks['tail_110_antitorque'][1]
    tr = aeroblocks.kv_block([['use', 'tail_110_antitorque'], ['radius', 2.0 * tr_base['radius']]],
                             aeroblocks.AERO_BLOCKS['tail_rotor'], c, None, None, blocks, 'tail_rotor')
    fw_base = blocks['dune_4wing_flapper'][1]
    fw = aeroblocks.kv_block([['use', 'dune_4wing_flapper'], ['wing_span', 2.0 * fw_base['wing_span']]],
                             aeroblocks.AERO_BLOCKS['flapping_wings'], c, None, None, blocks, 'flapping_wings')
    as_base = blocks['unlimited_3d_monoplane'][1]
    surf = aeroblocks.kv_block(
        [['use', 'unlimited_3d_monoplane'], ['wing_span', 2.0 * as_base['wing_span']],
         ['prop_radius', 2.0 * as_base['prop_radius']], ['tail_arm', 1.5 * as_base['tail_arm']],
         ['elevator_limit', math.radians(30.0)]],
        aeroblocks.AERO_BLOCKS['aero_surfaces'], c, None, None, blocks, 'aero_surfaces')
    elev_ratio = math.sin(math.radians(30.0)) / math.sin(as_base['elevator_limit'])
    report.check('main and tail rotors scale k_thrust ~ r^4 and k_drag / k_cyclic / rotor_inertia ~ r^5',
                 abs(mr['k_thrust'] / mr_base['k_thrust'] - 16.0) < 1e-6
                 and abs(mr['k_drag'] / mr_base['k_drag'] - 32.0) < 1e-6
                 and abs(mr['k_cyclic'] / mr_base['k_cyclic'] - 32.0) < 1e-6
                 and abs(mr['rotor_inertia'] / mr_base['rotor_inertia'] - 32.0) < 1e-6
                 and abs(tr['k_thrust'] / tr_base['k_thrust'] - 16.0) < 1e-6
                 and abs(tr['k_drag'] / tr_base['k_drag'] - 32.0) < 1e-6
                 and abs(tr['rotor_inertia'] / tr_base['rotor_inertia'] - 32.0) < 1e-6)
    report.check('flapping wings and monoplane surfaces scale thrust, drag, inertia, pitch, cd_induced and moments',
                 abs(fw['k_thrust'] / fw_base['k_thrust'] - 8.0) < 1e-6
                 and abs(fw['k_drag'] / fw_base['k_drag'] - 16.0) < 1e-6
                 and abs(fw['rotor_inertia'] / fw_base['rotor_inertia'] - 8.0) < 1e-6
                 and abs(fw['blade_pitch'] / fw_base['blade_pitch'] - 2.0) < 1e-6
                 and abs(fw['k_roll'] / fw_base['k_roll'] - 8.0) < 1e-6
                 and abs(surf['k_thrust'] / as_base['k_thrust'] - 16.0) < 1e-6
                 and abs(surf['prop_inertia'] / as_base['prop_inertia'] - 32.0) < 1e-6
                 and abs(surf['k_roll'] / as_base['k_roll'] - 4.0) < 1e-6
                 and abs(surf['k_pitch'] / as_base['k_pitch'] - 1.5 * elev_ratio) < 1e-6
                 and surf['cd_induced'] < as_base['cd_induced'])
    vt = aeroblocks.kv_block([['use', 'vertical_climb_brake'], ['climb_speed', 6.5]],
                             aeroblocks.KIN_BLOCKS['vertical'], c, None, None, blocks, 'vertical')
    gov_b, obs_b = blocks['heli_3d_governor'][1], blocks['eso_3d_observers'][1]
    env_b, hor_b = blocks['standard_arena_envelope'][1], blocks['orbit_circle'][1]
    gov = aeroblocks.kv_block([['use', 'heli_3d_governor'], ['tail_speed', 2.0 * gov_b['tail_speed']]],
                              aeroblocks.DYN_BLOCKS['governor'], c, aeroblocks.DYN_REQUIRED['governor'], None, blocks,
                              'governor')
    obs = aeroblocks.kv_block([['use', 'eso_3d_observers'], ['turn_bandwidth', 2.0 * obs_b['turn_bandwidth']]],
                              aeroblocks.DYN_BLOCKS['observers'], c, aeroblocks.DYN_REQUIRED['observers'], None, blocks,
                              'observers')
    env = aeroblocks.kv_block([['use', 'standard_arena_envelope'], ['hover_height', 2.0 * env_b['hover_height']],
                               ['hover_lean', 12.0]],
                              aeroblocks.KIN_BLOCKS['envelope'], c, None, None, blocks, 'envelope')
    hor = aeroblocks.kv_block([['use', 'orbit_circle'], ['orbit_radius', 4.0 * hor_b['orbit_radius']]],
                              aeroblocks.KIN_BLOCKS['horizontal'], c, None, None, blocks, 'horizontal')
    from machine.aircraft.aerobat import airframe as aa
    from machine.aircraft.helicopter import airframe as ha
    from machine.aircraft.ornithopter import airframe as oa
    rot_b, rb_q, rb_a, cool_b = (blocks['quad_x_16x14'][1], blocks['quad_x_body'][1],
                                 blocks['aerobat_monoplane_body'][1], blocks['aluminium_finned_block'][1])
    rot = aeroblocks.kv_block([['use', 'quad_x_16x14'], ['disc_radius', 2.0 * rot_b['disc_radius']]],
                              aeroblocks.AERO_BLOCKS['rotors'], c, None, None, blocks, 'rotors')
    rb_wide = aeroblocks.kv_block([['use', 'quad_x_body'], ['hub_x', 2.0 * rb_q['hub_x']]],
                                  aeroblocks.DYN_BLOCKS['rigid_body'], c, aeroblocks.DYN_REQUIRED['rigid_body'],
                                  None, blocks, 'rigid_body')
    rb_size = aeroblocks.kv_block(
        [['use', 'aerobat_monoplane_body'], ['mass', 8.0 * rb_a['mass']],
         ['skid_span', 2.0 * rb_a['skid_span']], ['skid_height', 2.0 * rb_a['skid_height']],
         ['strut_aft', 2.0 * rb_a['strut_aft']], ['strut_fore', 2.0 * rb_a['strut_fore']]],
        aeroblocks.DYN_BLOCKS['rigid_body'], c, aeroblocks.DYN_REQUIRED['rigid_body'], None, blocks, 'rigid_body')
    cool = aeroblocks.kv_block([['use', 'aluminium_finned_block'], ['sink_mass', 2.0 * cool_b['sink_mass']]],
                               aeroblocks.DYN_BLOCKS['cooling'], c, (), None, blocks, 'cooling')
    report.check('rotors, rigid-body principal inertias and heatsink capacity scale statically with geometry and mass',
                 abs(rot['k_thrust'] / rot_b['k_thrust'] - 16.0) < 1e-6
                 and abs(rot['k_drag'] / rot_b['k_drag'] - 32.0) < 1e-6
                 and abs(rot['prop_inertia'] / rot_b['prop_inertia'] - 32.0) < 1e-6
                 and abs(rb_wide['inertia_xx'] - rb_q['inertia_xx']) < 1e-9
                 and rb_wide['inertia_yy'] > 2.0 * rb_q['inertia_yy']
                 and rb_wide['inertia_zz'] > 3.0 * rb_q['inertia_zz']
                 and all(abs(rb_size[k] / rb_a[k] - 32.0) < 1e-6
                         for k in ('inertia_xx', 'inertia_yy', 'inertia_zz'))
                 and abs(cool['sink_capacity'] - 2.0 * cool_b['sink_capacity']) < 1e-6)
    report.check('Glauert wake floor, governor, ESO, envelope and horizontal spot gains scale statically',
                 vt['wake_floor'] == 13.0
                 and abs(gov['tail_ratio'] - 2.0 * gov_b['tail_ratio']) < 1e-6
                 and abs(obs['wind_bandwidth'] - 2.0 * obs_b['wind_bandwidth']) < 1e-6
                 and abs(obs['wind_regularization'] - 0.5 * obs_b['wind_regularization']) < 1e-6
                 and abs(env['top_height'] - 2.0 * env_b['top_height']) < 1e-6 and env['sky_lean'] == 12.0
                 and abs(hor['spot_kp'] - 0.25 * hor_b['spot_kp']) < 1e-6
                 and abs(hor['spot_kd'] - 0.5 * hor_b['spot_kd']) < 1e-6
                 and ha.WAKE_FLOOR_M_S == 2.0 * ha.KINEMATICS['vertical']['climb_speed']
                 and oa.WAKE_FLOOR_M_S == 2.0 * oa.KINEMATICS['vertical']['climb_speed']
                 and aa.WAKE_FLOOR_M_S == 2.0 * aa.KINEMATICS['vertical']['climb_speed'])


def test_so3_observer_and_inverted_abort(report):
    """Wind observer and smooth target match compiled C twins; inverted spent abort lands cleanly."""
    from machine.aircraft import quad
    from cores_kit import check_so3_observer_and_smooth
    import test_quad
    check_so3_observer_and_smooth(report)
    full, inv = test_quad.flown(), []
    for kind, min_tilt in (('tumble', 170.0), ('flip', 170.0), ('orbit', 20.0), ('unwind', 20.0)):
        most = max((r for r in full if r['name'] == kind), key=lambda r: r['tilt'])
        cut = test_quad.flown(spent_at=most['t'])
        idx = next((i for i, r in enumerate(cut) if r['flat']), len(cut))
        way = [r for r in cut[idx:] if r['name'] in ('descend', 'land')]
        # spent at its most tilt, a pass either way: at 2.5 turns a second a pass is 9 degrees of the turn
        inv.append((cut[idx - 1]['name'] == kind and most['tilt'] > min_tilt and abs(cut[idx - 1]['t'] - most['t']) < 0.02,
                    all(r['hit'] is None for r in cut),
                    min(r['h'] for r in way if r['name'] == 'descend') >= quad.FLOOR_M - 0.02,
                    abs(way[-1]['h']) <= 0.005 and abs(way[-1]['v']) <= 0.05))
    report.check('spent upside-down in its flips or low-banked in orbit/unwind, the quad lands with no strike',
                 all(all(row) for row in inv), str(inv))


def test_aerobat_speed_bank(report):
    """Out of a turn at 12-19 m/s the aerobat levels within 2 deg; straight in gusts within 5 deg."""
    from aero_kit import check_aerobat_speed_bank
    check_aerobat_speed_bank(report)


def test_aerobat_gusty_landings(report):
    """Still, constant-wind and gusty landings touch under 0.5 m/s within 0.5 m of centreline and stop on runway."""
    from aero_kit import check_aerobat_gusty_landings
    check_aerobat_gusty_landings(report)


def test_aerobat_page_in_wind(report):
    """The aerobat's live two-board page flies calm, gusty and turbulent air with zero strikes."""
    from aerobat_kit import check_aerobat_page_in_wind
    check_aerobat_page_in_wind(report)


def test_aerobat_torque_roll_and_course(report):
    """Torque-roll holds the tail fin steady still and in wind; tightened course pushes 3.2+ g cleanly."""
    from aerobat_kit import check_aerobat_torque_roll_and_course
    check_aerobat_torque_roll_and_course(report)


ROSTER = (
    test_aerobat_routine,
    test_aerobat_airfield_laps,
    test_aerobat_speed_bank,
    test_aerobat_gusty_landings,
    test_aerobat_keeps_its_deck,
    test_aerobat_page_in_wind,
    test_its_page_flies_the_laps,
    test_it_knows_its_wheels_bear_it,
    test_aerobat_torque_roll_and_course,
    test_every_craft_flies_as_built,
    test_aeroblocks_static_scaling,
    test_so3_observer_and_inverted_abort,
    *WINGS,
)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
