"""The heliquad: a stand on its head, its blades' tips on the floor, its show, shafts and joints."""
import math
import sys

from tools.dev.focus import chosen
from heliquad_forced_kit import (test_a_blade_bends_as_one_marched_does, test_a_loop_told_its_load_ahead_keeps_its_speed, test_the_course_is_sought_by_the_slopes_its_bounds_have,
                                 test_what_strikes_breaks_its_own_rotor)
from heliquad_lost_kit import test_a_lost_rotor_is_told_and_flown_home
from views_kit import Report

#: How long it is held still after a push, how hard that is, rad/s; how it stands then: how near its attitude, deg, and its place, m.
STOOD_S, PUSHED_RAD_S, LEANS_DEG, OFF_M = 2.0, 0.5, 0.5, 0.02
#: The show's: how far off its line any figure may be, m, how long its tips are to be on its pad, s.
WANDERS_M, SCRAPES_S = 0.35, 0.5
#: How deep a tip is stood in the floor, m, and how near that is to what a turning blade bears there, a share.
DEEP_M, NEAR = 0.012, 0.5
#: Two motors of a side under loads that differ: what each has, rad/s^2, of the pull its speed asks at so many 1/s; the ticks, s; how far their rotors may part, deg, and where their blades would meet.
PULLS, ASKS, TICK_S, PARTED_DEG, MEET_DEG = (2600.0, 1500.0), 60.0, 0.002, 40.0, 80.0
#: How far a side's two blades are to be apart in step and slipped by so many degrees, m: as built, and as the arms lean in a roll.
APART = ((0.0, 0.12, 0.08), (40.0, 0.08, 0.05), (60.0, 0.04, 0.025))
#: A roll as fast as the law asks, rad/s, and how long it is held, s; how far a hub leans in it, deg; how near its hubs come to where the whole of the elements have them, a share.
ROLLS, ROLLED_S, LEANT_DEG, STANDS = 25.0, 4.0, (4.0, 6.0), 0.02


def _held(head, seconds=STOOD_S):
    import numpy as np
    from machine.aircraft import aerokin, heliquad
    from machine.aircraft.heliquad import airframe, line
    from tools.sim import flights
    sign = -1.0 if head else 1.0
    laid = line.Flown((0.0, 3.0, 0.0), 0.0)
    right, up, ahead = laid.frame
    laid.frame, laid.was = (right, tuple(sign * v for v in up), tuple(sign * v for v in ahead)), ((0.0,) * 3, (0.0, sign, 0.0))
    table = line.tabled(laid.fly(line.Piece('stand', seconds, (0.0,) * 3, (0.0,) * 3, (sign, sign))))
    rows, sky, core, law = line.told(table), heliquad.Sky(), heliquad.Core(), aerokin.fresh()
    quat, out = np.zeros(4), []
    sky._mj.mju_mat2Quat(quat, table['turn'][0].reshape(9))
    sky.stand(False)
    sky.data.qpos[:3], sky.data.qpos[3:7], sky.data.qvel[3] = rows[0, :3], quat, PUSHED_RAD_S
    sky._mj.mj_forward(sky.model, sky.data)
    sky.speeds = (airframe.GOV_RAD_S,) * airframe.ROTORS
    while len(out) < len(rows):
        row = dict(heliquad.STUNTS['hover'], told={'rows': rows, 'k': len(out)})
        for state, _ans in flights.stepped(sky, core, law, row, heliquad.PULL_MAX, None):
            out.append((math.degrees(math.acos(min(1.0, sign * state['turn'][1, 1]))), float(np.abs(state['at'] - rows[0, :3]).max())))
    return out


def test_it_stands_still_on_its_head_as_upright(report):
    """A pitch's moment pushes the frame ahead, its shafts leant."""
    for head, way in ((False, 'upright'), (True, 'on its head')):
        out = _held(head)
        leans, off = max(row[0] for row in out[-len(out) // 4:]), max(row[1] for row in out)
        report.check('pushed %s it is still again in %.1f s, at its place' % (way, STOOD_S), leans < LEANS_DEG and off < OFF_M, '%.2f deg, %.0f mm' % (leans, 1e3 * off))


def test_a_rotor_turns_the_nose_by_its_lean_and_by_its_drag_alike(report):
    """The two whose pitch a turn raises."""
    from coaxial.graphics import heliquad_moved
    from machine.aircraft.heliquad import airframe
    still = (0.0,) * airframe.ROTORS
    lean = drag = 0.0
    speeds, controls = (airframe.GOV_RAD_S,) * airframe.ROTORS, (0.3, 0.0, 0.0, 0.5)
    for (x, _y, _z), (_ax, _ay, az), spin, pitch in zip(airframe.ROTOR_AT, airframe.SHAFTS, airframe.SPINS, airframe.pitches(controls)):
        thrust = airframe.rotor_thrust(pitch, 0.0, 0.0, speeds[0])
        lean, drag = lean - x * thrust * az, drag + spin * pitch * pitch
    _push, moment, _lift = airframe.pushed(airframe.rotored(speeds, airframe.pitches(controls), still, 0.0, (1.0,) * airframe.ROTORS))
    report.check('its thrust and its drag turn its nose one way', lean > 0.0 and drag > 0.0 and moment[1] > lean, '%.1f N m of %.1f' % (lean, moment[1]))
    ways = heliquad_moved._frames()['way'].tolist()
    report.check('a rotor is drawn turning against its drag on the frame', ways == [-spin for spin in airframe.SPINS], str(ways))


def test_a_tip_on_the_floor_bears_what_a_turning_blade_does(report):
    """Level on its head, its four discs' tips in the floor."""
    from machine.aircraft import heliquad, heliquad_blocks, heliquad_form as form
    from machine.aircraft.heliquad import airframe
    from machine.body import mechatronics
    from machine.solver import contacts
    sky = heliquad.Sky()
    sky.stand(False)
    sky.data.qpos[:7] = (0.0, airframe.TIPS_M + airframe._ROTOR_HALF_M * math.cos(math.radians(form.CANT_DEG)) - DEEP_M, 0.0, 0.0, 0.0, 0.0, 1.0)
    sky.data.xfrc_applied[sky.frame][1] = airframe.MASS_KG * airframe.GRAVITY
    sky._mj.mj_forward(sky.model, sky.data)
    given = float(sky.data.qfrc_constraint[1]) / airframe.ROTORS
    blade = mechatronics.library()['propellers'][mechatronics.crafts()['heliquad']['rotor']] if hasattr(mechatronics, 'library') else None
    inertia = heliquad_blocks._swung(blade) if blade else airframe.ROTOR.j * airframe.GEAR ** 2
    bears = contacts.blade_borne(DEEP_M, inertia, airframe.GOV_RAD_S / airframe.GEAR, airframe.ROTOR_R, math.sin(math.radians(form.CANT_DEG)))
    report.check('a tip %.0f mm in bears what its blade is flung out with' % (1e3 * DEEP_M), abs(given / bears - 1.0) < NEAR, '%.1f N, %.1f reckoned' % (given, bears))


def test_the_show_is_one_line_it_can_fly(report):
    """The kept show: nothing it asks is more than the craft has."""
    from tools.sim import heliquad_lines
    laid = heliquad_lines.table()
    wrong = heliquad_lines.faults(laid)
    report.check('the kept show asks for nothing it may not', wrong == [], '; '.join(wrong) or '%.0f s' % (len(laid['lift']) * heliquad_lines.line.TICK_S))
    for air in (None, 'turbulent', 'gusty'):
        off, hit = heliquad_lines.flown(laid, air)
        name, most, _s = max(off, key=lambda row: row[1])
        rubbed = {row[0] for row in off if row[2]}
        report.check('flown in %s air it keeps to it and strikes nothing' % (air or 'still'), hit is None and most < WANDERS_M, 'hit %s, %.2f m off in %s' % (hit, most, name))
        report.check('... and its blades\' tips are on its pad as it stands on its head there, nowhere else',
                     sum(row[2] for row in off) > SCRAPES_S and rubbed <= set(heliquad_lines.SCRAPES), '%.1f s, in %s' % (sum(row[2] for row in off), sorted(rubbed)))


def test_the_course_is_one_line_through_every_gate(report):
    """The kept course: gone through every gate with room at its tips, no frame near a rim."""
    from machine.aircraft import grounds, raced
    from machine.aircraft.heliquad import laps
    from tools.sim import heliquad_lap
    plan = laps.whole(raced.LAPS)
    wrong = heliquad_lap.faults(plan)
    report.check('the kept course breaks none of its bounds', wrong == [], '; '.join(wrong) or '%.1f s, laps of %.2f' % (plan['seconds'], plan['round']))
    report.check('its laps go through every gate', [k for k, _s, _far in heliquad_lap.gated(plan)] == [k % len(grounds.GATES) for k in range(1, raced.LAPS * len(grounds.GATES))], '%d' % len(plan['crossed']))
    for air in (None, 'turbulent', 'gusty'):
        most, hit = heliquad_lap.flown(air)
        report.check('flown in %s air it keeps to it and strikes nothing' % (air or 'still'), hit is None and most < WANDERS_M, 'hit %s, %.2f m off' % (hit, most))


def test_a_sides_two_rotors_keep_step(report):
    """Two motors on one shaft, one with little left."""
    from machine.aircraft import heliquad
    from terminal.views.heliquad import shaft
    speed = heliquad.airframe.GOV_RAD_S

    def run(held):
        """How far the two part over a spool up and a second's flight, deg of the rotor."""
        side, rotors, most = shaft.Side(), [{'angle': 0.0, 'w': 0.5 * speed} for _ in PULLS], 0.0
        for _ in range(1000):
            asks = side.asked(rotors, [rotor['angle'] for rotor in rotors], speed, TICK_S) if held else [speed] * len(rotors)
            for rotor, ask, pull in zip(rotors, asks, PULLS):
                rotor['w'] += TICK_S * max(-pull, min(pull, ASKS * (ask - rotor['w'])))
                rotor['angle'] = (rotor['angle'] + TICK_S * rotor['w']) % math.tau
            most = max(most, abs(math.degrees(shaft.off(rotors[0]['angle'], rotors[1]['angle']))) / heliquad.GEAR)
        return most, [rotor['w'] for rotor in rotors]
    (step, ends), (loose, _ends) = run(True), run(False)
    report.check('a side keeps step while its slower motor lags', step < PARTED_DEG and min(ends) > 0.98 * speed, '%.1f deg, %.0f and %.0f of %.0f rad/s' % (step, *ends, speed))
    report.check('and would not by its speed alone', loose > MEET_DEG, '%.0f deg' % loose)


def test_a_broken_mesh_of_its_frame_is_never_solved(report):
    """The frame's finite elements ask their mesh first (`heliquad_meshed.whole`)."""
    import numpy as np
    from machine.errors import MachineError
    from tools.render import heliquad_meshed

    def refused(points, triangles, pairs=((3, 4),)):
        """What is said of a mesh, '' of one that is let through."""
        try:
            heliquad_meshed.whole(np.array(points, float), np.array(triangles), np.array(pairs))
        except MachineError as said:
            return str(said)
        return ''
    square, two = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 2, 0)], [(0, 1, 2), (0, 2, 3)]
    broken = {'no number': (square[:2] + [(math.nan, 1, 0)] + square[3:], two), 'no area': (square[:2] + [(2, 0, 0)] + square[3:], two), 'laid twice': (square, [*two, (2, 0, 1)]),
              '2 pieces': (square, two, ((0, 1),)), 'nodes': (square + [(9, k, 0) for k in range(heliquad_meshed.MOST)], two)}
    said = {word: refused(*mesh) for word, mesh in broken.items()}
    report.check('a mesh that is not whole is refused, told why', all(word in text for word, text in said.items()), str(said)[:300])
    report.check('and a whole one let through', refused(square, two) == '', refused(square, two))


def _rolled(rolls):
    from machine.aircraft.heliquad import airframe, arms, blades
    gave, bends, none = arms.Arms(), blades.Blades(), (0.0,) * airframe.ROTORS
    for _ in range(round(ROLLED_S / arms.STEP_S)):
        gave.step([(0.0, 0.0)] * airframe.ROTORS, bends.step(none, (airframe.GOV_RAD_S,) * airframe.ROTORS, none, ((0.0, 0.0, 0.0), (0.0, 0.0, rolls)), gave.bent(), arms.STEP_S))
    return gave


def test_the_arms_give_under_their_rotors_and_the_drawing_with_them(report):
    """A roll leans each disc by its own spin, each against the one beside it."""
    import numpy as np
    from coaxial.graphics import heliquad_moved as moved
    from machine.aircraft.heliquad import airframe, arms, blades
    gave = _rolled(ROLLS)
    told, loads = gave.told(), gave.loads
    leant = np.degrees(np.sqrt((told['turn'] ** 2).sum(1)))
    report.check('a roll of %.0f rad/s leans every disc' % ROLLS, LEANT_DEG[0] < leant.min() and leant.max() < LEANT_DEG[1], '%s deg' % np.round(leant, 1).tolist())
    left, holds = loads[:, 3:].sum(0), np.array([0.0, 0.0, -ROLLS * blades.holds()[2]])
    report.check("of their spin none is left for the craft, of the air's hold on their blades all", float(np.abs(left - holds).max()) < 1e-6 and float(np.abs(loads[:, 3]).min()) > 40.0,
                 '%s N m of %.0f each' % (np.round(left, 1).tolist(), float(np.abs(loads[:, 3]).min())))
    held = (arms.rows()['give'] @ loads.reshape(-1)).reshape(-1, 6)
    off = np.abs(np.concatenate([told['move'], told['turn']], 1) - held).max(0) / np.abs(held).max(0)
    report.check('the hubs stand where its finite elements have them', off.max() < STANDS, '%.2f %% off' % (100.0 * off.max()))
    rows, still = moved.rows(), (0.0,) * airframe.ROTORS
    turns, spots = moved.placed(still, still, told)
    apart = roots = 0.0
    for k, at in enumerate(np.array(airframe.ROTOR_AT)):
        housing, boom = rows.index(('housing', k)), rows.index(('boom', k))
        apart = max(apart, float(np.abs(turns[housing] @ at + spots[housing] - at - told['move'][k]).max()))
        root = moved._laid()['root'][:, k]
        roots = max(roots, float(np.abs(turns[boom] @ root + spots[boom] - root).max()))
    report.check("what is drawn of an arm's end is where the flight has it, its root as it was", apart < 1e-9 and roots < 1e-9, '%.1e and %.1e m' % (apart, roots))
    rims, hubs = np.stack([np.array(airframe.SHAFTS), np.eye(3)[[0] * airframe.ROTORS]], 1), np.array(airframe.ROTOR_AT)
    leans, moved_to = moved.rimmed(rims, hubs, told)
    first = rows.index(('housing', 0))
    off = max(float(np.abs(leans[k] - rims[k] @ turns[first + k].T).max()) for k in range(airframe.ROTORS))
    report.check("its disc's rim leans with it and stands round its hub", off < 1e-9 and float(np.abs(moved_to - hubs - told['move']).max()) < 1e-12, '%.1e' % off)
    gave.reset()
    report.check('let go it is straight', not any(row.any() for row in gave.told().values()), '')


def _blades(end, turn, count=60):
    """Points on both blades of the left side's rotor at `end`, its first `turn` rad round, m."""
    import numpy as np
    from machine.aircraft import heliquad_form as form
    lean, out = -end * math.radians(form.CANT_DEG), []
    r, across = (v.ravel() for v in np.meshgrid(np.linspace(form.BOLT, form.TIP, count), end * np.linspace(-0.3, 0.7, 7) * form.CHORD, indexing='ij'))
    for k in range(form.BLADES):
        a = turn + math.tau * k / form.BLADES
        x, z = r * math.cos(a) - across * math.sin(a), r * math.sin(a) + across * math.cos(a)
        out.append(np.stack([x, form.DISC * math.cos(lean) - z * math.sin(lean), form.DISC * math.sin(lean) + z * math.cos(lean) + form.hub_z(end, 1.0)], 1))
    return 1e-3 * np.concatenate(out)


def test_a_front_rotors_blades_go_through_the_rear_ones(report):
    """The two discs of a side cross along one line; in step their blades are never there at once, and slipped by six teeth of the belt they still do not meet: as built, and as a roll
    leans them, one way nearer and the other farther apart."""
    import numpy as np
    from coaxial.graphics import heliquad_moved as moved
    from machine.aircraft import heliquad_form as form
    from machine.aircraft.heliquad import airframe
    still, left = (0.0,) * airframe.ROTORS, {end: airframe.SIDES.index((-1.0, end)) for end in (1.0, -1.0)}
    hub = np.array([airframe.ROTOR_AT[left[1.0]][0], 1e-3 * form.BOOM_Y, 0.0])
    for way, rolls in (('as built', 0.0), ('rolled right', ROLLS), ('rolled left', -ROLLS)):
        turns, spots = (part.copy() for part in moved.placed(still, still, _rolled(rolls).told()))
        joint = {end: moved.rows().index(('housing', k)) for end, k in left.items()}

        def bent(end, turn, turns=turns, spots=spots, joint=joint):
            """The rotor's blades (`_blades`) where its arm has them."""
            return (_blades(end, turn) + hub) @ turns[joint[end]].T + spots[joint[end]]
        for slip, built, leant in APART:
            least = leant if rolls else built
            air = min(float(np.sqrt(((a[:, None] - b[None]) ** 2).sum(-1)).min()) for t in np.radians(np.arange(0.0, 180.0, 4.0))
                      for a, b in [(bent(1.0, t), bent(-1.0, -t + math.radians(90.0 + slip)))])
            report.check('%s, slipped by %.0f degrees, the blades pass %.0f mm apart and more' % (way, slip, 1e3 * least), air > least, '%.0f mm' % (1e3 * air))


def test_the_linkage_is_one_chain_from_the_servo_to_the_blade(report):
    import numpy as np
    from coaxial.graphics import heliquad_moved as moved
    from machine.sown import uniform
    from tools.render import heliquad_head as head, heliquad_housing as housing
    rng, rows, worst = np.random.default_rng(1), moved.rows(), {}
    f, (_outs, balls) = moved._frames(), moved._bladed()
    rod = np.sqrt(((f['far'] - f['near']) ** 2).sum(0))
    for _ in range(20):
        turned, pitches = uniform(rng, -9.0, 9.0, 4), np.radians(uniform(rng, -21.0, 21.0, 4))
        chain = moved.linked(pitches, f, moved._measures())
        gaps = {'rod': np.abs(np.sqrt(((chain[-1] - chain[-2]) ** 2).sum(0)) - rod).max()}
        at = {row: (turn, spot) for row, turn, spot in zip(rows, *moved.placed(turned, pitches))}

        def gone(row, x, at=at):
            """Where the joint `row` has what is at `x` at rest."""
            return at[row][0] @ x + at[row][1]
        for k in range(4):
            fork = f['hub'][:, k] + 1e-3 * housing.LEVER[1] * f['up'][:, k]
            gaps['fork', k] = abs((gone(('lever', k), fork) - gone(('slider', k), fork)) @ f['up'][:, k])
            gaps['lever and rod', k] = np.abs(gone(('lever', k), f['far'][:, k]) - gone(('rod', k), f['far'][:, k])).max()
            gaps['horn and rod', k] = np.abs(gone(('horn', k), f['near'][:, k]) - gone(('rod', k), f['near'][:, k])).max()
            for j in range(balls.shape[2]):
                ball, ear = balls[:, k, j], balls[:, k, j] + 1e-3 * head.LINK * f['up'][:, k]
                gaps['cross and link', k, j] = np.abs(gone(('link', k, j), ball) - gone(('cross', k), ball)).max()
                gaps['grip and link', k, j] = np.abs(gone(('grip', k, j), ear) - gone(('link', k, j), ear)).max()
        worst = {name: max(float(gap), worst.get(name, 0.0)) for name, gap in gaps.items()}
    name = max(worst, key=lambda key: worst[key])
    report.check('each rod is as long as it was built and each pin in both its parts, at any pitch', worst[name] < 1e-6, '%s apart %.1e m' % (name, worst[name]))


#: How far off a far heliquad's drawing may be from that of its solids as made: dots that come or go, a share, and its colour, of 255; how few of their triangles it has.
DOTS_OFF, INK_OFF, LEFT = 0.01, 6.0, 0.5


def test_a_far_one_is_drawn_of_fewer_triangles_and_looks_the_same(report):
    """The heliquad as its page shows it, its solids as made and laid by the cells its drawing takes."""
    import numpy as np
    from coaxial.graphics import engine, fsaa, heliquad as gfx, shapes
    from machine.aircraft import heliquad
    if not gfx.meshes_current():
        report.skip('a far heliquad is drawn of fewer triangles', 'its solids are not made here')
        return
    pose = {'at': (0.0, 1.0, 0.0), 'turn': np.eye(3)}
    rotors, reach, cells = ((0.3, 0.0, None, None, None),) * len(heliquad.DRIVES), 2.0, (150, 49)
    m, cam = shapes.view(40.0, 18.0), engine.fine(engine.camera(*cells, reach, distance=gfx.SIGHT * reach))
    solids = [gfx._posed(pose, rotors, False, cell=cell) for cell in (0.0, gfx._cell_m(*cells, reach, 1.0))]      # pyright: ignore[reportPrivateUsage]
    (depth, ink), (far, paler) = (fsaa.raster_mesh(*mesh, m, cam, centre=pose['at'], reach=reach) for mesh in solids)
    many, few = (len(mesh[4]) for mesh in solids)
    on, off = depth > 0.0, float(((depth > 0.0) != (far > 0.0)).sum()) / float((depth > 0.0).sum())
    ink_off = float(np.abs(ink[on].astype(float) - paler[on].astype(float)).mean())
    report.check('a far one has fewer triangles', few < LEFT * many, '%d of %d' % (few, many))
    report.check('... and looks the same', off < DOTS_OFF and ink_off < INK_OFF, '%.1f %% of its dots, its colour by %.1f of 255' % (100.0 * off, ink_off))


ROSTER = (test_a_far_one_is_drawn_of_fewer_triangles_and_looks_the_same, test_it_stands_still_on_its_head_as_upright, test_a_rotor_turns_the_nose_by_its_lean_and_by_its_drag_alike,
          test_a_tip_on_the_floor_bears_what_a_turning_blade_does, test_the_show_is_one_line_it_can_fly, test_the_course_is_one_line_through_every_gate, test_a_sides_two_rotors_keep_step,
          test_a_broken_mesh_of_its_frame_is_never_solved, test_the_arms_give_under_their_rotors_and_the_drawing_with_them,
          test_a_front_rotors_blades_go_through_the_rear_ones, test_the_linkage_is_one_chain_from_the_servo_to_the_blade, test_a_blade_bends_as_one_marched_does,
          test_what_strikes_breaks_its_own_rotor, test_a_loop_told_its_load_ahead_keeps_its_speed, test_the_course_is_sought_by_the_slopes_its_bounds_have,
          test_a_lost_rotor_is_told_and_flown_home)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
