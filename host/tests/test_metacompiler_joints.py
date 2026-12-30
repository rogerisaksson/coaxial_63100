#!/usr/bin/env python3
"""The static solver held to a joint's fit: its bushes sized from its loads, a bought unit's drums.

`machine.solver.bushes`: a flange caught between two faces, its sleeve, its keeper and its ties, the cap's rim,
and the layer of elastomer under each face. `machine.solver.drivetrain.nosed`: a unit with a still nose laid as
it is bought - its body, then its joint's hub. `machine.body.looped`: a joint's loop, its stiffness and damping of
what it turns. The solver's physics else: test_metacompiler_solver."""
import json
import math
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from structure_kit import HOST, Report


def test_a_links_bushes_are_sized_from_its_loads(r):
    """`machine.solver.bushes`: a flange caught between two faces bears a load along on one whole face and a tilt
    as a couple of pressure rising to their edge - the faces' own moment gives the tilt back -; the faces widen
    till their edge bears no more than it may; a sleeve is as long as its pressure asks, no shorter than the
    least; a tilt drags 4 / pi of itself whatever the faces' radius; the keeper holds the half that lifts it."""
    from machine.solver import bushes
    inner, outer = 0.039, 0.045
    area, second = math.pi * (outer ** 2 - inner ** 2), math.pi / 4.0 * (outer ** 4 - inner ** 4)
    r.check("a load along bears on a whole face, a tilt rises to the faces' edge",
            abs(bushes.edge(2000.0, 0.0, inner, outer) - 2000.0 / area) < 1e-6
            and abs(bushes.edge(0.0, 300.0, inner, outer) * second / outer - 300.0) < 1e-9)
    wide = bushes.flange(2000.0, 600.0, inner, 20e6, 0.006, 0.0005)
    r.check('the faces widen till their edge bears what it may, no narrower than the least',
            bushes.edge(2000.0, 600.0, inner, wide) <= 20e6 < bushes.edge(2000.0, 600.0, inner, wide - 0.0005)
            and abs(bushes.flange(10.0, 1.0, inner, 20e6, 0.006, 0.0005) - (inner + 0.006)) < 1e-12, wide)
    r.check('a sleeve as long as its pressure asks, no shorter than the least',
            bushes.width(100.0, 0.068, 30e6, 0.006) == 0.006
            and abs(bushes.width(40800.0, 0.068, 30e6, 0.006) - 0.02) < 1e-12)
    r.check('a tilt drags 4 / pi of itself, a load across at the journal, one along at the mean of the faces',
            abs(bushes.drag(0.1, 100.0, 0.0, 0.0, 0.034, 0.042) - 40.0 / math.pi) < 1e-12
            and abs(bushes.drag(0.1, 0.0, 1000.0, 500.0, 0.034, 0.042) - 5.5) < 1e-12
            and inner < bushes.mean(inner, outer) < outer)
    lift = 8.0 * 300.0 * (outer ** 3 - inner ** 3) / (3.0 * math.pi * (outer ** 4 - inner ** 4))
    r.check('the keeper holds the load along and the half of the couple that lifts it',
            abs(bushes.pull(500.0, 300.0, inner, outer) - 500.0 - lift) < 1e-9 and lift > 300.0 / (2.0 * outer))
    thick = bushes.keeper(18e6, 0.006, 0.006, 50e6, 0.004, 0.0005)
    r.check('a keeper is bent to its allowable at its ties, which are as many as its pull asks',
            6.0 * 18e6 * 0.006 * 0.006 <= 50e6 * thick * thick
            and 6.0 * 18e6 * 0.006 * 0.006 > 50e6 * (thick - 0.0005) * (thick - 0.0005)
            and bushes.ties(10600.0, 2850.0, 6) == 6 and bushes.ties(20000.0, 2850.0, 6) == 8, thick)
    strain, gives = bushes.give(21.6e6, 48e6, 0.006, 0.0015)
    r.check('a thin layer of elastomer is stiffer than its stuff by 1 + 2 f f, and gives its strain of its thickness',
            abs(bushes.stiff(48e6, 0.006, 0.0015) - 9.0 * 48e6) < 1e-3 and abs(strain - 0.05) < 1e-12
            and abs(gives - 0.05 * 0.0015) < 1e-15, (strain, gives))
    spot = (150.0, 8, 0.042, 0.0045, 48e6)
    hung = bushes.mounted(*spot, 0.10, 0.004, pad=0.0015, least=0.003, step=0.0005)
    r.check('a unit hangs in a wall as thick as its bushes strain no more than they bear, nor wind more than told',
            bushes.wound(*spot, 0.0015, hung) <= min(0.004, 0.10 * 0.0015 / 0.042) < bushes.wound(*spot, 0.0015, hung - 0.0005)
            and bushes.mounted(*spot, 0.10, 0.002, pad=0.0015, least=0.003, step=0.0005) > hung
            and bushes.mounted(1.0, 8, 0.042, 0.0045, 48e6, 0.10, 0.004, pad=0.0015, least=0.003, step=0.0005) == 0.003, hung)
    wall = bushes.rim(600.0, 0.036, 25e6, 0.003, 0.0005)
    r.check("a cap's rim carries the tilt as a thin ring bent to its allowable, no thinner than the least",
            600.0 <= 25e6 * math.pi * (0.036 + 0.5 * wall) * (0.036 + 0.5 * wall) * wall
            and bushes.rim(60.0, 0.036, 25e6, 0.003, 0.0005) == 0.003 and wall > 0.003, wall)


def test_a_bought_unit_is_laid_as_it_is_bought(r):
    """`drivetrain.nosed`: a unit with a still nose is its body, the nose off its length, then its joint's hub - the
    cap over the collar round the nose, as long as the fit that catches its flange or as the nose with its disc."""
    from machine.solver import drivetrain
    fit = (0.0005, 0.003, 0.0015, 0.0005, 0.002, 0.006, 0.005)
    body, hub = drivetrain.nosed(0.096, 0.0515, (0.060, 0.0155), 0.003, fit)
    r.check('a body as wide as the unit, the nose off its length; a hub the walls round the nose wide, its catch long',
            body == (0.048, 0.0515 - 0.0155) and abs(hub[0] - 0.0405) < 1e-12 and abs(hub[1] - 0.0235) < 1e-12,
            (body, hub))
    long = drivetrain.nosed(0.096, 0.0515, (0.060, 0.030), 0.003, fit)[1]
    r.check('a nose longer than the catch: the hub as long as the nose with its disc', abs(long[1] - 0.035) < 1e-12, long)
    thick = drivetrain.nosed(0.096, 0.0515, (0.060, 0.0155), 0.0045, fit)[1]
    r.check('a thicker front wall makes the catch, and the hub, that much longer', abs(thick[1] - 0.025) < 1e-12, thick)
    dense = (1060.0, 1300.0, 1210.0, 7850.0, 2810.0)
    kg = drivetrain.fitted((0.060, 0.0155), hub, fit, 0.0045, dense)
    disc = 0.25 * math.pi * 0.060 * 0.060 * 0.005 * 2810.0
    r.check("a joint's fit weighs its disc and more: its cap, keeper, bush, shims and elastomer with it",
            disc < kg < 4.0 * disc and drivetrain.fitted((0.060, 0.0155), thick, fit, 0.0045, dense) > kg, (kg, disc))


def test_a_joints_loop_is_solved_of_what_it_turns(r):
    """`compile.servos` is solved by `looped` from `carried.table` and `control.toml` via
    `machine.solver.loops`, matching `tools/cores/designed.py`."""
    from machine.body import carried, compile as body, drives, looped, mechatronics
    from tools.cores import designed
    seen, st, ctl = carried.table(body.G_M_S2), body.subtrees(), mechatronics.control()
    bears = sorted(kind for kind, rows in seen.items() if any(held for _swing, held, _tip in rows))
    carries = [seen[kind][0][1] for kind in ('hip', 'knee', 'ankle')]
    r.check("the joints that carry the robot are its legs': standing, the further down, the more of it a joint carries",
            bears == ['ankle', 'ankle_roll', 'hip', 'hip_roll', 'hip_yaw', 'knee'] and carries == sorted(carries)
            and all(len(rows) == len(carried.postures()) and all(row[0] > 0.0 for row in rows) for rows in seen.values()),
            bears)
    tip = seen['ankle'][0][2] / (st['weight'] * st['h0'])
    r.check("gravity tips the robot over its ankle with nearly its weight times its centre's height", 0.8 < tip < 1.0, tip)
    zeta, fall = float(ctl['damping_ratio']), float(ctl['fall_factor']) * st['omega']
    swung = float(ctl['cascade_factor']) * fall
    taken = math.radians(float(ctl['delay_phase_deg'])) * drives.BUS_HZ / looped.DEAD_PERIODS
    solved, gains, today = looped.table(st), looped.gains(st), body.servos()
    off, soft, held = [], [], []
    for kind, (rotor, limb, most, loop, needs, ceilings) in solved.items():
        kp, kd = gains[kind]
        off += [kind] * (kind in seen and today[kind][1:3] != (kp, kd))
        on = limb if loop.need == 'swing' else most
        if (kp != float(round(min(loop.kp, ceilings[loop.ceiling])))
                or abs(kd - min(2.0 * zeta * math.sqrt(kp * math.sqrt(rotor * on)), rotor * taken)) > 0.05):
            off.append(kind)
        if not math.isclose(math.sqrt(needs['swing'] / limb), swung, rel_tol=1e-12) or not rotor < limb <= most:
            soft.append(kind)
        if loop.need == 'stance' and (kind not in bears or needs['stance'] <= max(row[2] for row in seen[kind])):
            held.append(kind)
    r.check("every driven joint's servo is its loop's: its stiffness under its least ceiling, its damping the target's "
            "on the mean of its rotor and what set its stiffness, no more than its rotor takes",
            set(seen) <= set(solved) and not off, off)
    r.check("every limb's loop is asked the cascade's factor over the stance loop's, itself the fall's by its factor",
            not soft and math.isclose(fall, float(ctl['fall_factor']) * math.sqrt(body.G_M_S2 / st['h0'])), soft)
    r.check('a loop set by its stance is a leg\'s, and asks more than gravity alone tips it with', not held, held)
    unmet = sorted(kind for kind, row in solved.items() if not row[3].feasible)
    if mechatronics.ROBOT != mechatronics.BASE:
        probe = subprocess.run([sys.executable, '-X', 'utf8', '-c',
                                'import json; from machine.body import compile, looped; '
                                'print(json.dumps(sorted(k for k, r in looped.table(compile.subtrees()).items() '
                                'if not r[3].feasible)))'],
                               env=dict(os.environ, COAXIAL_ROBOT=mechatronics.BASE, PYTHONPATH=HOST),
                               cwd=HOST, capture_output=True, text=True, check=True)
        stock_unmet = json.loads(probe.stdout.strip().splitlines()[-1])
    else:
        stock_unmet = unmet
    met = {kind: round(min(solved[kind][5].values()) / max(solved[kind][4].values()), 3) for kind in unmet}
    r.check("the robot's own build can be what its loops ask: no need lies over a ceiling but its ankles' roll's, and its "
            "ankles' pitch's by a twentieth at most",
            not stock_unmet and set(met) <= {'ankle_roll', 'ankle'} and met.get('ankle', 1.0) >= 0.95, (stock_unmet, met))
    laid = designed.rows()
    own = {loop: (kp, kd, solved_kp, solved_kd) for machine, loop, kp, kd, solved_kp, solved_kd, *_ in laid
           if machine == mechatronics.ROBOT}
    crafts = sorted({machine for machine, *_ in laid} - {mechatronics.ROBOT})
    r.check('the comparison lays a row a loop: %d of the robot\'s, its servo table the solved, and %d crafts\' axes'
            % (len(own), len(laid) - len(own)),
            set(own) == set(solved) and len(crafts) >= 4 and all(len(row) == len(designed.COLUMNS) for row in laid)
            and all(own[kind] == (today[kind][1], today[kind][2]) + gains[kind] for kind in own), crafts)


ROSTER = (test_a_links_bushes_are_sized_from_its_loads, test_a_bought_unit_is_laid_as_it_is_bought,
          test_a_joints_loop_is_solved_of_what_it_turns)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
