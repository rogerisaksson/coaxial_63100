"""A sit that seeks its seat, for `test_kernel`.

The field at a contact's own speed, what it sought kept; a descent laid for its top's telling, held where it met.
"""
import math

#: A law pass, s; the passes a seek is run, and what the robot's rows lean while they hold it.
DT, PASSES, LEANT = 0.003, 200, 0.85
#: How far a seat's telling lets a seek go in the bound's check, m; a seat as `furniture.seen` tells it: its top, its
#: edge behind, aside, its turn, its depth and its width, m.
BAND = 0.02
SEAT = (0.47, 0.15, 0.0, 0.0, 0.44, 0.606)


def _sought(speed, lean, passes=PASSES, reach=math.inf):
    """The field after `passes` passes on a seat's contact row that waits, its rows landed and leaning `lean`."""
    import numpy as np
    from machine.law import latent, modal
    from machine.senses import field
    tab = np.zeros((1, latent.TABLE))
    tab[0, latent.CONTACT] = 1.0
    y, out, f = np.zeros(modal.SENSED), np.zeros(latent.OUT), field.laid()
    for k in range(passes):
        tab[0, latent.AT] = k * DT
        field.step(f, tab, y, lean, 0.0, k * DT, DT, out=out.copy(), speed=speed, reach=reach)
    return f, tab, y, out


def test_the_field_seeks_at_its_contacts_speed(report):
    """`field.step` told the speed a contact may be met at: its legs' reach goes down at it, no faster, and at its
    free-air seek where none is told, no further than its seat's telling allows; what it sought is kept while it
    seeks with its rows leaning on nothing, held once the seat bears the robot and they lean, let go as they lean on
    none."""
    from machine.law import impedance, modal
    from machine.senses import field
    from machine.texts import maneuver
    met = next(p.met for p in maneuver.phases('sit_chair', SEAT) if p.waits)
    slow, tab, y, out = _sought(met, 0.0)
    free = _sought(math.inf, LEANT)[0]
    bound = float(_sought(met, 0.0, reach=BAND)[0]['offset'][0]) * field.REACH_M
    span = PASSES * DT - 1.0 / field.RATE
    reach = float(slow['offset'][0]) * field.REACH_M
    y[modal.PROP] = impedance.PROP_ON
    at = PASSES * DT
    held = [float(field.step(slow, tab, y, LEANT, 0.0, at + k * DT, DT, out=out.copy(), speed=met)['offset'][0])
            for k in range(100)]
    gone = [float(field.step(slow, tab, y, 0.0, 0.0, at + (100 + k) * DT, DT, out=out.copy(), speed=met)['offset'][0])
            for k in range(100)]
    report.check('the sit\'s contact says %.2f m/s: sought %.4f m of reach in %.1f s leaning on nothing (%.4f at it), '
                 '%.4f where its telling allows %.2f, %.3f at its free-air seek; held %.3g on the seat, let go %.2g'
                 % (met, reach, PASSES * DT, met * span, bound, BAND,
                    float(free['offset'][0]) * field.MODE_ROWS['mode_axial_compression'][0], held[-1] - held[-10], gone[-1]),
                 met == 0.08 and abs(reach - met * span) < 1e-2 * met * span and abs(bound - BAND) < 1e-9
                 and abs(float(free['offset'][0]) * field.MODE_ROWS['mode_axial_compression'][0] - 0.30 * span) < 0.01
                 and abs(held[-1] - held[-10]) < 1e-3 * held[0] and gone[-1] < 1e-3 * held[0], '')


def test_a_descent_is_laid_for_its_tops_telling(report):
    """A sit's text: its descent lands where a seat as high as its top's telling allows would be met, its
    cross-fade says no height - its knees stay where the descent and its seek left them - and a stunt said lays
    its contact's speed for the field, none outside one."""
    from machine.eyes import tops, voxels
    from machine.texts import maneuver
    level = tops.level(voxels.CELL_M)
    told, raised = maneuver.phases('sit_chair', SEAT), maneuver.phases('sit_chair', SEAT + (level,))
    high = maneuver.phases('sit_chair', (SEAT[0] + level,) + SEAT[1:])
    axial = lambda ps: ps[0].targets['mode_axial_compression']
    fades = [p for ps in (told, raised) for p in ps if p.what == 'crossfade']
    g = {'suite': None, 'texts': None, 'things': ()}
    walk = maneuver.said(g, ('walk', b'', ()))
    report.check('a seat %.2f m up told within %.4f m: its descent ends at %.4f of its height\'s mode, a seat that much '
                 'higher\'s %.4f, told exactly %.4f; its cross-fade says %s; a walk said lays %s m/s'
                 % (SEAT[0], level, axial(raised), axial(high), axial(told), sorted(fades[0].targets), g['impact']),
                 abs(axial(raised) - axial(high)) < 1e-9 and axial(high) < axial(told) and len(fades) == 2
                 and all('mode_axial_compression' not in p.targets for p in fades)
                 and walk[0] == 'walk' and g['impact'] == g['level'] == g['seat'] == math.inf, '')


def test_the_robots_chest_yaw_leaks_nothing_walking(report):
    """Walking (`play_walk`), the robot's trunk's turn asked 0.3 rad about up through both the
    board's step (wbc_wrench.c) and the host's step (wbc_step.c) across single and double support:
    the robot's chest turns, the standing soles and the centre of mass move under 1e-4 of the
    chest's acceleration, and the walk finishes as solved."""
    import copy
    import numpy as np
    from machine.stack import rounds, wbc as law
    from tools.cores import step as c_step, wbc as cores
    from tools.sim import scenarios
    core = cores.shared()
    feet = [core.names.index(side + '_ankle_roll') for side in ('left', 'right')]
    c, sn = math.cos(0.15), math.sin(0.15)
    seen, stats = set(), {'n': 0, 'chest': 1e9, 'wrench': 0.0, 'step': 0.0}
    last, holder = [None], {}

    def laid(st):
        g = st['g']
        if st['fallen_at'] is None and g.get('t_law') != last[0] and g['t'] >= 1.5:
            last[0] = g['t_law']
            stats['n'] += 1
            if stats['n'] % 20 != 1:
                return
            b, ask = g['body'], copy.deepcopy(g['ask'])
            solve = holder.setdefault('solve', c_step.wrench_laid(b))
            waist = b.act[rounds.DRIVEN.index('waist')]
            qpos, qvel = b.d.qpos.copy(), b.d.qvel.copy()
            s = law.sense(b, qpos, qvel)
            R = cores.rotation(qpos[3:7])
            base = np.concatenate([R.ravel(), qpos[:3]])
            u = np.concatenate([qvel[3:6], R.T @ qvel[:3], qvel[6:b.n]])
            q = qpos[7:7 + b.n - 6].copy()
            w, x, y, z = ask['turns'][1]
            asked = copy.deepcopy(ask)
            asked['turns'] = (ask['turns'][0], np.array([c * w - sn * y, c * x + sn * z, c * y + sn * w, c * z - sn * x]))
            seen.add(sum(bool(k) for k in ask['stance']))
            was_c, now_c = core.wrench(base, q, u, ask), core.wrench(base, q, u, asked)
            core.pose(base, q)
            core.mass()
            core.bias(u)
            du_c = now_c['udot'] - was_c['udot']
            ch_c = float(np.abs(du_c[8]))
            mv_c = max([float(np.abs(core.com()[1] @ du_c).max())]
                       + [float(np.abs(core.jacobian(feet[k], b.sole) @ du_c).max())
                          for k in (0, 1) if ask['stance'][k]])
            was_s, now_s = solve(b, s, ask), solve(b, s, asked)
            du_s = now_s['qacc'] - was_s['qacc']
            du_u = np.concatenate([du_s[3:6], R.T @ du_s[:3], du_s[6:b.n]])
            ch_s = float(np.abs(du_s[waist]))
            mv_s = max([float(np.abs(core.com()[1] @ du_u).max())]
                       + [float(np.abs(s['feet'][k]['J6'] @ du_s).max())
                          for k in (0, 1) if ask['stance'][k]])
            stats['chest'] = min(stats['chest'], ch_c, ch_s)
            stats['wrench'] = max(stats['wrench'], mv_c / max(ch_c, 1e-12))
            stats['step'] = max(stats['step'], mv_s / max(ch_s, 1e-12))

    out = scenarios.ran('play_walk', laid=laid)
    report.check('walk met (%s), stances %s, chest >= %.1f rad/s^2, leak wrench %.2g and step %.2g'
                 % (out['met'], sorted(seen), stats['chest'], stats['wrench'], stats['step']),
                 out['met'] and seen == {1, 2} and stats['chest'] > 1.0
                 and stats['wrench'] < 1e-4 and stats['step'] < 1e-4, '')
