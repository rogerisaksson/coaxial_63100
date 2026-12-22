"""`test_wear`'s drives' torque an amp read of itself, their boards told their share (`trimmed`)."""
import multiprocessing
from concurrent.futures import ProcessPoolExecutor

#: The legs' drives' shares of their torque an amp: a loss and a gain past the service's band of 0.15 of itself, a
#: loss and a gain within it.
PAST, INSIDE = (0.8, 1.2), (0.9, 1.1)
#: How near a named drive's board is told its share's inverse, and how near a share is read, of itself: a hip read
#: 0.79979, 0.89958, 1.09978 and 1.19961 of 0.80, 0.90, 1.10 and 1.20, and 0.99957 as built; read as what a drive is
#: asked over what it gives, each stood 0.009 off or more. The walk's speed, m/s, and its length, s.
TOLD, READ, WALK_M_S, TRIMMED_S = 0.03, 0.003, 0.69, 30.0


def test_a_drive_named_is_told_its_share(report):
    """The robot walking as built and on legs whose drives give a share of their torque an amp
    (`tools.sim.trimmed`): as built every board is told all of what is asked. A loss and a gain past the service's
    band (PAST) are named, each read of itself within READ, the hips' boards told what makes their torque the law's
    again within TOLD, a hip's roll, read on its sole alone (`stance`), its share too. A loss and a gain within the
    band (INSIDE) are read as near and no board is told anything."""
    from tools.dev import background
    from tools.sim import trimmed
    shares = PAST + INSIDE
    jobs = [('as built', WALK_M_S, TRIMMED_S)] + [('legs %s' % k, WALK_M_S, TRIMMED_S) for k in shares]
    wide = background.workers(trimmed.SIM_GB, asked=len(jobs), most=len(jobs))
    with ProcessPoolExecutor(wide, mp_context=multiprocessing.get_context('spawn')) as pool:
        built, *worn = pool.map(trimmed._one, jobs)
    report.check('as built every board is told all of what is asked, a hip read %.4f of itself' % built['read'],
                 built['fell'] is None and built['most'] == 0.0 and abs(built['read'] - 1.0) < READ, '%s' % built)
    for k, row in zip(shares, worn):
        read = row['fell'] is None and abs(row['read'] - k) < READ
        if k in PAST:
            report.check('legs x%s, past the band: stood, a hip read %.4f of itself and told %.3f of what is asked'
                         % (k, row['read'], row['trim']),
                         read and abs(row['trim'] - 1.0 / k) < TOLD and 'left_hip_roll' not in row['off']
                         and 'right_hip_roll' not in row['off'], '%s' % row)
        else:
            report.check('legs x%s, within the band: stood, a hip read %.4f of itself and no board told anything'
                         % (k, row['read']), read and row['trim'] == 1.0 and row['most'] == 0.0, '%s' % row)
