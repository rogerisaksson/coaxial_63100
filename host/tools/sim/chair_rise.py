#!/usr/bin/env python3
"""The robot's chair rise on test_errands' own path, its mechanics a row a law pass.

    python tools/sim/chair_rise.py --rows 11.4 17.0        # the rise's mechanics, a row every offered.ROW_S

test_errands' F sit and rise (`test_a_stop_settles_and_f_is_heard`): walked 2 s, stopped 4 s, a chair laid behind the
robot, sit_chair for 5 s, rise_chair for 6 s - stepped as the test steps it, each law pass read by `offered.rows`
(pelvis height, trunk pitch, the centre of mass and the toes ahead of the feet's middle, the weight's shares on the
soles, seat and hands, the capture point against the standing soles' heel and toe, the waits that hold). Read only.
"""
import argparse
import math
import os
import sys

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [HOST, os.path.join(HOST, 'tests')]


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--rows', nargs=2, type=float, default=(11.4, 17.0), help='the window read, from..to s')
    args = p.parse_args(argv)
    import test_errands as errands
    from machine.law import modal
    from machine.moves import leap
    from machine.process import worker
    from machine.world import floor
    from tools.sim import offered
    each = offered.rows(*args.rows)
    s = worker.session()

    def run(seconds):
        for _ in range(int(round(seconds / worker.DT))):
            worker.stepped(s)
            each(s)
    worker.apply(s, {'scenario': 'flat'})
    run(0.5)
    worker.apply(s, {'twist': errands.WALK})
    run(2.0)
    worker.apply(s, {'twist': errands.STOP})
    run(4.0)
    x, _, z = s['g']['y'][modal.SOLE].reshape(2, 3).mean(axis=0)
    floor.mocap(s['g']['world'], 'chair', (float(x), 0.0, float(z) - leap.MIDDLE + floor.behind('sit_chair', floor.CHAIR_SEAT[2])),
                math.pi)
    errands._forwarded(s)
    worker.apply(s, {'say': 'sit_chair'})
    run(5.0)
    worker.apply(s, {'say': 'rise_chair'})
    run(6.0)
    print('fell %s epoch %d' % (s['fallen_at'], s['epoch']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
