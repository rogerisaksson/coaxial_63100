"""A run's changes of stance as `landed.py` counts them: what bore each, a flicker, a push aloft."""
import numpy as np

#: A pass of the rows laid here, s; a floor's push and a face's, N; a tread's rise, m.
PASS_S, FLOOR_N, FACE_N, RISE_M = 0.001, 200.0, 60.0, 0.15


def _spans(n, *spans):
    """A row of `n` passes true through each of `spans` (from s, to s)."""
    t = np.arange(n) * PASS_S
    return np.any([(t >= a) & (t < b) for a, b in spans], axis=0)


def test_a_landing_is_counted_by_what_bore_it(report):
    """Two seconds of two soles laid by hand. The left lands on a floor's 200 N; lands again on a face's 60 N with no
    floor under it, its own floor a rise under its aim's; is let go 30 ms and stands again where it stood, bearing
    nothing. The right lands on the floor and is let go 50 ms later, then a face pushes it 40 ms in the air. Each is
    counted as what it is, and nothing else is."""
    from tools.sim import landed
    n = 2000
    t = np.arange(n) * PASS_S
    stance = np.stack([_spans(n, (0.0, 0.3), (0.6, 1.0), (1.3, 1.6), (1.63, 2.0)), _spans(n, (0.5, 0.55))], axis=1)
    push = np.zeros((n, 2, 2))
    push[_spans(n, (0.0, 0.3), (0.6, 1.0)), 0, 0] = FLOOR_N
    push[_spans(n, (1.3, 1.6)), 0, 1] = FACE_N
    push[_spans(n, (0.5, 0.55)), 1, 0] = FLOOR_N
    push[_spans(n, (0.9, 0.94)), 1, 1] = FACE_N
    level, aimed, place = np.zeros((n, 2)), np.zeros((n, 2)), np.zeros((n, 2, 2))
    aimed[_spans(n, (1.0, 1.3)), 0] = RISE_M
    place[:, 0, 1] = np.where(t < 0.6, 0.0, np.where(t < 1.3, 0.3, 0.6))
    got, rows = landed.counted(t, stance, push, level, aimed, place)
    want = {'landings': 4, 'floor': 2, 'face': 1, 'neither': 1, 'off level': 1, 'let and back': 1, 'touch and go': 1,
            'pushed aloft': 1}
    report.check('four landings: two on a floor, one on a face a rise off its level, one on nothing; one sole let go '
                 'and back, one landed and let, one pushed aloft', got == want, str(got))
    report.check('a row each landing no floor bore, in the order they came',
                 [row.split()[4] for row in rows] == ['face', 'neither'] and rows[0].startswith('L   1.300 s'), str(rows))
    stance[:, 0] = _spans(n, (0.0, 0.3), (0.6, 2.0))
    place[:, 0, 1] = np.where(t < 0.6, 0.0, 0.3)
    push[:, 0] = 0.0
    push[_spans(n, (0.0, 0.3), (0.6, 2.0)), 0, 0] = FLOOR_N
    aimed[:] = 0.0
    got, rows = landed.counted(t, stance, push, level, aimed, place)
    report.check('a sole that lands on a floor and stays is one landing and no row',
                 (got['landings'], got['floor'], got['face'], got['let and back'], len(rows)) == (2, 2, 0, 0, 0),
                 str(got))
