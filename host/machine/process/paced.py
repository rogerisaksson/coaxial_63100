"""A program's first beat, no quicker than the program itself moves each joint or what carries it.

    beats = paced.paced(beats, start)     # `joints._begun`'s: the beats, the first as long as the pose it begins at asks
"""
from machine.body import figure

#: Each joint's index (`figure.JOINTS`).
INDEX = {j: i for i, j in enumerate(figure.JOINTS)}


def _carried():
    """{a joint: the joints of the segments that carry its own, up to the robot's pelvis} (`figure.SEGMENTS`)."""
    above = {seg[0]: seg[1] for seg in figure.SEGMENTS}
    moved = {seg[0]: tuple(j for j, _axis, _sign in seg[2]) for seg in figure.SEGMENTS}
    out = {}
    for name, joints in moved.items():
        chain, at = (), above[name]
        while at is not None:
            chain, at = chain + moved[at], above[at]
        out.update(dict.fromkeys(joints, chain))
    return out


#: What carries each joint: its limb's joints nearer the robot's pelvis.
CARRIED = _carried()


def paced(beats, start):
    """`beats` with the first over no less time than the program's own pace asks of each joint from the pose `start`
    (deg, every joint) the robot begins it at: no joint faster than the program moves it, or what carries it (CARRIED),
    from beat to beat. Over its own time - a take's first frame its T0, 1 ms - the robot's trunk swung 734 deg/s,
    its arms 702 and the robot's ankles 784 into the take's sit on the bed's side, and threw its 0.30 m in. Held to
    each joint's own pace alone, the long side's lie waited on its elbows - 5 deg/s in its program, 7 to 37 deg off
    where its hands had landed on the bed -: its first beat 1.5 to 7.4 s from starts 1e-4 rad apart, its feet set
    down 10.7 to 16.9 s in, and 16 s in the bed bore 0.63 to 1.00 of the robot - 9 lies of 25 as the suite asks them,
    23 at its shoulders' pace."""
    name, seconds, goals = beats[0]
    held, pace = dict(goals), {}
    for _beat, s, now in beats[1:]:
        for j, v in now.items():
            pace[j] = max(pace.get(j, 0.0), abs(v - held[j]) / s) if j in held else pace.get(j, 0.0)
            held[j] = v
    limb = {j: max([pace.get(j, 0.0)] + [pace.get(k, 0.0) for k in CARRIED.get(j, ())]) for j in goals}
    need = max((abs(v - float(start[INDEX[j]])) / limb[j] for j, v in goals.items() if limb[j] > 0.0), default=0.0)
    return ((name, max(seconds, need), goals),) + tuple(beats[1:])
