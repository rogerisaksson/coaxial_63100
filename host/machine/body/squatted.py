"""The robot's deep squat: its static equilibrium, its centre of mass over the soles' middle."""
import functools
import math

from machine.body import figure, legged, mechatronics


def squat(arm=(35.0, 70.0, 10.0, 30.0)):
    """Static-equilibrium deep squat pose, deg, with the robot's centre of mass (`com`: as built or a
    woman's) balanced over the sole's midpoint."""
    out = {name: 0.0 for name in figure.JOINTS}
    pelvis_rad = math.atan2(figure.BALL + figure.HEEL, figure.THIGH)
    out.update(spine=round(math.degrees(0.25 * math.pi)),
               neck=round(math.degrees(pelvis_rad) + figure.STAND_KNEE))
    for side in ('left', 'right'):
        for k, v in zip(('shoulder', 'elbow', 'wrist', 'gripper'), arm):
            out[side + '_' + k] = float(v)
    turn = figure.rx(pelvis_rad)
    yp = figure.ANKLE_H + figure.HIP_DROP + (figure.THIGH + figure.SHANK) * math.sin(pelvis_rad)
    xa, zp = figure.HIP_HALF - 3.0 * figure.PAD_M, -figure.HEEL
    for _ in range(6):
        for side, sgn in (('left', 1.0), ('right', -1.0)):
            angles = legged.leg(sgn, (0.0, yp, zp), turn, (sgn * xa, figure.ANKLE_H, 0.0), figure.IDENT)
            for k, a in zip(figure.LEG, angles):
                out[side + k] = round(math.degrees(a), 3)
        zp += 0.5 * (figure.BALL - figure.HEEL) - figure.com(out, (0.0, yp, zp), turn)[2]
    return out


@functools.cache
def _squatted():
    fig = mechatronics.robot()['figure']
    return {joint: float(deg) for joint, deg in fig['squat'].items()} if 'squat' in fig else squat()


def __getattr__(name):
    """SQUAT, the robot's deep squat, deg (`squat`, laid at its first asking: on the robot as built, the
    build the figure's own): what of it touches in it is kept apart as what touches standing
    (`machine.body.mjcf`)."""
    if name == 'SQUAT':
        return _squatted()
    raise AttributeError(name)
