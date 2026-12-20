"""The quad's turn: its heading's rate inside the yaw's reach, and the rate keeping its nose on it.

    rate, change = turns.slewed(law, asked, free, lined, course, reach, dt)
    about = turns.nose_rate(rate + change / damping, frame_turn, spin, level, least)

A heading turned faster than the yaw turns the frame leaves the nose behind, and the nose then runs past where
the heading stops: flown free the heading's rate comes to the one asked inside the yaw's reach, on a straight
free cruise no faster than the pull along the floor turns the course, and that rate's change is what the yaw's
loop is fed on. A frame leant aside turns its nose's heading with every turn about its wing: the rate asked
about its rotors' axis is the one that leaves the heading its own.
"""


def slewed(law, asked, free, lined, course, reach, dt):
    """(the heading's rate, rad/s, its change inside `reach`, rad/s^2): `free` (1) come to `asked` inside
    `reach`, `lined` (1) no faster than `course`, rad/s; with a home (`free` 0) the rate asked itself. The
    law's own rate (`law['turn']`) turned on."""
    asked += lined * (max(-course, min(course, asked)) - asked)
    was = law['turn']
    law['turn'] = rate = free * (was + max(-reach * dt, min(reach * dt, asked - was))) + (1.0 - free) * asked
    return rate, max(-reach, min(reach, (rate - was) / max(dt, 1e-9)))


def nose_rate(ask, turn, spin, level, least):
    """The rate about the rotors' axis, rad/s, for the nose's heading to turn `ask` rad/s, the frame's axes in
    the world `turn` by rows and its rates about them `spin`: `level` (1) the heading's own turn less what the
    frame's turn about its wing gives the nose - the wing off level -, over the axis's stand, `least` of it
    at the least; else the heading's turn along the axis."""
    wing, axis, nose = turn[1][0], turn[1][1], turn[1][2]
    return (level * (ask * (1.0 - nose * nose) - float(spin[0]) * wing) / max(axis, least)
            + (1.0 - level) * ask * axis)
