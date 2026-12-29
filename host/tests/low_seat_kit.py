"""The sit on the low chair and on the high one, from every distance its dock lands it at."""
import math

#: How far off its dock's point the robot's soles stand, toward the seat and away, m: a tread lands within 3 cm of it.
OFF_M = (-0.04, 0.0, 0.03, 0.05)
#: How far in from the seat's front edge the robot's pelvis sits at the least, m (`test_errands`' own), and s till it does.
IN_M, SITS_S = 0.05, 4.5
#: The same before the high chair, its fists set down beside the robot on the seat: how long their seek takes, s, and the
#: longest a sit is waited for.
HIGH_OFF_M, FOUND_S, SEATED_S = (-0.02, -0.01, 0.0, 0.02), 0.42, 9.0


def _told_to_sit(off, at, top, faces):
    """(the robot's session, how far along `faces`, a unit way (x, z), the front edge lies of the seat `top` m up at `at`): the robot
    stood still `off` m beyond its dock's point before it, its back to it, and told to sit."""
    from machine.law import poise
    from machine.process import gaits, sprung, worker
    from machine.texts import maneuver
    from machine.way import dock, errand
    from machine.world import room
    s = worker.session()
    g, (fx, fz) = s['g'], faces
    edge = at[0] * fx + at[1] * fz + room.SEAT[2]
    where = told = edge + poise.HALF_M + dock.standoff('sit_chair', top) + off
    for _ in range(2):                  # its soles where they are told, not its pelvis: stood once, their miss made up
        sprung.relaid(g, (where * fx + at[0] * fz * fz, where * fz + at[1] * fx * fx), math.atan2(fx, fz))
        for _pass in range(round(0.5 / worker.DT)):
            worker.stepped(s)
        soles = errand.soles_mid(g, *(float(g['world'].data.qpos[k]) for k in (0, 2)))
        where += told - (soles[0] * fx + soles[1] * fz)
    by = {entry[0]: entry for entry in s['gym']}
    gaits.heard_say(g, s['gym'], maneuver.said(g, by['sit_chair'], at))
    return s, edge


def _sat(off):
    """(how far in from the low chair's front edge the robot's pelvis is SITS_S on, m, whether it stands unfallen) of a sit
    told the robot stood still `off` m beyond its dock's point, its back to the chair."""
    from machine.process import worker
    from machine.world import physics, room
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (1.0, 0.0)
    try:
        s, edge = _told_to_sit(off, room.CHAIR_LOW_AT, room.CHAIR_LOW_H, (1.0, 0.0))
        for _ in range(round(SITS_S / worker.DT)):
            worker.stepped(s)
    finally:
        physics.ROOM, physics.SIGHT = prev
    return edge - float(s['g']['world'].data.qpos[0]), s['fallen_at'] is None


def _found_in(off):
    """How long the robot's fists seek the high chair's seat till they bear and it is seated, s, sat down from `off` m beyond its dock's
    point; what it does at SEATED_S where it is not."""
    from machine.process import sprung, worker
    from machine.world import physics, room
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (1.0, 0.0)
    try:
        s, _edge = _told_to_sit(off, room.CHAIR_AT, room.SEAT_H, (0.0, -1.0))
        g, sought = s['g'], None
        until = g['t'] + SEATED_S
        while g['t'] < until and sprung.doing(g) != 'seated':
            worker.stepped(s)
            g = s['g']
            sought = g['t'] if sought is None and sprung.doing(g) == 'seated_carpal_seek' else sought
    finally:
        physics.ROOM, physics.SIGHT = prev
    return round(g['t'] - sought, 3) if sought is not None and sprung.doing(g) == 'seated' else sprung.doing(g)


def test_a_low_seat_is_sat_on_from_wherever_its_dock_lands(report):
    """Stood up to 4 cm nearer its low chair than its dock has it, or 5 cm further, the robot sits in on it: docked 5 cm
    nearer, it stood at the very place where the sit gives way - risen off the seat again it slid out to its edge, 2 of 24
    errands."""
    seen = {off: _sat(off) for off in OFF_M}
    report.check('a low seat is sat on %.0f cm in or more from each place about its dock' % (100.0 * IN_M),
                 all(deep >= IN_M and up for deep, up in seen.values()),
                 ', '.join('%+.3f: %.3f m in%s' % (off, deep, '' if up else ', FELL') for off, (deep, up) in seen.items()))


def test_a_high_seat_is_found_by_the_fists(report):
    """Sat down on the high chair from about its dock's point, the robot's fists go down till the seat bears them, and it is seated as
    they do. A centimetre nearer, its legs hold its hips a centimetre up: set down to where the seat was reckoned the fists ended over
    it, the robot waited for them to bear, longer the nearer, and in 2 of 36 errands for good."""
    seen = {off: _found_in(off) for off in HIGH_OFF_M}
    report.check('its fists bear within %g s of their seek from each place' % FOUND_S,
                 all(isinstance(took, float) and took <= FOUND_S for took in seen.values()), seen)
