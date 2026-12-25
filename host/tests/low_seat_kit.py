"""The sit on a seat no higher than the robot's knees, from every distance its dock lands it at."""
import math

#: How far off its dock's point the robot's soles stand, toward the seat and away, m: a tread lands within 3 cm of it.
OFF_M = (-0.04, 0.0, 0.03, 0.05)
#: How far in from the seat's front edge the robot's pelvis sits at the least, m (`test_errands`' own), and s till it does.
IN_M, SITS_S = 0.05, 4.5


def _sat(off):
    """(how far in from the low chair's front edge the robot's pelvis is SITS_S on, m, whether it stands unfallen) of a sit
    told the robot stood still `off` m beyond its dock's point, its back to the chair."""
    from machine.law import poise
    from machine.process import gaits, sprung, worker
    from machine.texts import maneuver
    from machine.way import dock, errand
    from machine.world import physics, room
    prev, (physics.ROOM, physics.SIGHT) = (physics.ROOM, physics.SIGHT), (1.0, 0.0)
    try:
        s = worker.session()
        g, (x, z) = s['g'], room.CHAIR_LOW_AT
        edge = x + room.SEAT[2]
        at = told = edge + poise.HALF_M + dock.standoff('sit_chair', room.CHAIR_LOW_H) + off
        for _ in range(2):                  # its soles where they are told, not its pelvis: stood once, their miss made up
            sprung.relaid(g, (at, z), 0.5 * math.pi)
            for _pass in range(round(0.5 / worker.DT)):
                worker.stepped(s)
            at += told - errand.soles_mid(g, *(float(g['world'].data.qpos[k]) for k in (0, 2)))[0]
        by = {entry[0]: entry for entry in s['gym']}
        gaits.heard_say(g, s['gym'], maneuver.said(g, by['sit_chair'], room.CHAIR_LOW_AT))
        for _ in range(round(SITS_S / worker.DT)):
            worker.stepped(s)
    finally:
        physics.ROOM, physics.SIGHT = prev
    return edge - float(s['g']['world'].data.qpos[0]), s['fallen_at'] is None


def test_a_low_seat_is_sat_on_from_wherever_its_dock_lands(report):
    """Stood up to 4 cm nearer its low chair than its dock has it, or 5 cm further, the robot sits in on it: docked 5 cm
    nearer, it stood at the very place where the sit gives way - risen off the seat again it slid out to its edge, 2 of 24
    errands."""
    seen = {off: _sat(off) for off in OFF_M}
    report.check('a low seat is sat on %.0f cm in or more from each place about its dock' % (100.0 * IN_M),
                 all(deep >= IN_M and up for deep, up in seen.values()),
                 ', '.join('%+.3f: %.3f m in%s' % (off, deep, '' if up else ', FELL') for off, (deep, up) in seen.items()))
