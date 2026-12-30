"""The crafts' figures watched from beside their field, and what each craft's page flies."""
import math


def test_figures_are_watched_from_beside_the_field(report):
    """Through a craft's figures a spectator beside its field watches it - their eye where they
    stand, their gaze filtered onto it, their lens framing it with the horizon below it while it
    is low - and on its course (a lap held till `lapped`) the chase; the aerobat's opening, a
    line held till `passed`, is a figure: read as the course's, the page chased its routine."""
    import numpy as np
    from coaxial.graphics import (aerobat as aero_gfx, engine, helicopter as heli_gfx,
                                  ornithopter as orni_gfx, quadcopter, scenery, shapes)
    from machine.aircraft import aerobat, aerobatics, aerokin, airfield, course, helicopter, heliquad, ornithopter, quad, sweep
    from machine.aircraft.heliquad import laps
    from terminal.views import show_aerobat, show_helicopter, show_ornithopter, show_quad
    from terminal.views.aerobat import flight as aero_flown
    from terminal.views.helicopter import flight as heli_flown
    from terminal.views.heliquad import flight as hq_flown
    from terminal.views.ornithopter import flight as orni_flown
    from terminal.views.quad import flight as quad_flown
    report.check('all five aircraft run their own warm-ups before their course, two swept past the spectator first, '
                 'each rotary craft on its own dedicated line',
                 all(page.CARD == sweep.opened(c.CARD, c.SWEEP) + lap for page, c, lap in (
                     (heli_flown, helicopter, helicopter.COURSE_CARD), (orni_flown, ornithopter, ornithopter.COURSE_CARD)))
                 and quad_flown.CARD == aerobatics.CARD + course.CARD and aero_flown.CARD == aerobat.CARD + airfield.CARD
                 and hq_flown.CARD == heliquad.CARD + heliquad.COURSE_CARD)
    chased = {name: [quad_flown.lined({'card': card, 'row': k}) for k in range(len(card))] == [
        k >= n for k in range(len(card))] for name, card, n in (
        ('quad', quad_flown.CARD, len(aerobatics.CARD)), ('heliquad', hq_flown.CARD, len(heliquad.CARD)),
        ('helicopter', heli_flown.CARD, len(helicopter.CARD) + 1 + len(helicopter.SWEEP.then)),
        ('ornithopter', orni_flown.CARD, len(ornithopter.CARD) + 1), ('aerobat', aero_flown.CARD, len(aerobat.CARD)))}
    report.check('each page chases its course alone, the aerobat its laps and not its opening',
                 all(chased.values()), '%s' % chased)
    from machine.aircraft import grounds
    q_line = scenery.asked(grounds, quad_flown.ways(quad_flown.CARD))[0]
    h_line = scenery.asked(grounds, quad_flown.ways(heli_flown.CARD))[0]
    o_line = scenery.asked(grounds, quad_flown.ways(orni_flown.CARD))[0]
    hq_line = scenery.asked(grounds, quad_flown.ways(hq_flown.CARD))[0]
    report.check('each page draws the distinct line its lap\'s giver flies',
                 quad_flown.ways(quad_flown.CARD) is True
                 and quad_flown.ways(heli_flown.CARD) == course.HELI_WAYS
                 and quad_flown.ways(orni_flown.CARD) == course.ORNI_WAYS
                 and np.array_equal(h_line, scenery.asked(grounds, course.HELI_WAYS)[0])
                 and np.array_equal(o_line, scenery.asked(grounds, course.ORNI_WAYS)[0])
                 and quad_flown.ways(hq_flown.CARD) == laps.line.ways and not np.array_equal(q_line, hq_line)
                 and not np.array_equal(h_line, q_line)
                 and not np.array_equal(o_line, q_line)
                 and not np.array_equal(h_line, o_line))
    law, base = aerokin.fresh(), {'at': (0.0, 0.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'v': 0.0}
    eye = (show_quad.SPOT[0], show_quad.SPOT_Y, show_quad.SPOT[1])
    for mod, gfx, build in ((show_quad, quadcopter, quadcopter.mesh), (show_helicopter, heli_gfx, heli_gfx.heli_mesh),
                            (show_ornithopter, orni_gfx, orni_gfx.orni_mesh), (show_aerobat, aero_gfx, aero_gfx.aero_mesh)):
        cam = engine.camera(400, 100, 1.0, distance=gfx.SIGHT)
        half_tan, seen = cam['height'] / cam['scale'], []
        for at in ((0.0, 0.0, 0.0), (0.0, 1.5, 0.0), (40.0, 3.0, -30.0), (0.0, 30.0, 0.0)):
            camera = {'reach': 1.0, 'yaw': 0.0, 'pitch': 0.0, 'zoom': 1.0}
            for _ in range(200):
                reach, centre = mod.look(camera, law, quad.STUNTS['high'], dict(base, at=at), False, 0.02)
            yaw, up = math.radians(camera['yaw']), -math.radians(camera['pitch'])
            axis = np.array([-math.cos(up) * math.sin(yaw), math.sin(up), -math.cos(up) * math.cos(yaw)])
            stood = np.asarray(centre) - axis * gfx.SIGHT * reach
            to = np.asarray(at) - stood
            half = math.atan(half_tan / camera['lens'])
            off = math.acos(max(-1.0, min(1.0, float(axis @ to) / np.linalg.norm(to))))
            share = math.atan2(show_quad.drawn_radius(build), np.linalg.norm(to)) / half
            fine = engine.fine(engine.camera(68, 38, reach, distance=gfx.SIGHT * reach, zoom=camera['lens']))
            rows = np.nonzero(scenery.ground(shapes.view(camera['yaw'], camera['pitch']), fine, centre).any(axis=1))[0]
            low = at[1] < 5.0
            seen.append(bool(np.allclose(stood, eye, atol=1e-6) and off < half
                             and share >= 0.99 * show_quad.FILL_MIN and (not low or len(rows) > 0)))
        camera = {'reach': 1.0, 'yaw': 0.0, 'pitch': 0.0, 'zoom': 1.0}
        mod.look(camera, law, quad.STUNTS['high'], dict(base, at=(0.0, 5.0, 0.0)), False, 0.02)
        before = camera['yaw']
        mod.look(camera, law, quad.STUNTS['high'], dict(base, at=(10.0, 5.0, 0.0)), False, 0.02)
        jumped = abs(camera['yaw'] - before)
        for _ in range(150):
            mod.look(camera, law, quad.STUNTS['high'], dict(base, at=(10.0, 5.0, 0.0)), False, 0.02)
        settled = abs(camera['yaw'] - before)
        chase = {'reach': 1.0, 'yaw': 0.0, 'pitch': 0.0, 'zoom': 1.0, 'lens': 2.0}
        for _ in range(100):
            mod.look(chase, {'heading': (1.0, 0.0)}, aerobatics.HOVER, dict(base, at=(0.0, 1.5, 0.0)),
                     True, 0.1)
        report.check('%s watched from beside its field: the eye where it stands, the craft framed '
                     'with the horizon below it while low, its gaze filtered; chased on its course'
                     % mod.TITLE,
                     all(seen) and jumped < 0.3 * settled and chase['lens'] == 1.0
                     and abs((chase['yaw'] - 180.0 + 180.0) % 360.0 - 180.0) < 1.0,
                     '%s, the gaze %.1f of %.1f deg on a step, chased lens %.1f yaw %.1f' % (
                         seen, jumped, settled, chase['lens'], chase['yaw']))
