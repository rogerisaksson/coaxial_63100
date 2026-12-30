"""The helicopter's, the ornithopter's and the aerobat's boards and views (test_helicopter)."""
from rich.console import Console
from machine.aircraft import aerobat, aerobatics, aerokin, helicopter, ornithopter, quad
from views_kit import ansi_plain

#: What a flight's boards' stages are leased, s, and how long it is flown on that: ten leases.
LEASED_S, HOSTED_S = 0.1, 1.0
#: A flight's seconds and its boards' own are one within this, s: a sum's rounding.
ONE_S = 1e-9


def _hosted(craft, flown, boards):
    """(the looks a stage of the `craft`'s `boards` was found dropped at, how far its boards' seconds went from its flight's, s)
    in HOSTED_S of its card on stages leased LEASED_S, each looked at a step."""
    from coaxial import Coaxial63100
    from coaxial.comm.hostclock import clock_of
    from machine.rig.modes import SIMULATED
    from terminal.views.quad.flight import STEP_S
    rotors = [flown.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in range(boards)]
    rigs = [rotor['rig'] for rotor in rotors]
    try:
        sky, route, law, flight = craft.Sky(), aerobatics.routine(flown.CARD), aerokin.fresh(), flown.fresh()
        for rig in rigs:
            rig.gates.lease(LEASED_S)
        began, clock, dropped = [clock_of(rig.board).at for rig in rigs], 0.0, 0
        while clock < HOSTED_S:
            for clock, _frame in flown.passed(rotors, sky, route, law, flight, clock, STEP_S):
                dropped += sum(not rig.gates.state()['pwm_enabled'] for rig in rigs)
        return dropped, max(abs(clock_of(rig.board).at - at - clock) for rig, at in zip(rigs, began))
    finally:
        for rig in rigs:
            rig.board.drive.off()
            rig.gates.off()
            rig.close()


def test_a_flight_hosts_its_boards(report):
    """Each craft's boards told their flight's own seconds, their stages' lease renewed a step (`drives.hosted`): ten leases
    on, no stage has dropped. A pass lays its asks in the loop itself, no write a board hears: the lease ran out 5 s of the
    wall after the arming, and the ornithopter's 50 A drives had their heat told none, its flight another at every pace."""
    from terminal.views.aerobat import flight as aflown
    from terminal.views.helicopter import flight as hflown
    from terminal.views.ornithopter import flight as oflown
    from terminal.views.quad import flight as qflown
    of = {craft.__name__.rpartition('.')[2]: _hosted(craft, flown, boards) for craft, flown, boards in (
        (quad, qflown, len(quad.ROTOR_AT)), (helicopter, hflown, len(hflown.ROTORS)),
        (ornithopter, oflown, len(oflown.ROTORS)), (aerobat, aflown, len(aflown.ROTORS)))}
    report.check("each craft's stages stand ten leases into its flight, its boards' seconds the flight's own",
                 all(dropped == 0 and off_s < ONE_S for dropped, off_s in of.values()), of)


def test_helicopter_boards_and_view(report):
    """Two boards fly the three; four renderers and HUDs fit at 150x44."""
    from coaxial import Coaxial63100
    from coaxial.graphics import (aerobat as aero_gfx, engine, helicopter as heli_gfx, shapes,
                                  ornithopter as orni_gfx, quadcopter as quad_gfx)
    from machine.rig.modes import SIMULATED
    from terminal.ui import bindings, stage
    from terminal.views import (show_aerobat as aview, show_helicopter as view,
                                show_ornithopter as oview, show_quad as quad_view)
    from terminal.views.aerobat import flight as aflown
    from terminal.views.helicopter import flight as flown
    from terminal.views.ornithopter import flight as oflown
    from terminal.views.quad.flight import CRASH_S

    card = (('spool', aerobatics.PRESSED, 1.0, 1.0, ''), ('lift', aerobatics.HOVER, 1.8, 1.8, ''),
            ('full tilt', aerobatics.SKY, 0.3, 0.0, ''), ('flip', helicopter.FLIP_IN, 1.0, 0.0, ''),
            ('inverted', helicopter.INVERTED, 1.5, 0.0, ''))
    rotors = [flown.arm(Coaxial63100(execution_mode=SIMULATED).open(), slot=k)
              for k in range(len(flown.ROTORS))]
    o_rotors = [oflown.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in oflown.ROTORS]
    a_rotors = [aflown.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in aflown.ROTORS]
    try:
        sky, route = helicopter.Sky(), aerobatics.routine(card)
        law, flight, clock = aerokin.fresh(), flown.fresh(), 0.0
        seen, min_coll, max_w, spool_a, flip_a = set(), 0.0, 0.0, 99.0, 0.0
        while clock < 5.8:
            for clock, frame in flown.passed(rotors, sky, route, law, flight, clock, 0.04):
                seen.add(flight['stage'])
                min_coll, max_w = min(min_coll, flight['controls'][0]), max(max_w, rotors[0]['w'])
                if flight['stage'] == 'spool' and clock > 0.8:
                    spool_a = min(spool_a, rotors[0]['amps'])
                if flight['stage'] == 'flip':
                    flip_a = max(flip_a, rotors[0]['amps'])
        report.check('the helicopter\'s one 63100 board, its tail on the belt, flies spool -> lift -> full tilt -> '
                     'flip -> inverted with no faults, negative collective, and warmed finned-sink cooling state',
                     len(rotors) == len(helicopter.DRIVES) == 1 and rotors[0]['fault'] is None and 'inverted' in seen
                     and min_coll < -0.15 and max_w > 350.0 and flip_a > spool_a + 6.0
                     and rotors[0]['cooling']['switches_c'] > rotors[0]['cooling']['sink_c'] > 25.0)

        osky, oroute, olaw, oflt = ornithopter.Sky(), aerobatics.routine(oflown.CARD), aerokin.fresh(), oflown.fresh()
        asky, aroute, alaw, aflt = aerobat.Sky(), aerobatics.routine(aflown.CARD), aerokin.fresh(), aflown.fresh()
        for b_k, s_k, r_k, l_k, f_k, fn in ((o_rotors, osky, oroute, olaw, oflt, oflown.passed),
                                            (a_rotors, asky, aroute, alaw, aflt, aflown.passed)):
            list(fn(b_k, s_k, r_k, l_k, f_k, 0.0, 0.08))
        oframe, aframe = osky.state(), asky.state()
        sr = [(0.2, 10.0, 45.0, 40.0, 35.0), (0.5, 10.0, 42.0, 39.0, 34.0)]
        fr = [(r['angle'], r['w'], 55.0, 48.0, 42.0) for r in rotors]
        h_s, h_f = ('\n'.join(heli_gfx.render(frame, r, 60, 24, thrusts=view.thrusts(frame, rotors))) for r in (sr, fr))
        o_fr, a_fr = ([(r['angle'], r['w'], 55.0, 48.0, 42.0) for r in b] for b in (o_rotors, a_rotors))
        o_s, o_f = ('\n'.join(orni_gfx.render(oframe, r, 60, 24, thrusts=oview.thrusts(oframe, o_rotors)))
                    for r in (sr, o_fr))
        a_s, a_f = ('\n'.join(aero_gfx.render(aframe, r, 60, 24, thrusts=aview.thrusts(aframe, a_rotors)))
                    for r in (sr, a_fr))
        q_art = '\n'.join(quad_gfx.render(frame, [(0.3 * k, 420.0, 65.0, 58.0, 85.0) for k in range(4)], 60, 24))

        con, bindings.UX['column'] = Console(width=150, height=44, theme=stage.THEME, force_terminal=True), True
        orig, tr = rotors[0]['rig'].origin, [(clock, frame['h'], 62.0, 240.0, 48.0)]
        hi_f = dict(frame, h=45.2, v=-22.4, a=-11.2 * 9.80665)
        outs = []
        for fn, args, art in ((view.compose, (con, orig, rotors, frame, flight, tr, clock), h_f),
                              (oview.compose, (con, orig, o_rotors, oframe, oflt, tr, clock), o_f),
                              (aview.compose, (con, orig, a_rotors, aframe, aflt, tr, clock), a_f),
                              (quad_view.compose, (con, orig, rotors * 2, hi_f, flight, tr, clock), q_art)):
            with con.capture() as cap:
                con.print(fn(*args, art=art))
            outs.append(ansi_plain(cap.get()))
        h_txt, o_txt, a_txt, q_txt = outs
        m, cam = shapes.view(30.0, 0.0), engine.fine(engine.camera(60, 24, 1.8, distance=7.0))
        up_p = {'at': (0.0, 0.0, 0.0), 'turn': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))}
        inv_p = {'at': (0.0, 0.0, 0.0), 'turn': ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))}
        arr_ok = all(g.force_arrows(up_p, [25.0, 0.0], g.ARROWS, m, cam, up_p['at'])[0][0][:45].any()
                     and g.force_arrows(up_p, [-60.0, 0.0], g.ARROWS, m, cam, up_p['at'])[1][0][45:].any()
                     and g.force_arrows(inv_p, [-60.0, 0.0], g.ARROWS, m, cam, inv_p['at'])[1][0][:45].any()
                     for g in (heli_gfx, orni_gfx, aero_gfx))
        report.check('four renderers, the HUDs out, fit 5 boxes at 150x44 uncut',
                     len(h_s.splitlines()) == 24 == len(o_f.splitlines()) == len(a_f.splitlines())
                     and h_s != h_f and o_s != o_f and a_s != a_f and arr_ok
                     and heli_gfx.BLADES_RAD_S == orni_gfx.BLADES_RAD_S == aero_gfx.BLADES_RAD_S == 20.0
                     and '\u25be' not in (h_txt + o_txt + a_txt + q_txt) and '45.20 m, -22.4 m/s, -11.2 g' in q_txt
                     and all(t in h_txt for t in ('HELICOPTER', 'MAIN', 'TAIL', 'SWASH', 'SINK'))
                     and all(t in o_txt for t in ('ORNITHOPTER', 'FORE', 'AFT', 'WINGS', 'SINK'))
                     and all(t in a_txt for t in ('AEROBAT', 'PROP', 'SURFS', 'SINK')))

        sky.hit = 'floor'
        stage_hit = flown.step(rotors, sky, route, law, flight, clock + 0.02, 0.02)
        flight['wreck']['for'] = CRASH_S
        flown.step(rotors, sky, route, law, flight, clock + 0.04, 0.02)
        report.check('struck helicopter enters CRASHED, cuts rotors, and resets after CRASH_S',
                     stage_hit == flown.CRASHED and flight['wreck'] is None
                     and flight['crashes'] == 1 and sky.hit is None)
    finally:
        for r in rotors + o_rotors + a_rotors:
            r['rig'].board.drive.off()
            r['rig'].gates.off()
            r['rig'].close()
