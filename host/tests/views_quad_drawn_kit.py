"""A flying page's craft, its layers off one by one, and what lies over it: tapes, radar, wind."""
from views_kit import typed


def test_u_undresses_the_crafts(report):
    """U steps the layers round, in upper case one back; each craft's hull is seen through, its frame thins to its shafts, its pack shows
    between, the motors and their 63100 boards stay till bare, and every layer draws."""
    from coaxial.graphics import aerobat, helicopter, ornithopter, quadcopter
    from coaxial.graphics.lit import paint
    from terminal.views.quad import keys
    held = {'see': 0}
    typed(keys.PAD, 'uu', held)
    twice = held['see']
    typed(keys.PAD, 'U', held)
    back, many = held['see'], len(quadcopter.LAYERS)
    typed(keys.PAD, 'u' * (many - 1), held)
    report.check('U steps the layer, in upper case one back, %d steps round' % many, (twice, back, held['see']) == (2, 1, 0), (twice, back, held['see']))
    crafts = ((quadcopter, quadcopter.mesh, 4, 'shaft0'), (helicopter, helicopter.heli_mesh, 2, 'mast'),
              (ornithopter, ornithopter.orni_mesh, 2, 'crank0'), (aerobat, aerobat.aero_mesh, 2, 'shaft0'))
    pose = {'at': (0.0, 1.5, 0.0), 'turn': ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            'controls': (0.4, 0.1, 0.05, 0.1)}
    for gfx, mesh, n, moving in crafts:
        parts = {see: set(mesh('frame', see).parts) for see in quadcopter.LAYERS}
        packed = mesh('frame', 'pack')
        cells = 'pack' in parts['pack'] or (
            packed.materials[packed.span('tray')[0]] == paint(quadcopter.CELLS))
        drives = all({'can0', 'board0', 'sink0'} <= parts[see] for see in ('shell', 'frame', 'pack'))
        bare = moving in parts['bare'] and 'can0' not in parts['bare'] and len(parts['bare']) < len(parts['frame'])
        rotors = [(0.3 * k, 420.0, 45.0, 40.0, 35.0) for k in range(n)]
        shown = {see: gfx.render(pose, rotors, 60, 24, world=False, lit=None, see=see) for see in quadcopter.LAYERS}
        drawn, through = all(len(rows) == 24 for rows in shown.values()), shown['sheer'] != shown['shell']
        report.check('%s: the pack shows, the drives stay till bare, bare keeps %s, every layer draws, its hull seen through not as it is whole'
                     % (gfx.__name__.rpartition('.')[2], moving), cells and drives and bare and drawn and through,
                     (cells, drives, bare, drawn, through, sorted(parts['bare'])))


def test_avionics_tapes_radar_scope_and_wind_wake(report):
    """Course speed/alt tapes, G-load edge bar, Aliens gate radar (`M`), scope graticule/peak, and wind wake."""
    from coaxial.graphics import avionics
    from machine.aircraft import grounds
    from terminal.views.quad import keys, traces, wind

    I3, R90 = ((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((0, -1, 0), (1, 0, 0), (0, 0, 1))
    pf = {'at': (2.0, 3.2, -4.0), 'vel': (9.0, 2.2, -6.0), 'acc': (16.0, 22.0, -8.0), 'a': 22.0, 'turn': I3}
    pc = {'at': (0.0, 1.5, 0.0), 'vel': (0.0, 0.0, 0.0), 'acc': (0.0, 0.0, 0.0), 'a': 0.0, 'turn': I3}
    g_park = avionics.g_load({'h': 0.0, 'vel': (0, 0, 0), 'acc': (0, -5.3, 0)})
    g_fall = avionics.g_load({'h': 12.0, 'vel': (0, -10, 0), 'acc': (0, -avionics.GRAVITY, 0), 'turn': R90})
    g_roll = avionics.g_load({'h': 5.0, 'vel': (6, 0, 0), 'acc': (0, 0, 0), 'turn': R90})
    t_on, t_off = avionics.speed_alt_tapes(pf, 96, 30, gate=2), avionics.speed_alt_tapes(pf, 96, 30, gate=None)
    t_txt = ''.join(chr(cp) for _p, (cp, _k) in sorted(t_on.items()))
    g_hi, g_lo = avionics.g_load_bar(pf, 96, 30, clock=1.2), avionics.g_load_bar(pc, 96, 30, clock=1.2)
    r_on = avionics.gate_radar(pf['at'], 25.0, 96, 30, gate=2, field=grounds, clock=1.2)
    r_off = avionics.gate_radar(pf['at'], 25.0, 96, 30, gate=None, field=grounds, clock=1.2)
    r_txt = ''.join(chr(cp) for _p, (cp, _k) in sorted(r_on.items()))
    held = {'radar': True}
    typed(keys.PAD, 'mM', held)
    back = held['radar']
    typed(keys.PAD, 'm', held)
    report.check('tapes, physical G-load bar, and circular gate radar work and toggle on M',
                 'M/S' in t_txt and 'ALT' in t_txt and not t_off and bool(g_hi) and not g_lo
                 and abs(g_park - 1.0) < 1e-6 and abs(g_fall) < 1e-6 and abs(g_roll - 1.0) < 1e-6
                 and 'RADAR' in r_txt and 'G02' in r_txt and not r_off and back and not held['radar'],
                 (g_park, g_fall, g_roll, bool(t_on), bool(r_on)))

    pts = [(i * 1.0, 1.2 + 0.1 * i, 58.0, 1900.0 if i == 10 else 450.0, 46.0) for i in range(25)]
    h_lines = traces.heights(pts, 25.0, 36)
    wind.WAKE.clear()
    try:
        for wx, wz in ((4.0, 0.0), (2.5, 3.0), (0.0, 4.2)):
            w_lines = wind.pointer({'kind': 'gusty', 'wind': (wx, 0.0, wz), 'steady': (1.0, 0.0, 1.0),
                                    'come': (2.5, 0.2, 1.8, 0.5), 'kept': False, 'for': 5.0, 'blows': 1.2}, 2.0, 0.0)
        has_wake = any(wind.WAKE_INK in ln for ln in w_lines)
    finally:
        wind.WAKE.clear()
    report.check('oscilloscope traces emit graticule + peak-hold and wind dial trails gust wake',
                 any(traces.GRATICULE_INK in ln for ln in h_lines) and any(traces.PEAK_INK in ln for ln in h_lines)
                 and has_wake, has_wake)
