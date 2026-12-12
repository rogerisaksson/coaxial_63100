"""A craft's flight warmed before its first pass: its tracks laid and its core's libraries bound.
"""
from machine.aircraft import aerobatics, aerokin, pull, weather
from terminal.views.quad import flight as qflight


def _warm_tracks(flown, flight=None):
    """Pre-build cached `sweep`, `course`/`airfield` splines, and speed profiles during boot."""
    from machine.aircraft import course, sweep
    card = getattr(flown, 'CARD', ())
    if any(row[0] == 'sweep' for row in card):
        sweep.track()
    fld = getattr(flown, 'FIELD', None)
    if fld is not None and hasattr(fld, 'track'):
        fld.track()
    for row in card:
        if 'lapped' in str(row[4]).split():
            ways = getattr(row[1], 'ways', None)
            if fld is None and (ways is None or isinstance(ways, tuple)):
                tr = course.track() if ways is None else course.track(ways)
                if flight is not None:
                    q_sp = course.SPHERE_QUANT_M_S2
                    sphere = round(float(flight['pull']) / q_sp) * q_sp
                    course.braked(tr['laid'], sphere, course.BRAKE, course.swing())
            break


def _wait_kept(*objs):
    """Wait for any in-flight `kept` DLL loads already started by `bodied.Compiled.__init__` on `objs`."""
    from tools.cores import bodied, kept
    for obj in objs:
        if obj is None or not hasattr(obj, '__dict__'):
            continue
        for part in vars(obj).values():
            if not isinstance(part, bodied.Compiled):
                continue
            kept.warm(part)
            key = kept._key(part)
            with kept._HELD_LOCK:
                entries = list(kept._HELD.get(key, ()))
            for entry in entries:
                if len(entry) == 4 and not entry[3]['done'].is_set():
                    entry[3]['done'].wait()


def _warm_core(core, sky, law, flight, rotors=()):
    """Bind compiled `bodied`/`aero`/`stand` C libraries, `pull.links` tables, and cooling imports at boot."""
    from coaxial.model import thermal_app
    from machine.body import heat as mheat
    from tools.cores import stand
    _ = (thermal_app.APPLICATIONS, mheat.step_board_cooling)
    stand.library()
    seen_rm = set()
    for r in rotors:
        rm = r.get('rotor', pull.ROTOR)
        if rm not in seen_rm:
            seen_rm.add(rm)
            pull.links(rm)
    _wait_kept(core, sky)
    frame = sky.state(False)
    if hasattr(core, '_step'):
        for _ in range(2):
            along = core.plan(law, aerobatics.PRESSED, frame, qflight.STEP_S, flight['pull']) if hasattr(core, 'plan') else None
            core.step(law, aerobatics.PRESSED, frame, qflight.TICK_S, flight['pull'], along=along)
        core.reset()
        law.clear()
        law.update(aerokin.fresh())
    elif hasattr(core, 'step') and hasattr(core, 'reset') and hasattr(core, 'out'):
        from machine.aircraft import quad, senses
        from tools.cores import aero
        told = senses.told(None, frame)
        pay = aero.payload(aerokin.step(law, aerobatics.PRESSED, told, qflight.TICK_S, flight['pull'],
                                        tuple(core.out.head)))
        idle_f = [quad.K_THRUST * quad.IDLE_RAD_S * quad.IDLE_RAD_S] * 4
        rd = aero.reading(told, idle_f, idle_f, idle_f, qflight.TICK_S, into=getattr(core, 'read', None))
        for _ in range(2):
            core.step(pay, rd)
        core.reset()
        law.clear()
        law.update(aerokin.fresh())
    air_w = weather.air()
    if hasattr(sky, '_rotors'):
        for _ in range(2):
            sky.step((0.0, 0.0, 0.0, 0.0, 0.0, 0.0), qflight.TICK_S, air_w, driven=True)
        sky.reset()
    elif hasattr(sky, '_step'):
        for _ in range(2):
            sky.step([0.0] * max(4, len(rotors)), qflight.TICK_S, air_w)
        sky.reset()
