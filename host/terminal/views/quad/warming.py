"""A craft's flight warmed before its first pass: its tracks laid and its core's libraries bound.
"""
from machine.aircraft import aerobatics, aerokin, pull, weather
from terminal.views.quad import flight as qflight


def warm_tracks(flown, flight, craft):
    """Lay the lines of `craft`'s flights (`flown`) before its first pass: the quad's own plans, a sweep's, an airfield's, a
    lap's and its speeds in the sphere the craft's pull of `flight` gives it; whatever line a figure carries its laying of
    (`lays`)."""
    from machine.aircraft import course, planned, raced, sweep
    givers = [row[1] for row in flown.CARD]
    if raced.line in givers:
        raced.whole(raced.LAPS)
        planned.kept('figures')
    for lays in {giver.lays for giver in givers if hasattr(giver, 'lays')}:
        lays()
    for giver in givers:
        if 'swept' in getattr(giver, 'keywords', {}):
            sweep.line(giver.keywords['swept'])
    field = getattr(flown, 'FIELD', None)
    if field is not None:
        field.track()
    for giver in givers:
        by = getattr(giver, 'by', None)
        if by is not None:
            sphere = course.quantized(min(flight['pull'], craft.course_sphere(flight['pull'])))
            course.braked(course.track(giver.ways)['laid'], sphere, by.brake, by.swing_s, by.drag)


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
            key = kept.part_key(part)
            with kept.HELD_LOCK:
                entries = list(kept.HELD.get(key, ()))
            for entry in entries:
                if len(entry) == 4 and not entry[3]['done'].is_set():
                    entry[3]['done'].wait()


def _nothing(_frame, _dt):
    """A core all of whose C its every pass asks for."""


def warm_core(core, sky, law, flight, models=()):
    """Bind compiled `bodied`/`aero`/`stand` C libraries, `pull.links` tables of the rotors' `models`, and cooling
    imports at boot - before any board is armed (`flying.Flight`)."""
    from coaxial.model import thermal_app
    from machine.body import heat as mheat
    from tools.cores import stand
    _ = (thermal_app.APPLICATIONS, mheat.step_board_cooling)
    stand.library()
    for rm in dict.fromkeys(models):
        pull.links(rm)
    _wait_kept(core, sky)
    frame = sky.state(False)
    if hasattr(core, '_step'):
        for _ in range(2):
            along = core.plan(law, aerobatics.PRESSED, frame, qflight.STEP_S, flight['pull']) if hasattr(core, 'plan') else None
            core.step(law, aerobatics.PRESSED, frame, qflight.TICK_S, flight['pull'], along=along)
        getattr(core, 'ahead', _nothing)(frame, qflight.TICK_S)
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
            sky.step([0.0] * max(4, len(models)), qflight.TICK_S, air_w)
        sky.reset()
