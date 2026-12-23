"""A cold warm-up's cover: the SIM cores and the robot's meshes (test_views_keys)."""


def test_cold_warmup_covers_sim_cores_and_robot_meshes(report):
    """`warmup.cold_tasks` schedules cold flight/stand-in/WBC C11 cores and coaxial robot head/mecha caches
    before the menu opens, and `stand.warm` aborts cleanly without blocking on `_robot` when leaving."""
    import threading
    from coaxial.graphics import head_coax
    from terminal import compiling, stand as term_stand, warmup
    from tools.cores import aero, identify, libm_quick, mppi, prefetch, quick, raster, stand, vision, way, wbc

    mods = (raster, stand, aero, mppi, quick, libm_quick, wbc, prefetch, identify, vision, way)
    has_api = all(callable(getattr(m, 'current', None)) and callable(getattr(m, 'ensure', None)) for m in mods)
    orig_rm, orig_st = head_coax.robot_meshes_current, stand.current
    try:
        head_coax.robot_meshes_current = lambda: False
        stand.current = lambda: False
        keys = [k for k, _lbl, _fn in warmup.cold_tasks('native://', True, {}, include_preload=False)]
        quad_keys = [k for k, _lbl, _fn in warmup.cold_tasks('native://', True, {}, include_preload=False, target='quad')]
    finally:
        head_coax.robot_meshes_current = orig_rm
        stand.current = orig_st

    # A craft queued as WAITING behind a compiling humanoid must remain pickable without locking out the view.
    from terminal import loader, menu
    quad_at = menu.MACHINES.index('quad')
    with compiling.LOCK:
        compiling.STATE['robot'] = [0.4, 'STANDING: 8 OF 34 BUILT ON 6 CORES', 0.0]
        compiling.STATE['quad'] = [0.0, 'WAITING', 0.0]
    try:
        quad_pick = menu.chosen({'picked': 0, 'who': None}, quad_at)
    finally:
        with compiling.LOCK:
            compiling.STATE.pop('robot', None)
            compiling.STATE.pop('quad', None)

    stop = threading.Event()
    stop.set()
    compiling.note('test_dummy', 'BUILDING')
    try:
        term_stand.warm(stop=stop)
    finally:
        compiling.done('test_dummy')
    report.check('cold warmup scopes per target and queued crafts are never locked behind humanoid compile',
                 has_api and 'sim_cores' in keys and 'robot_meshes' in keys
                 and 'sim_cores' in quad_keys and 'robot_meshes' not in quad_keys and 'cores' not in quad_keys
                 and quad_pick == loader.FIRST + quad_at,
                 f'has_api={has_api} keys={keys} quad_keys={quad_keys} quad_pick={quad_pick}')
