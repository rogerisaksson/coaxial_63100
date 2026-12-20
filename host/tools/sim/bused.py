#!/usr/bin/env python3
"""The robot's bus through its scenes on its pack: how high braking lifts it, how low it sags.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/sim/bused.py      # the scenes, a row each
    python -X utf8 tools/sim/bused.py gym:walk hop_down --left 1.0 0.83 0.5 0.2 --jobs 8

Each scene is run once - the gym's walk and hop as `tools/sim/demand.py` runs them (`gym:` before its name), a
bench scenario as `tools/sim/scenarios.py` does - and its drives' electrical power kept a pass: the work they do,
braking negative, their copper and their boards' own (`dclink.step`'s load). That power is then taken from the
pack as `machine.body.battery` has it, behind the boards' link capacitance, at each charge asked - as charged, half
and a fifth where none is -: the most the bus reaches, beside the most the boards run at and where their
protection cuts in (`inverters.toml`: `volts`, `trip_v`), the least it sags to, the most a cell is charged with,
and the scene's mean watts. The pack takes what is braked into it: no bleed, no BMS cutting the charge off.
"""
import argparse
import concurrent.futures
import json
import math
import multiprocessing
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The scenes run where none is named; a pass, s; the charges a scene is replayed at under the pack's charged one.
SCENES = ('gym:walk', 'gym:hop', 'hop_down', 'hop_up', 'chair', 'bed', 'slope', 'slope_down', 'stairs_down')
PASS_S, LEFT = 0.001, (0.5, 0.2)


def limits():
    """(the most the robot's boards run their bus at, where their protection cuts in), V: the least of each over
    its drives' boards."""
    from machine.body import drives, mechatronics
    rows = [mechatronics.library()['inverters'][stack[2]] for stack in drives.STACKS.values()]
    return min(float(r['volts']) for r in rows), min(float(r['trip_v']) for r in rows)


def _load(world, link):
    import numpy as np
    tau = world.motor * world.driven
    speed = np.where(world.boxes.sprung, world.boxes.w, world.data.qvel[world.vadr]) if world.sprung else world.data.qvel[world.vadr]
    v_b = world.link['v_board']
    p_mech = tau * speed
    q_base = tau / link['kt']
    q_cur = np.where(p_mech >= 0.0, q_base, q_base * (link['eta'] * link['eta']))
    p_air = np.where(p_mech >= 0.0, p_mech * link['inv_eta'], p_mech * link['eta'])
    p_sw = (link['sw_a'] + link['sw_i'] * np.abs(q_cur)) * v_b
    return float(np.sum(((p_air + link['ohm'] * (q_cur * q_cur)) + (link['house_j'] + p_sw)) + world.link['aux_w']))


def power(name):
    """(the watts taken at the bus each pass of scene `name`, whether the robot stood it through)."""
    import numpy as np
    from machine.body import dclink
    link, watts = dclink.laid(), []
    if name.startswith('gym:'):
        from machine.process import sprung
        from tools.sim import demand
        asked, _shove, seconds = demand.SCENES[name[4:]]
        g = sprung.laid(sprung.STACK_EVERY)
        by = {entry[0]: entry for entry in sprung.entries()}
        for label, at in (sprung.WALK if asked == 'walk' else asked):
            sprung.said(g, *by[label], at=at)
        world = g['world']
        while g['t'] < seconds and sprung.tilt(g) < sprung.DOWN_DEG and world.data.qpos[1] > sprung.DOWN_M:
            sprung.passed(g, PASS_S)
            watts.append(_load(world, link))
        return np.array(watts), bool(g['t'] >= seconds - 1e-6)
    from tools.sim import scenarios
    got = scenarios.ran(name, laid=lambda s: watts.append(_load(s['g']['world'], link)))
    return np.array(watts), bool(got['stood'])


def replayed(watts, left, dt=PASS_S):
    """(the most the bus reaches V, the least, the most a cell is charged with A) with `watts` a pass taken from
    packs holding `left` of their charge, behind the boards' two-branch link capacitance (`hot_swap.asc`) and
    pack lead inductance: 2-RC polarization, OCV hysteresis, thermal self-heating, Arrhenius/low-SoC R, and
    charging coulombic efficiency."""
    from machine import libm
    from machine.body import battery, cables, dclink
    cells = battery.pack(left)
    dc = cables.dc_bus()
    v = cells['volts']
    v_bulk, v_damp, i_pack = v, v, 0.0
    g_bulk = sum(c / (dt + r * c) for c, r in zip(dc['c_bulk'], dc['r_bulk']) if c > 0.0)
    g_damp = sum(c / (dt + r * c) for c, r in zip(dc['c_damp'], dc['r_damp']) if c > 0.0)
    c_bulk_tot = sum(dc['c_bulk'])
    c_damp_tot = sum(dc['c_damp'])
    lp_dt = dclink.PACK_L_H / dt
    peak, least, charged = v, v, 0.0
    a1 = float(libm.exp(-dt / battery.TAU1_S))
    a2 = float(libm.exp(-dt / battery.TAU2_S))
    a_th = float(libm.exp(-dt / (battery.R_TH_K_W * battery.C_TH_J_K)))
    inv_as = 1.0 / (3600.0 * battery.AH)
    soc, v_rc1, v_rc2, v_hyst, temp_c = cells['left'], 0.0, 0.0, 0.0, battery.AMBIENT_C
    for w in watts:
        ft = battery.temp_factor(temp_c)
        r_eff = battery.OHM * ft * battery.soc_factor(soc)
        r1_eff, r2_eff = battery.R1_OHM * ft, battery.R2_OHM * ft
        emf = ((battery.rest_volts(soc) - v_rc1) - v_rc2) - v_hyst
        z_pack = r_eff + lp_dt
        inv_z = 1.0 / z_pack
        emf_eff = emf + lp_dt * i_pack
        a = (g_bulk + g_damp) + inv_z
        b = (g_bulk * v_bulk + g_damp * v_damp) + emf_eff * inv_z
        v = (b + math.sqrt(max(b * b - 4.0 * a * float(w), 0.0))) / (2.0 * a)
        amps = (emf_eff - v) * inv_z
        i_pack = amps
        if c_bulk_tot > 0.0:
            v_bulk += (dt / c_bulk_tot) * (g_bulk * (v - v_bulk))
        if c_damp_tot > 0.0:
            v_damp += (dt / c_damp_tot) * (g_damp * (v - v_damp))
        eff_i = battery.COULOMB_EFF * amps if amps < 0.0 else amps
        soc = max(0.0, min(1.0, soc - eff_i * dt * inv_as))
        v_rc1 = a1 * v_rc1 + (r1_eff * (1.0 - a1)) * amps
        v_rc2 = a2 * v_rc2 + (r2_eff * (1.0 - a2)) * amps
        ah_f = float(libm.exp(-(abs(amps) * dt) * battery.HYST_INV_AS))
        h_tgt = (1.0 if amps > 0.0 else (-1.0 if amps < 0.0 else 0.0)) * battery.HYST_V
        v_hyst = ah_f * v_hyst + (1.0 - ah_f) * h_tgt
        p_heat = (((amps * amps) * r_eff + (v_rc1 * v_rc1) / r1_eff) + (v_rc2 * v_rc2) / r2_eff) + abs(amps * v_hyst)
        t_eq = battery.AMBIENT_C + p_heat * battery.R_TH_K_W
        temp_c = t_eq + a_th * (temp_c - t_eq)
        peak, least, charged = max(peak, v), min(least, v), max(charged, -amps / battery.STRINGS)
    return peak, least, charged


def row(name, left):
    """{scene, stood, seconds, mean, peak and most braked watts, at {left: (most V, least V, A a cell)}}."""
    watts, stood = power(name)
    return {'scene': name, 'stood': stood, 'seconds': round(len(watts) * PASS_S, 2), 'mean_w': round(float(watts.mean()), 1),
            'peak_w': round(float(watts.max()), 1), 'braked_w': round(float(min(watts.min(), 0.0)), 1),
            'at': {str(share): [round(x, 2) for x in replayed(watts, share)] for share in left}}


def _told(rows, shares):
    """The scenes' `rows` as a table at each of the `shares` of its charge the pack holds, and the most its bus reaches."""
    from machine.body import battery, mechatronics
    run, trip = limits()
    print('%s: %d x %d cells, %.3f ohm, %.0f W h; its bus at rest %s V at %s of its charge; its boards run to %.0f V, cut in at %.0f'
          % (mechatronics.ROBOT, battery.SERIES, battery.STRINGS, battery.OHM, battery.WH,
             ' '.join('%.1f' % battery.rest_volts(s) for s in shares), ' '.join('%g' % s for s in shares), run, trip))
    print('%-13s %-5s %7s %7s %8s | %s' % ('scene', 'stood', 'mean W', 'peak W', 'braked W', '  '.join(
        'at %-4g most least A/cell' % s for s in shares)))
    for r in rows:
        print('%-13s %-5s %7.0f %7.0f %8.0f | %s' % (r['scene'], r['stood'], r['mean_w'], r['peak_w'], r['braked_w'], '  '.join(
            '%s%5.2f %5.1f %5.1f   ' % ('>' if r['at'][str(s)][0] > run else ' ', *r['at'][str(s)]) for s in shares)))
    worst = max(r['at'][str(s)][0] for r in rows for s in shares)
    print('the most the bus reaches: %.2f V - %s' % (worst, 'past where the boards cut in' if worst >= trip else
                                                     'over what the boards run at, under their cut' if worst > run else 'within what the boards run at'))


def main(argv=None):
    from machine.body import battery
    from machine.errors import MachineError
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('scenes', nargs='*', default=SCENES, help="a bench scenario, or 'gym:walk', 'gym:hop'")
    parser.add_argument('--left', nargs='+', type=float, default=None, help='the shares of its charge the pack holds')
    parser.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) // 4), help='scenes run at once')
    parser.add_argument('--json', action='store_true', help='the rows as JSON')
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    try:
        battery.rest_volts(1.0)
    except MachineError as err:
        raise SystemExit(str(err)) from None
    args.left = args.left or (round(battery.CHARGED, 3),) + LEFT
    with concurrent.futures.ProcessPoolExecutor(max(1, min(args.jobs, len(args.scenes))),
                                                mp_context=multiprocessing.get_context('spawn')) as pool:
        rows = list(pool.map(row, args.scenes, [tuple(args.left)] * len(args.scenes)))
    if args.json:
        print(json.dumps(rows))
    else:
        _told(rows, args.left)
    return 0


if __name__ == '__main__':
    sys.exit(main())
