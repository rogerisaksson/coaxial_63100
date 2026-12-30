"""The 700 class helicopter's blocks: its rotors, its body as its solids weigh, its governor, its beat.

    aero = compile_heli700.rotors(crafts, lib, rho)                     # {a block's name: (kind, dict)}: its head, its tail, its drive's load
    body = compile_heli700.body(he, g, foot_r_m)                        # its rigid body
    gov = compile_heli700.governor(he, heli, inv, fp, lib, amb=c, v_frac=v)
    beat = compile_heli700.beat(he, ar, aero, body, gov)                # its tic-toc, as fast as a share of its cyclic rocks it

`machine.aircraft.compile` lays them beside the other crafts'. A head without hinges, its blades' stiffness and their Lock number its moment on the mast and what it
resists the frame's turning by (`solver.aero`); its body weighed part by part (`heli_form.weighed_rows`), its hull and its eyes' place off its form (`heli_form.form`).
"""
import math
from typing import Any

from machine import libm
from machine.aircraft import design as _d, polars, servoed, solved
from machine.aircraft.heli_form import form, weighed_rows
from machine.solver import aero as solver_aero, contacts, drivetrain, tumbles
from motor.constants import AIR_GAMMA, AIR_GAS_CONSTANT, KELVIN_AT_ZERO_C

#: The craft's name in the spec, and its blocks'.
CRAFT, HEAD, TAIL, LOAD, BODY = 'heli700', 'swashplate_700', 'antitorque_700', 'heli700_load', 'heli700_body'
#: The parts that turn with its head (`heli_form.weighed_rows`): they turn whatever its body does.
HEADED = ('mast', 'hub', 'hub sleeves', 'spindle', 'hub bolt', *('%s %s' % (name, side) for name in ('grip', 'grip bearings', 'arm', 'blade bolt', 'blade') for side in 'RL'))
#: How much of its pack's charge is left where its head is still boosted as told; what of the speed its blades are sold for that is at the most.
SPENT, BLADES_KEPT = 0.5, 0.95


def _blade_j(he, main):
    """A main blade's inertia about the mast, kg m^2."""
    return solver_aero.bar_inertia(he['blade_kg'], he['blade_root_m'], 0.5 * main['diameter_m'])


def flapped(he, main, rho):
    """How its blades take a cyclic pitch (`solver.aero.flapped`): (the share they flap after, the share they still meet the air at)."""
    return solver_aero.flapped(he['flap_per_rev'], _blade_j(he, main), rho=rho, diameter_m=main['diameter_m'], chord_m=main['chord_m'])


def _shares(he, main, tail, rho):
    """(profile, induced, cyclic) shares of the main rotor's torque at full collective, and the tail rotor's profile's at its whole pitch. The cyclic's a turn's mean
    of what its blades still meet the air at, flapped: taken as the collective's whole, pirouetting flips sank the head from 2 235 rpm to 1 500."""
    prof = polars.profile_share(main, he['collective_deg'], float(he['main_gear']))
    ratio = flapped(he, main, rho)[1] * float(he['cyclic_deg']) / float(he['collective_deg'])
    return prof, round(1.0 - prof, 2), round(0.5 * ratio * ratio, 2), polars.profile_share(tail, he['tail_pitch_deg'])


def _head(he, main, rho, shares, slews, shared):
    """The main rotor's block: its blades' own momentum polar, their inertia, its hingeless head's moment (`solver.aero.hub_moment`)."""
    (prof, ind, cyc, _tail), (slew, frame), (j0, floor) = shares, slews, shared
    d, gear, blade_j = main['diameter_m'], float(he['main_gear']), _blade_j(he, main)
    coll, cyclic = (math.radians(float(he[key])) for key in ('collective_deg', 'cyclic_deg'))
    of = {'rho': rho, 'diameter_m': d, 'chord_m': main['chord_m']}
    ct, cp = solver_aero.rotor_bemt(d, coll, gear, blades=main['blades'], chord_m=main['chord_m'])
    square, over = gear * gear, float(he['flap_per_rev']) * float(he['flap_per_rev']) - 1.0
    return {'disc_height': float(he['disc_height_m']), 'radius': 0.5 * d, 'main_gear': gear, 'collective_limit': coll, 'cyclic_limit': cyclic,
            'k_thrust': round(polars.kt(rho, ct, d), 7), 'k_cyclic': round(solver_aero.hub_moment(cyclic, he['flap_per_rev'], blade_j, main['blades'], **of) / square, 9),
            'k_drag': polars.kq(rho, cp, d), 'rotor_inertia': round(main['blades'] * blade_j / square, 7), 'profile_drag_share': prof, 'induced_drag_share': ind,
            'cyclic_drag_share': cyc, 'inflow_j0': j0, 'blade_pitch': round(0.75 * math.pi * d * libm.tan(coll), 4), 'inflow_floor': floor,
            'pitch_slew': slew['pitch'], 'roll_slew': slew['roll'], 'servo_frame': frame, 'flap_over': round(over, 6), 'lock_eighth': round(solver_aero.lock_eighth(blade_j, **of), 6)}


def rotors(crafts, mat, lib, rho):
    """The blocks of its head, its tail rotor and its drive's load."""
    he, sh = crafts[CRAFT], crafts['shared']
    main, tail = polars.rotor_spec(he, lib, 'main_rotor'), polars.rotor_spec(he, lib, 'tail_rotor')
    slews, shares = servoed.slews(servoed.racks(crafts, lib['servos'])[CRAFT]), _shares(he, main, tail, rho)
    shared = float(sh.get('inflow_j0', solver_aero.ZERO_THRUST_SLIP)), float(sh.get('inflow_floor', solver_aero.WAKE_INFLOW_FLOOR))
    prof, ind, cyc, tail_prof = shares
    gear, pitch, d = float(he['tail_belt']) / float(he['main_gear']), math.radians(float(he['tail_pitch_deg'])), tail['diameter_m']   # its turns a motor turn, by its belt
    ct, cp = solver_aero.rotor_bemt(d, pitch, gear, step_up=True, blades=tail['blades'], chord_m=tail['chord_m'])
    spun = solver_aero.blade_inertia(d, mat['cf_kg_m3'], mat['min_wall_m'], blades=tail['blades'], chord_m=tail['chord_m'])
    return {
        HEAD: ('main_rotor', _head(he, main, rho, shares, slews, shared)),
        TAIL: ('tail_rotor', {'boom_arm': float(he['tail_boom_m']), 'radius': 0.5 * d, 'tail_gear': gear, 'pitch_limit': pitch, 'k_thrust': round(polars.kt(rho, ct, d), 6),
                              'k_drag': polars.kq(rho, cp, d), 'rotor_inertia': round(spun * (gear * gear), 6), 'yaw_slew': slews[0]['yaw'], 'servo_frame': slews[1]}),
        LOAD: ('drive_load', {'main_base': round(_d.HELI_LOAD_BASE_X * prof, 2), 'main_collective': ind, 'main_cyclic': cyc,
                              'main_ceiling': round(_d.HELI_LOAD_BASE_X * prof + ind * (1.0 + cyc), 2), 'tail_base': tail_prof, 'tail_pitch': round(1.0 - tail_prof, 2), 'tail_ceiling': 1.0})}


def _inertia(he):
    """The `(pitch, yaw, roll)` inertia of its body as its solids weigh at the spec's mass, what stands aft of its boom's root as much further out as the spec has its tail.
    The head (HEADED) is a weight on the mast's axis alone: its blades turn on past a body that yaws, and what tilts them is the rotor's own moment. Held to the body
    they were a fifth of its yaw and two thirds of its roll."""
    def middle(rows):
        whole = sum(kg for kg, _x, _y, _z, _own in rows)
        return whole, sum(kg * x for kg, x, _y, _z, _own in rows) / whole, sum(kg * y for kg, _x, y, _z, _own in rows) / whole, sum(kg * z for kg, _x, _y, z, _own in rows) / whole
    told = [(kg, 0.0, y, 0.0, (0.0, 0.0, 0.0)) if name in HEADED else (kg, x, y, z, own) for name, kg, (x, y, z), own in weighed_rows.ROWS]
    longer = float(he['tail_boom_m']) / (middle(told)[-1] - form.TAIL.z)
    rows = [(kg, x, y, z * (longer if z < form.BOOM.root else 1.0), own) for kg, x, y, z, own in told]
    whole, mx, my, mz = middle(rows)
    about = [(kg, x - mx, y - my, z - mz, own) for kg, x, y, z, own in rows]
    share = float(he['mass_kg']) / whole
    return (round(share * sum(jx + kg * (y * y + z * z) for kg, _x, y, z, (jx, _jy, _jz) in about), 6),
            round(share * sum(jy + kg * (x * x + z * z) for kg, x, _y, z, (_jx, jy, _jz) in about), 6),
            round(share * sum(jz + kg * (x * x + y * y) for kg, x, y, _z, (_jx, _jy, jz) in about), 6))


def body(he, g, foot_r):
    """The block of its rigid body in `g` m/s^2, its skids' tubes `foot_r` m round."""
    pitch, yaw, roll = _inertia(he)
    return {BODY: ('rigid_body', {'mass': float(he['mass_kg']), 'gravity': g, 'inertia_xx': pitch, 'inertia_yy': yaw, 'inertia_zz': roll, 'foot_radius': foot_r,
                                  **{to: float(he[key]) for to, key in (('skid_height', 'skid_h_m'), ('skid_span', 'skid_span_m'), ('strut_aft', 'strut_aft_m'), ('strut_fore', 'strut_fore_m'))}})}


def governor(he, heli, inv, fp, lib, *, amb, v_frac):
    """The governor of its head, the helicopters' `heli` besides: at its tip's Mach number in air of `amb` C; boosted no further than its own pack, on the crafts' `fp`, turns
    its motor unloaded with SPENT of its charge left, nor than its blades are sold for, the main rotor's and, on their belt, the tail's."""
    mach, main, mot = float(he['tip_mach']), polars.rotor_spec(he, lib, 'main_rotor'), lib['motors'][he['motor']]
    sound: Any = math.sqrt(AIR_GAMMA * AIR_GAS_CONSTANT * (amb + KELVIN_AT_ZERO_C))
    speed = round(mach * sound / (0.5 * main['diameter_m']) * float(he['main_gear']), 1)
    pack = {**fp, **he['flight_pack']}
    volts = next(float(v) for left, v in pack['cell_v'] if float(left) >= SPENT)
    most = v_frac * drivetrain.noload_rad_s(float(pack['series']) * volts, mot['pole_pairs'], mot['flux_vs'])
    head_rpm = 60.0 * speed / (math.tau * float(he['main_gear']))
    blades = min(float(lib['propellers'][he[key]]['most_rpm']) / (head_rpm * over) for key, over in (('main_rotor', 1.0), ('tail_rotor', float(he['tail_belt']))))
    boost = min(solver_aero.stunt_boost(float(inv['flight_amps']), float(inv['wep_amps']), mach),
                max(1.0, round(most / speed, 2)), max(1.0, math.floor(100.0 * BLADES_KEPT * blades) / 100.0))
    return {**heli, 'main_speed': speed, 'tail_speed': speed, 'stunt_boost': boost}


def beat(he, ar, aero, body_, gov):
    """The rate of its tic-toc, Hz, and that's swing, rad: the arena's swing and half its collective over that, as fast as a share of its cyclic rocks it (`solver.tumbles`)."""
    swing = math.radians(float(ar['tictoc_deg']) + 0.5 * float(he['collective_deg']))
    own = tumbles.rocked(solved.tumbled(aero[HEAD][1], body_[BODY][1], gov['main_speed']), swing, _d.HELI_OVER_SHARE) / math.tau
    return {'tictoc_frequency': round(min(_d.OSC_HELI_MOST_HZ, own), 2), 'tictoc_amplitude': swing}


def world(he, head, g, foot_r, rad_s):
    """What the simulator is told of it: its hull off its form, shares of its rotor's radius - its canopy a box about its middle, its boom, its fin -; how soft its disc is
    on the floor, as its blades' tips give, and how far one gives before it breaks, m, its drive at `rad_s`."""
    up, radius = float(he['skid_h_m']) + foot_r, head['radius']
    nose, tail = form.CANOPY[0].z, form.CANOPY[-1].z
    high = max(max(at.top for at in form.CANOPY) - up, up - min(at.bottom for at in form.CANOPY))
    aft, low = zip(*form.FIN)
    hull = {'canopy_z': 0.5 * (nose + tail), 'canopy_size': (max(at.half for at in form.CANOPY), high, 0.5 * (nose - tail)),
            'boom_y': 0.5 * (form.BOOM.y + form.TAIL.y) - up, 'boom_z0': form.BOOM.root, 'boom_r': form.BOOM.r,
            'fin_y': 0.5 * (max(low) + min(low)) - up, 'fin_size': (form.FIN_THICK, 0.5 * (max(low) - min(low)), 0.5 * (max(aft) - min(aft)))}
    sag_m = contacts.blade_sag(float(he['mass_kg']) * g, head['rotor_inertia'], rad_s, radius)
    return {**{name: tuple(round(v / radius, 4) for v in of) if isinstance(of, tuple) else round(of / radius, 4) for name, of in hull.items()},
            'sag_m': sag_m, 'blade_graze_m': round(radius * libm.sin(math.radians(_d.HELI_GRAZE_DEG)), 3)}


def eyes_at(he, foot_r):
    """Where its two eyes are, m from where it balances: the middle of the ball in its nose (`heli_form.form.BALL`)."""
    return 0.0, round(form.BALL.y - float(he['skid_h_m']) - foot_r, 4), form.BALL.z
