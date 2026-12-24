#!/usr/bin/env python3
"""The robot's DC bus held to its harness and board inputs: drop, Z_in(f), regen sharing, pack L.

`machine.body.cables` and `machine.body.dclink` on the daisy-chain limbs and every board's hot-swap
input network (`library/inverters.toml`, `coaxial.model.inverter`): cable drop, return ground shift,
bidirectional limb regen sharing, and pack lead inductance. The cells and pack: test_metacompiler_pack."""
import json
import os
import subprocess
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from structure_kit import HOST, Report
from test_metacompiler_pack import STUDY

#: The build whose pack names a cell, exercised for harness and board-input impedance checks.
BUS_STUDY = STUDY


def _bus_told(code, robot=BUS_STUDY) -> Any:
    """What `code` prints as JSON on its last line, run on `robot`'s build - or {'error': its last line}."""
    out = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json\n' + code], cwd=HOST, capture_output=True,
                         text=True, env=dict(os.environ, COAXIAL_ROBOT=robot, PYTHONPATH=HOST))
    lines = out.stdout.strip().splitlines()
    return json.loads(lines[-1]) if out.returncode == 0 and lines else {'error': (out.stderr.strip().splitlines() or [''])[-1]}


def test_dc_bus_harness_drop_loss_and_ground_shift(r):
    """DC-bus daisy-chain harness produces distal board voltage drop, I^2 R cable dissipation, limb trunk current,
    and symmetric return-path ground shift matching half the cumulative go+return drop."""
    got = _bus_told('import numpy as np\n'
                    'from machine.body import cables, dclink, figure\n'
                    'n, dt, link = len(figure.JOINTS), 0.001, dclink.laid()\n'
                    'tau, speed, vadr = np.zeros(n), np.zeros(n), np.arange(n)\n'
                    'leg_chain = dclink.CHAINS[2]\n'
                    'for j in leg_chain:\n'
                    '    tau[j], speed[j] = 40.0, 4.0\n'
                    'for _ in range(20):\n'
                    '    dclink.step(link, tau, speed, vadr, dt)\n'
                    'distal = leg_chain[-1]\n'
                    'v_pack, v_tap, v_dist = float(link["v"]), float(link["v_tap"][distal]), float(link["v_board"][distal])\n'
                    'print(json.dumps({"v_pack": v_pack, "v_tap": v_tap, "v_dist": v_dist, "v_min": float(link["v_min"]),\n'
                    '    "cable_w": float(link["cable_w"]), "cable_j": float(link["cable_j"]),\n'
                    '    "board_w": float(link["board_w"]), "board_j": float(link["board_j"]),\n'
                    '    "i_leg": float(link["i_limb"][2]), "cm_leg": float(link["cm_v"][2]),\n'
                    '    "total_m": cables.dc_bus()["total_m"]}))')
    r.check('DC-bus harness drops voltage toward distal boards with positive cable/board losses and trunk current',
            'v_pack' in got and got['v_dist'] < got['v_tap'] < got['v_pack'] and got['v_min'] <= got['v_dist']
            and got['cable_w'] > 0.5 and got['cable_j'] > 0.0 and got['board_w'] > 0.5 and got['board_j'] > 0.0
            and got['i_leg'] > 10.0 and got['total_m'] > 2.5, got)
    r.check('return-path common-mode ground shift equals half the go+return cable drop to the distal connector',
            'cm_leg' in got and got['cm_leg'] > 0.0
            and abs(got['cm_leg'] - 0.5 * (got['v_pack'] - got['v_tap'])) < 1e-9, got)


def test_board_input_impedance_regen_sharing_and_pack_inductance(r):
    """Every board carries its hot_swap.asc input impedance (Z_in(f), CMC + hot-swap + bulk/damp RC bank,
    UVLO/OVLO/I_lim, coaxial_63050 scaling), bidirectional regen lifts local v_board above v_tap and feeds
    neighboring motors on the same limb, and pack lead inductance opposes initial current steps."""
    got = _bus_told('import numpy as np\n'
                    'from coaxial.model import inverter as inv_mod\n'
                    'from machine.body import cables, dclink, figure\n'
                    's100, s050, sinv = cables.board_input("coaxial_63100"), cables.board_input("coaxial_63050"), inv_mod.input_stage()\n'
                    'freqs = (0.0, 1e3, 14e3, 100e3, 1e6)\n'
                    'z_c = [cables.board_impedance(f, "coaxial_63100") for f in freqs]\n'
                    'z_i = [inv_mod.input_impedance(f) for f in freqs]\n'
                    'z_diff = max(abs(a - b) for a, b in zip(z_c, z_i))\n'
                    'n, dt, link = len(figure.JOINTS), 0.001, dclink.laid()\n'
                    'tau, speed, vadr = np.zeros(n), np.zeros(n), np.arange(n)\n'
                    'leg = dclink.CHAINS[2]\n'
                    'prox, dist = leg[0], leg[-1]\n'
                    'tau[prox], speed[prox] = 50.0, 8.0\n'
                    'tau[dist], speed[dist] = -40.0, 10.0\n'
                    'for _ in range(30):\n'
                    '    dclink.step(link, tau, speed, vadr, dt)\n'
                    'l2 = dclink.laid()\n'
                    'tau2, speed2 = np.zeros(n), np.zeros(n)\n'
                    'tau2[prox], speed2[prox] = 80.0, 15.0\n'
                    'dclink.step(l2, tau2, speed2, vadr, dt)\n'
                    'i_step1 = float(l2["i_pack"])\n'
                    'for _ in range(10):\n'
                    '    dclink.step(l2, tau2, speed2, vadr, dt)\n'
                    'i_step11 = float(l2["i_pack"])\n'
                    'print(json.dumps({"s100": s100, "s050": s050, "sinv": sinv, "z_diff": z_diff,\n'
                    '    "z_mag": [abs(z) for z in z_c], "z_imag_1m": z_c[-1].imag,\n'
                    '    "prox_v": [float(link["v_tap"][prox]), float(link["v_board"][prox]), float(link["i_in"][prox])],\n'
                    '    "dist_v": [float(link["v_tap"][dist]), float(link["v_board"][dist]), float(link["i_in"][dist])],\n'
                    '    "i_limb": float(link["i_limb"][2]), "pack_l": dclink.PACK_L_H, "link_f": dclink.LINK_F,\n'
                    '    "i_step": [i_step1, i_step11]}))')
    s100, s050, sinv = got['s100'], got['s050'], got['sinv']
    r.check('board input stage matches hot_swap.asc and inverter.py identically, scaling cleanly for coaxial_63050',
            abs(s100['r_in_ohm'] - 4.74e-3) < 1e-9 and abs(s100['c_total_f'] - 81.0e-6) < 1e-12
            and 20.0 < s100['uvlo_v'] < 21.0 and 70.0 < s100['ovlo_v'] < 72.0 and 100.0 < s100['i_lim_a'] < 103.0
            and abs(s100['r_in_ohm'] - sinv['r_in_ohm']) < 1e-12 and got['z_diff'] < 1e-12
            and abs(s050['c_total_f'] - 0.5 * s100['c_total_f']) < 1e-12
            and abs(s050['r_sense_ohm'] - 2.0 * s100['r_sense_ohm']) < 1e-12, (s100['r_in_ohm'], s050['c_total_f'], got['z_diff']))
    r.check('Z_in(f) falls from 93.5 kohm at DC through capacitive bulk/damper band and turns inductive past resonance',
            abs(got['z_mag'][0] - 93.5e3) < 1.0 and 1.5 < got['z_mag'][1] < 2.5 and got['z_mag'][3] < 0.05
            and got['z_imag_1m'] > 0.0, got['z_mag'])
    r.check('distal regen lifts v_board above v_tap (i_in < 0) and cancels proximal motoring draw directly on the limb',
            got['dist_v'][2] < 0.0 and got['dist_v'][1] > got['dist_v'][0]
            and got['prox_v'][2] > 0.0 and got['prox_v'][1] < got['prox_v'][0]
            and got['i_limb'] < got['prox_v'][2], (got['prox_v'], got['dist_v'], got['i_limb']))
    r.check('pack lead inductance opposes initial current ramp while derated board capacitors buffer the step',
            got['pack_l'] > 0.0 and got['link_f'] > 0.0 and 0.0 < got['i_step'][0] < got['i_step'][1],
            (got['pack_l'], got['link_f'], got['i_step']))


def test_servo_motion_efficiency_bridge_losses_rotor_speed_and_eye_servos(r):
    """Moving servos draw motoring power over gearbox efficiency (1/eta) plus inverter bridge conduction and
    commutation losses, regenerate at eta, honour sprung rotor velocity (boxes.w) when winding leaf springs,
    and draw head eye-gimbal micro-servo saccade pulses off the distal axis DC bus."""
    got = _bus_told('import types, numpy as np\n'
                    'from machine.body import dclink, drives, figure\n'
                    'from machine.eyes import gaze\n'
                    'n, dt = len(figure.JOINTS), 0.001\n'
                    'vadr = np.arange(n)\n'
                    'knee = figure.JOINTS.index("left_knee")\n'
                    'ankle = figure.JOINTS.index("left_ankle")\n'
                    'head = figure.JOINTS.index("head")\n'
                    'l_m, l_r, l_s = dclink.laid(), dclink.laid(), dclink.laid()\n'
                    'tau, spd = np.zeros(n), np.zeros(n)\n'
                    'tau[knee], spd[knee] = 60.0, 5.0\n'
                    'for _ in range(25):\n'
                    '    dclink.step(l_m, tau, spd, vadr, dt)\n'
                    'p_mot_board = float(l_m["i_in"][knee] * l_m["v_board"][knee])\n'
                    'p_mech = 60.0 * 5.0\n'
                    'tau[knee], spd[knee] = -60.0, 5.0\n'
                    'for _ in range(25):\n'
                    '    dclink.step(l_r, tau, spd, vadr, dt)\n'
                    'p_reg_board = float(l_r["i_in"][knee] * l_r["v_board"][knee])\n'
                    'l_s["sprung"][ankle] = 1.0\n'
                    'l_s["w_rot"][ankle] = 6.0\n'
                    'tau_a, spd_a = np.zeros(n), np.zeros(n)\n'
                    'tau_a[ankle] = 50.0\n'
                    'for _ in range(25):\n'
                    '    dclink.step(l_s, tau_a, spd_a, vadr, dt)\n'
                    'p_sprung = float(l_s["i_in"][ankle] * l_s["v_board"][ankle])\n'
                    'l_e0, l_e1 = dclink.laid(), dclink.laid()\n'
                    'fake = types.SimpleNamespace(data=types.SimpleNamespace(time=0.0), link=l_e1)\n'
                    'gaze.swung(fake, (0.0, 0.0, 0.0))\n'
                    'fake.data.time = 0.01\n'
                    'gaze.swung(fake, (0.10, -0.05, 0.02))\n'
                    'p_eye = float(l_e1["aux_w"][head])\n'
                    'z = np.zeros(n)\n'
                    'for _ in range(25):\n'
                    '    dclink.step(l_e0, z, z, vadr, dt)\n'
                    '    dclink.step(l_e1, z, z, vadr, dt)\n'
                    'print(json.dumps({"eta": float(l_m["eta"][knee]), "ohm": float(l_m["ohm"][knee]),\n'
                    '    "wind_ohm": drives.motors("left_knee") * drives.r_ohm("left_knee"),\n'
                    '    "p_mech": p_mech, "p_mot": p_mot_board, "p_reg": p_reg_board,\n'
                    '    "p_sprung": p_sprung, "p_eye": p_eye,\n'
                    '    "head_v": [float(l_e0["v_board"][head]), float(l_e1["v_board"][head])],\n'
                    '    "axis_i": [float(l_e0["i_limb"][0]), float(l_e1["i_limb"][0])]}))')
    r.check('motoring draws > P_mech / eta (gearbox + winding + inverter R_DS/shunt/switching) and braking returns < eta * P_mech',
            got['ohm'] > got['wind_ohm'] and 0.8 < got['eta'] < 0.95
            and got['p_mot'] > got['p_mech'] / got['eta']
            and -got['p_mech'] * got['eta'] < got['p_reg'] < 0.0, got)
    r.check('sprung rotor velocity (boxes.w) draws real power when winding leaf spring at zero link velocity',
            got['p_sprung'] > 300.0, got)
    r.check('eye gimbal servo saccade draws transient power off the distal head node, sagging v_board[head] and raising axis current',
            got['p_eye'] > 3.0 and got['head_v'][1] < got['head_v'][0] and got['axis_i'][1] > got['axis_i'][0], got)


def test_five_bus_conservation_kcl_kvl_power_and_distributed_bleed(r):
    """Controlled loads across all five DC buses obey exact KCL, KVL, power, and Coulomb conservation at
    the battery, share cross-limb regen through the hub, and distribute d-axis overvoltage bleed locally on
    each board so hub KCL holds to machine precision even under heavy braking."""
    got = _bus_told('import numpy as np\n'
                    'from machine.body import battery, dclink, figure\n'
                    'n, dt, vadr, z = len(figure.JOINTS), 0.001, np.arange(len(figure.JOINTS)), np.zeros(len(figure.JOINTS))\n'
                    'kcl_single, kvl_single = 0.0, 0.0\n'
                    'for ch in dclink.CHAINS:\n'
                    '    lk = dclink.laid()\n'
                    '    lk["aux_w"][ch[-1]] = 500.0\n'
                    '    for _ in range(150):\n'
                    '        dclink.step(lk, z, z, vadr, dt)\n'
                    '    kcl_single = max(kcl_single, abs(float(lk["i_pack"]) - float(np.sum(lk["i_limb"]))))\n'
                    '    drop = float(lk["v"]) - float(lk["v_tap"][ch[-1]])\n'
                    '    pred = sum(float(lk["seg_r"][j] * lk["i_seg"][j]) for j in ch)\n'
                    '    kvl_single = max(kvl_single, abs(drop - pred))\n'
                    'l5 = dclink.laid()\n'
                    'for ch in dclink.CHAINS:\n'
                    '    l5["aux_w"][ch[-1]] = 400.0\n'
                    'soc0, ah_int = float(l5["left"]), 0.0\n'
                    'for _ in range(500):\n'
                    '    dclink.step(l5, z, z, vadr, dt)\n'
                    '    ah_int += float(l5["i_pack"]) * dt / 3600.0\n'
                    'p_pack = float(l5["v"]) * float(l5["i_pack"])\n'
                    'p_nodes = float(np.sum((l5["house_j"] + l5["sw_a"] * l5["v_board"]) + l5["aux_w"]))\n'
                    'p_err = abs(p_pack - (p_nodes + float(l5["cable_w"]) + float(l5["board_w"])))\n'
                    'soc_rel = abs((soc0 - float(l5["left"])) - ah_int / battery.AH) / (ah_int / battery.AH)\n'
                    'kcl_5 = abs(float(l5["i_pack"]) - float(np.sum(l5["i_limb"])))\n'
                    'lb = dclink.laid()\n'
                    'for ch in dclink.CHAINS:\n'
                    '    lb["aux_w"][ch[-1]] = -1200.0\n'
                    'for _ in range(200):\n'
                    '    dclink.step(lb, z, z, vadr, dt)\n'
                    'kcl_bleed = abs(float(lb["i_pack"]) - float(np.sum(lb["i_limb"])))\n'
                    'p_bleed = float(lb["ohm"] @ (lb["id"] * lb["id"]))\n'
                    'lp = dclink.laid()\n'
                    'lp["left"][()] = 0.50\n'
                    'v50 = battery.rest_volts(0.50)\n'
                    'lp["v"][()], lp["v_tap"][:], lp["v_board"][:], lp["v_bulk"][:], lp["v_damp"][:] = v50, v50, v50, v50, v50\n'
                    'for ch in dclink.CHAINS:\n'
                    '    lp["aux_w"][ch[-1]] = -500.0\n'
                    'for _ in range(30):\n'
                    '    dclink.step(lp, z, z, vadr, dt)\n'
                    'print(json.dumps({"kcl_single": kcl_single, "kvl_single": kvl_single, "kcl_5": kcl_5,\n'
                    '    "p_err": p_err, "soc_rel": soc_rel, "v5": [float(l5["v_min"]), float(l5["v"]), float(l5["v_max"])],\n'
                    '    "kcl_bleed": kcl_bleed, "v_bleed": [float(lb["v"]), float(lb["v_max"]), dclink.ONSET_V, dclink.CLAMP_V],\n'
                    '    "i_bleed_pack": float(lb["i_pack"]), "p_bleed": p_bleed, "cab_bleed": float(lb["cable_w"]),\n'
                    '    "pulse_i_chg": -float(lp["i_pack"]), "charge_a": dclink.CHARGE_A, "pulse_v": float(lp["v"])}))')
    r.check('each of the 5 DC buses individually and all 5 loaded together obey exact hub KCL, cable KVL, power, and Coulomb balance',
            got['kcl_single'] < 1e-11 and got['kvl_single'] < 1e-6 and got['kcl_5'] < 1e-11
            and got['p_err'] < 0.05 and got['soc_rel'] < 1e-10
            and got['v5'][0] < got['v5'][1] and got['v5'][2] <= got['v5'][1], got)
    r.check('momentary regen spikes flow directly into the pack above continuous CHARGE_A while -6 kW distributed bleed clamps under CLAMP_V',
            got['pulse_i_chg'] > got['charge_a'] and got['pulse_v'] < got['v_bleed'][2]
            and got['kcl_bleed'] < 1e-11 and got['v_bleed'][2] < got['v_bleed'][0] <= got['v_bleed'][3]
            and got['v_bleed'][1] > got['v_bleed'][0] and got['p_bleed'] > 3000.0 and got['cab_bleed'] < 60.0, got)


def test_physical_five_bus_routing_and_stub_topology(r):
    """All five DC-bus and RS-485 links follow kinematic skeleton routing with distinct arm, leg, and torso+head
    lengths, millimeter RS-485 PCB stubs, longer per-board DC tap stubs carrying only local branch current,
    and routed remote/coaxial motor phase leads."""
    got = _bus_told('import numpy as np\n'
                    'from machine.body import cables, dclink, figure\n'
                    'dc, rs = cables.dc_bus(), {b["name"]: b for b in cables.rs485_buses()}\n'
                    'rs_ok = cables.rs485_metrics(rs["left_leg"]["length_m"], rs["left_leg"]["nodes"], stub_m=cables.RS485_STUB_M)\n'
                    'rs_bad = cables.rs485_metrics(rs["left_leg"]["length_m"], rs["left_leg"]["nodes"], stub_m=0.30)\n'
                    'n, dt, vadr, z = len(figure.JOINTS), 0.001, np.arange(len(figure.JOINTS)), np.zeros(len(figure.JOINTS))\n'
                    'lk = dclink.laid()\n'
                    'leg = dclink.CHAINS[2]\n'
                    'prox, dist = leg[0], leg[-1]\n'
                    'lk["aux_w"][dist] = 500.0\n'
                    'for _ in range(150):\n'
                    '    dclink.step(lk, z, z, vadr, dt)\n'
                    'prox_drop = float(lk["v_tap"][prox] - lk["v_board"][prox])\n'
                    'prox_pred = float((lk["stub_r"][prox] + lk["r_in"][prox]) * lk["i_in"][prox])\n'
                    'dist_drop = float(lk["v_tap"][dist] - lk["v_board"][dist])\n'
                    'dist_pred = float((lk["stub_r"][dist] + lk["r_in"][dist]) * lk["i_in"][dist])\n'
                    'cab_pred = float(lk["seg_r"] @ (lk["i_seg"] ** 2) + lk["stub_r"] @ (lk["i_in"] ** 2))\n'
                    'driven_stubs = [dc["stub_m"][i] for ch in dc["chains"] for i in ch]\n'
                    'j_head, j_nk, j_kn = (figure.JOINTS.index(k) for k in ("head", "neck", "left_knee"))\n'
                    'print(json.dumps({"dc_limbs": dc["limb_m"], "pack_feed_m": dc["pack_feed_m"], "total_m": dc["total_m"],\n'
                    '    "rs_m": {k: v["length_m"] for k, v in rs.items()}, "rs_stub_m": cables.RS485_STUB_M,\n'
                    '    "rs_ok": [rs_ok["gamma_stub"], rs_ok["v_eye_nom"], rs_ok["z_eff_ohm"]],\n'
                    '    "rs_bad": [rs_bad["gamma_stub"], rs_bad["v_eye_nom"], rs_bad["z_eff_ohm"]],\n'
                    '    "dc_stub_range": [min(driven_stubs), max(driven_stubs)],\n'
                    '    "prox": [float(lk["i_seg"][prox]), float(lk["i_in"][prox]), prox_drop, prox_pred],\n'
                    '    "dist": [float(lk["i_in"][dist]), dist_drop, dist_pred, float(lk["stub_r"][dist]), float(lk["r_in"][dist])],\n'
                    '    "cab_err": abs(float(lk["cable_w"]) - cab_pred),\n'
                    '    "phase_m": [dc["phase_m"][j_head], dc["phase_m"][j_nk], dc["phase_m"][j_kn], cables.COAX_PHASE_M]}))')
    dm, rm = got['dc_limbs'], got['rs_m']
    r.check('5 routed DC and RS-485 buses have distinct symmetric leg/arm/axis lengths matching the ~5.6 m harness',
            len(dm) == 5 and len(rm) == 5 and abs(dm['left_leg'] - dm['right_leg']) < 1e-9
            and abs(dm['left_arm'] - dm['right_arm']) < 1e-9
            and dm['left_leg'] > dm['left_arm'] > dm['axis'] > 0.4
            and 5.3 < got['total_m'] + got['pack_feed_m'] < 5.9
            and rm['left_leg'] > 1.8 and rm['left_arm'] > 0.7 and rm['axis'] > 0.7, (dm, rm, got['total_m']))
    r.check('RS-485 millimeter PCB stubs keep reflection minimal while a 300 mm stub degrades Z_eff and eye height',
            0.002 <= got['rs_stub_m'] <= 0.015 and got['rs_ok'][0] < 0.02 and got['rs_ok'][1] > 1.2
            and got['rs_bad'][0] > 0.20 and got['rs_bad'][2] < got['rs_ok'][2]
            and got['rs_bad'][1] < 0.75 * got['rs_ok'][1], (got['rs_ok'], got['rs_bad']))
    r.check('longer DC tap stubs drop only local branch current i_in (never downstream trunk current) and enter cable_w',
            got['dc_stub_range'][0] > 3.0 * got['rs_stub_m'] and got['dc_stub_range'][1] < 0.10
            and got['prox'][0] > 8.0 and got['prox'][1] < 0.3 and abs(got['prox'][2] - got['prox'][3]) < 1e-6
            and got['prox'][2] < 0.005 and abs(got['dist'][1] - got['dist'][2]) < 1e-6
            and got['dist'][3] > 0.35 * (got['dist'][3] + got['dist'][4]) and got['cab_err'] < 1e-9,
            (got['dc_stub_range'], got['prox'], got['dist'], got['cab_err']))
    r.check("routed remote phase leads exceed coaxial motor pigtails (head > neck > coaxial): the study's boards"
            " bayed off their units are its neck's and head's, its shoulders' ride their units",
            got['phase_m'][0] > got['phase_m'][1] > got['phase_m'][2] == got['phase_m'][3] > 0.02, got['phase_m'])


ROSTER = (test_dc_bus_harness_drop_loss_and_ground_shift,
          test_board_input_impedance_regen_sharing_and_pack_inductance,
          test_servo_motion_efficiency_bridge_losses_rotor_speed_and_eye_servos,
          test_five_bus_conservation_kcl_kvl_power_and_distributed_bleed,
          test_physical_five_bus_routing_and_stub_topology)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
