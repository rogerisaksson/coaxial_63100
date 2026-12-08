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

#: The build whose pack names a cell, exercised for harness and board-input impedance checks.
BUS_STUDY = 'gynoid_mesomorph_medium_bought'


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


ROSTER = (test_dc_bus_harness_drop_loss_and_ground_shift,
          test_board_input_impedance_regen_sharing_and_pack_inductance)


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
