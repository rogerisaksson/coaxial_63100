#!/usr/bin/env python3
"""The robot's pack held to its cells: a named cell's figures, its rest curve, its bus under load.

`machine.body.battery` on a build whose `[pack]` names a cell of `library/cells.toml`, and `tools/sim/bused.py`'s
replay of a scene's power on it; a build whose pack names none has no curve and says so."""
import json
import os
import subprocess
import sys
import tempfile
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from structure_kit import HOST, Report

#: The build whose pack names a cell, and the stock, whose pack names none; a cell's energy on its maker's sheet, W h.
STUDY, STOCK, SHEET_WH = 'gynoid_mesomorph_medium_bought', 'gynoid_mesomorph_medium_coax', 16.2


def _told(code, robot=STUDY) -> Any:
    """What `code` prints as JSON on its last line, run on `robot`'s build - or {'error': its last line}."""
    out = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json\n' + code], cwd=HOST, capture_output=True,
                         text=True, env=dict(os.environ, COAXIAL_ROBOT=robot, PYTHONPATH=HOST))
    lines = out.stdout.strip().splitlines()
    return json.loads(lines[-1]) if out.returncode == 0 and lines else {'error': (out.stderr.strip().splitlines() or [''])[-1]}


def test_a_pack_that_names_its_cell_is_that_cell(r):
    """A `[pack]` that names its `cell` takes the library's cell's mass, ohms, charge and charging limit for its
    own: the build weighs its cells and its case, the DC link's pack is the battery's."""
    got = _told('from machine.body import battery, build, dclink, mechatronics\n'
                'p = mechatronics.robot()["pack"]\n'
                'c = mechatronics.library()["cells"][p["cell"]]\n'
                'print(json.dumps({"cell": [p["cell_" + k] == c[k] for k in ("kg", "ohm", "charge_a", "ah", "v")],\n'
                '    "kg": [build._PACK_KG, p["series"] * p["parallel"] * c["kg"] + p["case_kg"]],\n'
                '    "ohm": [battery.OHM, p["series"] * c["ohm"] / p["parallel"] / len(p["mounts"])],\n'
                '    "charge": [battery.CHARGE_A, c["charge_a"] * p["parallel"] * len(p["mounts"])],\n'
                '    "link": [dclink.PACK_OHM == battery.OHM, dclink.CHARGE_A == battery.CHARGE_A]}))')
    r.check("a pack that names its cell has that cell's mass, ohms, charge, charging limit and rest curve",
            got.get('cell') == [True] * 5, got)
    r.check('the build weighs its cells and its case; its ohms and its charging limit are its strings\' together',
            'kg' in got and abs(got['kg'][0] - got['kg'][1]) < 1e-4 and got['ohm'][0] == got['ohm'][1]
            and got['charge'][0] == got['charge'][1], got)
    r.check("the DC link's pack is the battery's: one resistance, one charging limit", got.get('link') == [True, True], got)
    with tempfile.TemporaryDirectory() as tmp:
        spec = os.path.join(tmp, 'robot_no_cell.toml')
        with open(spec, 'w', encoding='utf-8') as f:
            f.write('extends = "%s"\n[pack]\ncell = "none_such"\n' % STUDY)
        refused = _told('from machine.body import mechatronics\nmechatronics.robot()', robot=spec)
    r.check('a cell the library has not is refused by its name', 'none_such is no cell in the library' in refused.get('error', ''),
            refused)


def test_a_cells_rest_volts_follow_its_curve(r):
    """The pack's rest volts are its cells' curve by the charge left: its ends, a point between two of its rows,
    held past them, rising all the way; under it a cell holds its sheet's energy."""
    got = _told('from machine.body import battery, mechatronics\n'
                'v = mechatronics.library()["cells"][mechatronics.robot()["pack"]["cell"]]["v"]\n'
                'mid = 0.5 * (v[3][0] + v[4][0])\n'
                'cell = lambda left: battery.rest_volts(left) / battery.SERIES\n'
                'print(json.dumps({"ends": [cell(0.0) - v[0][1], cell(1.0) - v[-1][1]],\n'
                '    "past": [cell(-0.2) == cell(0.0), cell(1.3) == cell(1.0)],\n'
                '    "mid": cell(mid) - 0.5 * (v[3][1] + v[4][1]),\n'
                '    "rises": all(cell(a[0]) < cell(b[0]) for a, b in zip(v, v[1:])),\n'
                '    "wh": battery.WH / (battery.SERIES * battery.STRINGS), "ah": battery.AH / battery.STRINGS}))')
    r.check('its ends are the curve\'s, a point between two rows their mean, and past its ends it holds',
            'ends' in got and max(abs(e) for e in got['ends']) < 1e-12 and abs(got['mid']) < 1e-12 and got['past'] == [True, True], got)
    r.check('the rest volts rise with the charge left, row by row', got.get('rises') is True, got)
    r.check("under its curve a cell holds its maker's sheet's energy within a per cent, at 3.5 to 3.7 V on the mean",
            'wh' in got and abs(got['wh'] / SHEET_WH - 1.0) < 0.01 and 3.5 < got['wh'] / got['ah'] < 3.7, got)
    bare = _told('from machine.body import battery\nprint(json.dumps({"curve": len(battery.CURVE), "ohm": battery.OHM > 0.0}))\n'
                 'battery.rest_volts(0.5)', robot=STOCK)
    r.check('a build whose pack names no cell has its ohms and no curve, and says so by name',
            'names no cell' in bare.get('error', '') and STOCK in bare.get('error', ''), bare)


def test_the_bus_sags_taken_from_and_rises_braked_into(r):
    """Taken from, the bus stands under its rest by its amps' ohms; braked into, over it as far: the watts at the
    bus are the amps' times its volts either way. The charge left goes with the amps, and comes back less than it
    went: the ohms keep their share both ways."""
    got = _told('from machine.body import battery\n'
                'rest = battery.rest_volts(0.5)\n'
                'low, high = battery.loaded(rest, 2000.0), battery.loaded(rest, -900.0)\n'
                'cells = battery.pack(0.8)\n'
                'for _ in range(600):\n'
                '    battery.drawn(cells, 300.0, 1.0)\n'
                'took, amps = cells["left"], cells["amps"]\n'
                'for _ in range(600):\n'
                '    battery.drawn(cells, -300.0, 1.0)\n'
                'print(json.dumps({"rest": rest, "low": low, "high": high, "ohm": battery.OHM, "ah": battery.AH,\n'
                '    "took": took, "amps": amps, "back": cells["left"], "into": cells["amps"]}))')
    r.check("taken from, the bus sags by its amps' ohms; braked into, it rises by them",
            'low' in got and got['low'] < got['rest'] < got['high']
            and abs((got['rest'] - got['low']) * got['low'] - got['ohm'] * 2000.0) < 1e-6
            and abs((got['high'] - got['rest']) * got['high'] - got['ohm'] * 900.0) < 1e-6, got)
    r.check('ten minutes of 300 W take their amp hours off the charge left, and as long braked into gives less back',
            'took' in got and abs((0.8 - got['took']) - got['amps'] * 600.0 / (3600.0 * got['ah'])) < 2e-3
            and got['took'] < got['back'] < 0.8 and got['amps'] > 0.0 > got['into'], got)


def test_a_scenes_power_is_replayed_on_the_pack(r):
    """`bused.replayed`: no power leaves the bus at rest; braked into for a second it settles where the pack alone
    would stand, a cell charged with its share; taken from, it sags as far; the boards' limits are the library's."""
    got = _told('import numpy as np\n'
                'from machine.body import battery, mechatronics\n'
                'from tools.sim import bused\n'
                'full, half = battery.rest_volts(1.0), battery.rest_volts(0.5)\n'
                'rows = mechatronics.library()["inverters"]\n'
                'print(json.dumps({"still": bused.replayed(np.zeros(500), 1.0), "full": full,\n'
                '    "braked": bused.replayed(np.full(1000, -900.0), 1.0), "steady": battery.loaded(full, -900.0),\n'
                '    "taken": bused.replayed(np.full(1000, 2000.0), 0.5), "sag": battery.loaded(half, 2000.0),\n'
                '    "strings": battery.STRINGS, "limits": bused.limits(),\n'
                '    "library": [min(r["volts"] for r in rows.values()), min(r["trip_v"] for r in rows.values())]}))')
    r.check('with no power taken the bus rests where the pack does, no cell charged',
            'still' in got and max(abs(got['still'][0] - got['full']), abs(got['still'][1] - got['full'])) < 1e-9
            and abs(got['still'][2]) < 1e-9, got)
    r.check('braked into for a second, the bus settles where the pack alone stands, a cell charged with its share',
            'braked' in got and abs(got['braked'][0] - got['steady']) < 0.05
            and abs(got['braked'][2] * got['strings'] * got['steady'] / 900.0 - 1.0) < 0.02, got)
    r.check('taken from for a second, the bus sags to where the pack alone stands', abs(got['taken'][1] - got['sag']) < 0.05, got)
    r.check("the boards' limits are the library's: where their protection cuts in stands over what they run at",
            got.get('limits') == got.get('library') and got['limits'][1] > got['limits'][0], got)


ROSTER = (test_a_pack_that_names_its_cell_is_that_cell, test_a_cells_rest_volts_follow_its_curve,
          test_the_bus_sags_taken_from_and_rises_braked_into, test_a_scenes_power_is_replayed_on_the_pack)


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
