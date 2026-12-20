#!/usr/bin/env python3
"""The robot's pack held to its cells: a named cell's figures, its rest curve, its bus under load.

`machine.body.battery` on a build whose `[pack]` names a cell of `library/cells.toml`, `tools/sim/bused.py`'s
replay of a scene's power on it, and the DC link's step on it (`machine.body.dclink`, its twin in C); a build
whose pack names none has no curve and says so."""
import json
import os
import subprocess
import sys
import tempfile
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from machine.body import mechatronics
from tools.dev.focus import chosen
from structure_kit import HOST, Report

#: The build whose pack names a cell, and the stock, whose pack names none; a cell's energy on its maker's sheet, W h.
STUDY, STOCK, SHEET_WH = 'gynoid_mesomorph_medium_bought', mechatronics.STOCK, 16.2


def _told(code, robot=STUDY) -> Any:
    """What `code` prints as JSON on its last line, run on `robot`'s build - or {'error': its last line}."""
    env = dict(os.environ, COAXIAL_ROBOT=robot, PYTHONPATH=HOST)
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    out = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json\n' + code], cwd=HOST, capture_output=True,
                         text=True, env=env)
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
                'c_take = battery.pack(0.5)\n'
                'for _ in range(1000):\n'
                '    dyn_sag = battery.drawn(c_take, 2000.0, 0.001)\n'
                'print(json.dumps({"still": bused.replayed(np.zeros(500), 1.0), "full": full,\n'
                '    "braked": bused.replayed(np.full(1000, -900.0), 1.0), "steady": battery.loaded(full, -900.0),\n'
                '    "taken": bused.replayed(np.full(1000, 2000.0), 0.5), "sag": battery.loaded(half, 2000.0),\n'
                '    "dyn_sag": dyn_sag, "strings": battery.STRINGS, "limits": bused.limits(),\n'
                '    "library": [min(r["volts"] for r in rows.values()), min(r["trip_v"] for r in rows.values())]}))')
    r.check('with no power taken the bus rests where the pack does, no cell charged',
            'still' in got and max(abs(got['still'][0] - got['full']), abs(got['still'][1] - got['full'])) < 1e-9
            and abs(got['still'][2]) < 1e-9, got)
    r.check('braked into for a second, the bus settles where the pack alone stands, a cell charged with its share',
            'braked' in got and abs(got['braked'][0] - got['steady']) < 0.05
            and abs(got['braked'][2] * got['strings'] * got['steady'] / 900.0 - 1.0) < 0.02, got)
    r.check('taken from for a second, polarization deepens the sag past ohmic R0 and matches battery.drawn',
            'taken' in got and got['taken'][1] < got['sag'] and abs(got['taken'][1] - got['dyn_sag']) < 0.02, got)
    r.check("the boards' limits are the library's: where their protection cuts in stands over what they run at",
            got.get('limits') == got.get('library') and got['limits'][1] > got['limits'][0], got)


#: Two links braked alike by the trunk's drives, one stepped in C (`dclink.compiled`), one in python, their bits
#: compared each step: a world's link meets its bleed on a landing's transient alone, at the onset's edge.
LINK_TWIN = '\n'.join((
    'import numpy as np',
    'from machine.body import dclink, figure',
    'n, dt = len(figure.JOINTS), 0.001',
    'vadr, trunk = np.arange(n), [figure.JOINTS.index(j) for s in figure.SEGMENTS if s[0] == "torso" for j, *_r in s[2]]',
    'c, links, apart = dclink.compiled(), [dclink.laid(), dclink.laid()], 0',
    'c.wait(dclink.laid(), np.zeros(n), np.zeros(n), vadr, dt)',
    'for k in range(3000):',
    '    tau, speed = np.zeros(n), np.zeros(n)',
    '    if 500 <= k < 2500:',
    '        tau[trunk], speed[trunk] = -30.0, 30.0',
    '    for link, step in zip(links, (c, dclink.step)):',
    '        step(link, tau, speed, vadr, dt)',
    '    apart += any(np.asarray(links[0][m]).tobytes() != np.asarray(links[1][m]).tobytes() for m in links[0])',
    'print(json.dumps({"apart": apart, "in_c": c.c is not None, "peak": float(links[0]["peak"]),',
    '    "bled": float(links[0]["bled"]), "onset": dclink.ONSET_V, "clamp": dclink.CLAMP_V}))'))
#: Two of the build's worlds laid alike, their setpoints swung alike a pass at a time as `test_tick` swings them -
#: one's steps in C, the other's in python -, their links' bits compared at every pass.
TWIN = '\n'.join((
    'import math, numpy as np',
    'from machine.body import battery, dclink, figure',
    'from machine.world import physics',
    'physics.ROOM, physics.CAMERA, physics.SIGHT = 0.0, 0.0, 0.0',
    'clock, worlds = [0.0], [physics.World(), physics.World()]',
    'for w in worlds:',
    '    w.reset(figure.stand(), where=(0.0, figure.standing(), 0.0), turn=figure.rested(1.0, 0.0))',
    '    w.clock = lambda: clock[0]',
    'a, b = worlds',
    'b.in_c, base, apart = False, a.target.copy(), 0',
    'for k in range(1500):',
    '    clock[0] = (k + 1) * physics.STEP_S',
    '    for w in worlds:',
    '        w.target[:] = base + 0.08 * math.sin(2.0 * math.pi * 1.3 * clock[0])',
    '        w.advance()',
    '    apart += any(a.link[n].tobytes() != b.link[n].tobytes() for n in ("v", "peak", "bled", "id", "left", '
    '"v_rc1", "v_rc2", "v_hyst", "temp_c", "r_eff", "i_pack", "v_tap", "v_board", "v_bulk", "v_damp", '
    '"i_in", "v_min", "v_max", "cable_w", "cable_j", "board_w", "board_j", "cm_v", "i_limb", "i_seg"))',
    'print(json.dumps({"apart": apart, "in_c": a._steps is not None, "left": float(a.link["left"]),',
    '    "charged": battery.CHARGED, "peak": float(a.link["peak"]), "bled": float(a.link["bled"]),',
    '    "onset": dclink.ONSET_V, "clamp": dclink.CLAMP_V, "pieces": len(a.link["knot"])}))'))


def test_full_is_where_the_bms_stops_the_charge(r):
    """A pack's `charge_v` is what its BMS calls full: charged, the pack rests there, under its cells' curve's top;
    the curve read the other way and its pieces as the link sums them are the curve's own; a pack that states
    none, or names no cell, is charged to the whole of its charge."""
    got = _told('from machine.body import battery, mechatronics\n'
                'p, c = mechatronics.robot()["pack"], battery.CURVE\n'
                'foot, knot, span, slope = battery.pieces()\n'
                'summed = lambda left: foot + sum(s * min(max(left - k, 0.0), w) for k, w, s in zip(knot, span, slope))\n'
                'marks = [0.0, 0.01, 0.137, 0.5, 0.829, 0.97, 1.0]\n'
                'print(json.dumps({"charge_v": p["charge_v"], "rests": battery.rest_volts(battery.CHARGED),\n'
                '    "charged": battery.CHARGED, "pack": battery.pack()["left"], "top": battery.rest_volts(1.0),\n'
                '    "back": max(abs(battery.share_at(battery.rest_volts(m)) - m) for m in marks),\n'
                '    "pieces": [len(knot), len(c) - 1, max(abs(summed(m) - battery.rest_volts(m)) for m in marks)],\n'
                '    "wh": [battery.energy(0.0, 1.0), battery.WH, battery.energy(0.2, 0.5) + battery.energy(0.5, 0.8),\n'
                '           battery.energy(0.2, 0.8), battery.energy(0.0, battery.CHARGED)]}))')
    r.check('charged, the pack rests at the volts its BMS stops its charge at, under its curve\'s top, and a pack is laid so',
            'rests' in got and abs(got['rests'] - got['charge_v']) < 1e-9 and got['charge_v'] < got['top']
            and 0.0 < got['charged'] < 1.0 and got['pack'] == got['charged'], got)
    r.check('the curve read the other way gives its share back; its pieces summed are its rest volts',
            'back' in got and got['back'] < 1e-12 and got['pieces'][0] == got['pieces'][1] and got['pieces'][2] < 1e-9, got)
    r.check('under the whole curve the pack holds its energy, two spans what their sum does, less of it as charged',
            'wh' in got and abs(got['wh'][0] - got['wh'][1]) < 1e-9 and abs(got['wh'][2] - got['wh'][3]) < 1e-9
            and got['wh'][4] < got['wh'][1], got)
    bare = _told('from machine.body import battery, dclink, drives\n'
                 'link = dclink.laid()\n'
                 'print(json.dumps({"charged": battery.CHARGED, "rest": [dclink.REST_V, drives.PACK_V, float(link["v"])],\n'
                 '    "left": float(link["left"]), "per": dclink.PER_AS, "slope": link["slope"].tolist()}))', robot=STOCK)
    r.check('a pack that names no cell is charged whole and rests at its least volts: one flat piece, no charge taken',
            bare.get('charged') == 1.0 and bare['rest'] == [bare['rest'][1]] * 3 and bare['left'] == 1.0
            and bare['per'] == 0.0 and bare['slope'] == [0.0], bare)


def test_the_link_rests_as_charged_and_its_charge_goes_with_its_amps(r):
    """The DC link on a pack of named cells: laid at its rest volts as charged, its bleed between them and its
    boards' ceiling; stepped with nothing asked of its drives it sags by its boards' own draw and the charge left
    goes with its amps; braked into, its bus stands over its rest and its charge comes back."""
    got = _told('import numpy as np\n'
                'from machine.body import battery, dclink, figure\n'
                'from tools.sim import bused\n'
                'n, dt, link = len(figure.JOINTS), 0.001, dclink.laid()\n'
                'laid = [float(link["v"]), dclink.REST_V, float(link["left"]), battery.CHARGED]\n'
                'tau, speed, vadr = np.zeros(n), np.zeros(n), np.arange(n)\n'
                'for _ in range(2000):\n'
                '    dclink.step(link, tau, speed, vadr, dt)\n'
                'idle, took = float(link["v"]), float(link["left"])\n'
                'emf = battery.rest_volts(took) - float(link["v_rc1"]) - float(link["v_rc2"]) - float(link["v_hyst"])\n'
                'p_tot = (float(np.sum(link["house_j"] + link["sw_a"] * link["v_board"]))\n'
                '         + float(link["cable_w"]) + float(link["board_w"]))\n'
                'dyn_sag = battery.loaded(emf, p_tot, float(link["r_eff"]))\n'
                'j = figure.JOINTS.index(dclink.DRIVEN[0])\n'
                'tau[j], speed[j] = -30.0, 30.0\n'
                'for _ in range(2000):\n'
                '    dclink.step(link, tau, speed, vadr, dt)\n'
                'print(json.dumps({"laid": laid, "idle": idle, "took": took, "house": float(link["house_w"]),\n'
                '    "sag": battery.loaded(battery.rest_volts(took), float(link["house_w"])), "dyn_sag": dyn_sag,\n'
                '    "ah": battery.AH, "ohm": battery.OHM, "braked": float(link["v"]), "back": float(link["left"]),\n'
                '    "bleed": [dclink.ONSET_V, dclink.CLAMP_V], "limits": bused.limits()}))')
    r.check("laid, the link stands at its pack's rest volts as charged, its bleed's onset and clamp between them and its boards' ceiling",
            'laid' in got and got['laid'][0] == got['laid'][1] and got['laid'][2] == got['laid'][3]
            and got['laid'][1] < got['bleed'][0] < got['bleed'][1] <= got['limits'][0] < got['limits'][1], got)
    r.check("two seconds of its boards' own draw polarize the pack past static R0 and match its dynamic Thevenin bus",
            'idle' in got and got['idle'] < got['sag'] and abs(got['idle'] - got['dyn_sag']) < 1e-3
            and abs((got['laid'][2] - got['took']) * 3600.0 * got['ah'] / (2.0 * got['house'] / got['idle']) - 1.0) < 0.01, got)
    r.check('braked into, its bus stands over its rest volts and its charge comes back',
            'braked' in got and got['braked'] > got['laid'][1] and got['took'] < got['back'], got)
    twin = _told(TWIN)
    r.check("the link's step in C is its step in python on the study's curve, bit for bit: its charge taken",
            twin.get('apart') == 0 and twin['in_c'] and twin['left'] < twin['charged'] and twin['pieces'] > 1, twin)
    bled = _told(LINK_TWIN)
    r.check("braked, the link's step in C bleeds as its step in python, bit for bit, past its onset and within its clamp",
            bled.get('apart') == 0 and bled['in_c'] and bled['onset'] < bled['peak'] <= bled['clamp'] and bled['bled'] > 0.0,
            bled)


def test_realistic_battery_polarization_hysteresis_thermal_and_impedance(r):
    """2-RC polarization sags under load and relaxes exponentially at zero load; OCV hysteresis retains direction
    memory; self-heating warms the pack; Arrhenius cold temperature and low SoC raise internal resistance."""
    got = _told('from machine.body import battery\n'
                'c = battery.pack(0.6)\n'
                'for _ in range(200):\n'
                '    v_load = battery.drawn(c, 1500.0, 0.1)\n'
                'static_v = battery.loaded(battery.rest_volts(c["left"]), 1500.0)\n'
                'rc1_load, rc2_load, h_dis, t_hot = c["v_rc1"], c["v_rc2"], c["v_hyst"], c["temp_c"]\n'
                'v_rest0 = battery.drawn(c, 0.0, 0.01)\n'
                'for _ in range(600):\n'
                '    v_rest1 = battery.drawn(c, 0.0, 0.1)\n'
                'rc1_rest, rc2_rest = c["v_rc1"], c["v_rc2"]\n'
                'for _ in range(400):\n'
                '    battery.drawn(c, -800.0, 0.1)\n'
                'h_chg = c["v_hyst"]\n'
                'r_nom = battery.resistance(0.5, 25.0)\n'
                'r_cold = battery.resistance(0.5, 0.0)\n'
                'r_warm = battery.resistance(0.5, 45.0)\n'
                'r_low = battery.resistance(0.05, 25.0)\n'
                'print(json.dumps({"v_load": v_load, "static_v": static_v, "rc1": [rc1_load, rc1_rest],\n'
                '    "rc2": [rc2_load, rc2_rest], "v_rest": [v_rest0, v_rest1], "hyst": [h_dis, h_chg, battery.HYST_V],\n'
                '    "temp": [battery.AMBIENT_C, t_hot], "r": [r_nom, battery.OHM, r_cold, r_warm, r_low]}))')
    r.check('2-RC polarization deepens load sag and rebounds during zero-load relaxation',
            'v_load' in got and got['v_load'] < got['static_v'] and got['rc1'][0] > got['rc1'][1] > 0.0
            and got['rc2'][0] > got['rc2'][1] > 0.0 and got['v_rest'][1] > got['v_rest'][0], got)
    r.check('OCV hysteresis tracks discharge/charge direction within +/- HYST_V and self-heating warms the pack',
            'hyst' in got and 0.0 < got['hyst'][0] <= got['hyst'][2] and -got['hyst'][2] <= got['hyst'][1] < 0.0
            and got['temp'][1] > got['temp'][0], got)
    r.check('Arrhenius temperature and low-SoC knee scale resistance physically around nominal OHM',
            'r' in got and abs(got['r'][0] - got['r'][1]) < 1e-12 and got['r'][2] > 1.8 * got['r'][0]
            and got['r'][3] < got['r'][0] and got['r'][4] > 1.3 * got['r'][0], got)


def test_a_pack_laid_as_built_is_a_brick_of_its_cells_at_its_mount(r):
    """`tools.render.pack_laid` on the study, whose `[pack]` states its lay: its cells' size is their kind's name's,
    the brick holds every cell in whole rows, a wall and a holder round them, and its middle is where the robot's
    model carries the pack's mass (`machine.body.build`); the stock, whose pack is not laid as built, has none."""
    code = ('from machine.body import build, mechatronics\nfrom tools.render import pack_laid as p\n'
            'lay, pack = p.laid(), mechatronics.robot()["pack"]\n'
            'print(json.dumps({"lay": lay, "cell": p.cell(), "n": pack["series"] * pack["parallel"],\n'
            '    "held": [list(at) for _kg, at in build._PACK_HOLDS], "scale": build.SCALE}))')
    got, none = _told(code), _told(code, STOCK)
    lay, (wide, long_) = got.get('lay') or {}, got.get('cell') or (0.0, 0.0)
    box, (along, up, deep) = lay.get('box') or (0.0, 0.0, 0.0), lay.get('lay') or (0, 0, 0)
    r.check("a 21700's size is its name's, and the brick holds every cell in whole rows",
            (wide, long_) == (0.021, 0.07) and lay.get('cells') == got.get('n') == along * up * deep, got)
    r.check('the brick is its cells with a holder over their ends and a wall round them, no more',
            along * long_ < box[0] < along * long_ + 0.03 and up * wide < box[1] < up * wide + 0.02
            and deep * wide < box[2] < deep * wide + 0.02, box)
    r.check("the brick's middle is where the model carries the pack's mass",
            [[round(v * got.get('scale', 1.0), 9) for v in at] for at in lay.get('at', [])]
            == [[round(v, 9) for v in at] for at in got.get('held', [[]])], (lay.get('at'), got.get('held')))
    r.check('a build whose pack states no lay has no pack laid', 'lay' in none and none['lay'] is None, none)


ROSTER = (test_a_pack_that_names_its_cell_is_that_cell, test_a_cells_rest_volts_follow_its_curve,
          test_the_bus_sags_taken_from_and_rises_braked_into, test_a_scenes_power_is_replayed_on_the_pack,
          test_full_is_where_the_bms_stops_the_charge, test_the_link_rests_as_charged_and_its_charge_goes_with_its_amps,
          test_realistic_battery_polarization_hysteresis_thermal_and_impedance,
          test_a_pack_laid_as_built_is_a_brick_of_its_cells_at_its_mount)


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
