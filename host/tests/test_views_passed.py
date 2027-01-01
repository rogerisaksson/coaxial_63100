"""The leg's prints as they stand on it: what passes what, and what stands round a hole."""
import sys
from typing import Any

from tools.dev.focus import chosen
from views_clamps_kit import told_by
from views_kit import Report


def test_the_robots_levers_and_rods_pass_each_other(report):
    """The calf's drives stand where their levers and rods are laid (`knee_clamped.laid`: 'drop')."""
    told: Any = told_by(
        'from machine.body import drives\n'
        'from tools.render import foot_swung as fs, knee_clamped as kc, knee_mount as km, leaves, levered, trunk_laid as tl, trunk_levered as tv, trunk_rods as tr\n'
        'tilt = max(abs(float(leaves.frame(kind, p, r)[1][1] @ (fs.turned(p, r) @ np.array((1.0, 0.0, 0.0))))) for kind in leaves.KINDS\n'
        '           for p in drives.TRAVEL["ankle"] for r in drives.TRAVEL["ankle_roll"])\n'
        'from scipy.spatial import KDTree\n'
        '(lean, _r), (bow, _p) = tl.travel()\n'
        'place, way = (np.array(row) for row in tv.levered().passed)\n'
        'lever = 1e3 * km.points([(t, 0) for t in levered.drawn(tv.levered())], 0.0015)\n'
        'from machine.body import skeleton\n'
        'from tools.render import ankle_levered as al\n'
        'def slid(kind):\n'
        '    (tris, faces), pin = al.lever(kind), np.array(skeleton.rod("left_", kind)[2])\n'
        '    at = np.concatenate([tri for tri, _c in tris]); eye = np.abs(at[np.hypot(*(at - pin)[:, 1:].T) < 0.009][:, 0])\n'
        '    inner, outer = sorted(map(abs, faces))\n'
        '    return [1e3 * (float(eye.min()) - inner + leaves.PLAY_M), 1e3 * (outer + leaves.PLAY_M - float(eye.max()))]\n'
        'print(json.dumps({"flanges": [air for kind in leaves.KINDS for air in slid(kind)], "drop": 1e3 * kc.laid()["drop"], "tilt": float(np.degrees(np.arcsin(tilt))), "past": float(((lever - place) @ way)[lever[:, 0] < 64.0].max()), "air": 1e3 * tv.LEAF_AIR_M}))')
    report.check('a lever\'s eye\'s flanges turn between its rod\'s fork\'s cheeks: %s mm of air' % told.get('flanges'), all(0.05 < air < 0.2 for air in told.get('flanges') or [0.0]), told)
    report.check('the calf\'s drives stand on their levers\' hubs: %.3f mm off' % told.get('drop', 9.0), abs(told.get('drop', 9.0)) < 0.01, told)
    report.check('a rod\'s end tilts %.1f degrees of its 31' % told.get('tilt', 90.0), 15.0 < told.get('tilt', 90.0) < 28.0, told)
    report.check('no part of the trunk\'s lever\'s ring comes within %.1f mm of its rod' % told.get('air', 0.0), told.get('past', 1.0) < 0.05 and told.get('air', 0.0) >= 1.0, told)


def test_the_chests_yokes_pass_the_pelviss(report):
    """`trunk_clamped`: the chest's yokes keep a millimetre off the pelvis's as it bows and leans."""
    told: Any = told_by(
        'from tools.render import knee_mount as km, trunk_clamped as tc, trunk_laid as tl, trunk_yokes as ty\n'
        'tree, yokes, (roll, pitch) = km.tree(km.points(tc._stood()["yoke"], 0.001)), ty.drawn(), tl.travel()\n'
        'moving = km.points([row for name in yokes if "yoke" in name for row in yokes[name]], 0.0014)\n'
        'print(json.dumps({"%.0f %.0f" % (r, p): 1e3 * float(tree.query(moving @ tl.turn(r, p)[1].T)[0].min()) for r in (*roll, 0.0) for p in (*pitch, 0.9 * pitch[1])}))')
    report.check('at so many deg of lean and bow so many mm: %s' % told, len(told) > 1 and min(told.values()) >= 1.0, told)


def test_a_rods_head_is_sturdy_round_its_holes(report):
    """`necked`: both the head's lower cheeks have 4 mm of print all round each of the joint's pins."""
    told: Any = told_by(
        'from tools.render import insided, leaves, necked\n'
        'head, fine = 1e3 * necked.drawn(), 0.5\n'
        'low = head.min(axis=(0, 1)) - 1.0\n'
        'cells = insided.within(head - low, fine, tuple(int(v) for v in np.ceil((head.max(axis=(0, 1)) - low) / fine) + 2))\n'
        'ways = np.arange(48) * np.pi / 24.0\n'
        'pin, planes = necked._pin(), necked.planes()\n'
        'def round_(back, up, out, r, lean=0.0):\n'
        '    up = up - lean * out\n'
        '    spots = np.stack([back + r * np.cos(ways), up + r * np.sin(ways), np.full(48, out)], axis=1)\n'
        '    return int(cells[tuple(((spots - low) / fine).astype(int).T)].sum())\n'
        'face = lambda k, up: planes[k][0] + planes[k][1] * up\n'
        'seat = necked._seat(necked.glue()); inner, outer = seat[1][1], seat[3][1]\n'
        'joint = [round_(*spot, out, 0.5 * necked.PIN_MM + 4.0) for spot in necked.PINS for out in (inner - 3.0, outer + 2.0)]\n'
        'fork = [round_(0.0, pin, 0.5 * (face(k, pin) + face(k + 2, pin)), 1e3 * leaves.BUSH_R + necked.glue() + 4.0, planes[0][1]) for k in (0, 1)]\n'
        'print(json.dumps({"joint": joint, "fork": fork}))')
    report.check('round each pin of the joint, of 48 places: %s' % told.get('joint'), told.get('joint') == [48] * 4, told)
    report.check('round the lever\'s pin in either cheek: %s' % told.get('fork'), told.get('fork') == [48] * 2, told)


def test_a_lever_turns_free_in_its_rods_head(report):
    """An ankle's rod's head (`necked`) turns on its lever's pin and on nothing else."""
    told: Any = told_by(
        'from machine.body import drives, skeleton\n'
        'from scipy import ndimage\n'
        'from tools.render import ankle_levered as al, insided, knee_mount as km, leaves, necked\n'
        'head, fine = 1e3 * necked.drawn(), 0.4\n'
        'low = head.min(axis=(0, 1)) - 1.0\n'
        'cells = insided.within(head - low, fine, tuple(int(v) for v in np.ceil((head.max(axis=(0, 1)) - low) / fine) + 2))\n'
        'ball = np.linalg.norm(np.stack(np.meshgrid(*[np.arange(-2, 3)] * 3)), axis=0) <= 2.0\n'
        'near = ndimage.binary_dilation(cells, ball)\n'
        'def met(kind):\n'
        '    pin, (at, ax, _span) = np.array(skeleton.rod("left_", kind)[2]), leaves.frame(kind)\n'
        '    arm = km.points(al.lever(kind)[0], 0.001) - pin\n'
        '    bed = 1e-3 * min(map(abs, al.levered(kind).faces))\n'
        '    free = (np.abs(np.abs(arm[:, 0] + pin[0]) - bed) > 6e-4) & (np.hypot(arm[:, 1], arm[:, 2]) > 9e-3)\n'
        '    out = np.hypot(arm[:, 1], arm[:, 2]) > 9e-3\n'
        '    rest, angles = np.arctan2(*(pin - at)[[2, 1]]), []\n'
        '    for pitch in np.linspace(*drives.TRAVEL["ankle"], 8):\n'
        '        for roll in drives.TRAVEL["ankle_roll"]:\n'
        '            up, _bend, ball, turn = leaves.ends(kind, pitch, roll)\n'
        '            angles.append(np.arctan2(up[2] - ball[2], up[1] - ball[1]) - rest + turn)\n'
        '    most = [0, 0]\n'
        '    for a in np.linspace(min(angles), max(angles), 12):\n'
        '        c, s = np.cos(a), np.sin(a)\n'
        '        spots = 1e3 * (np.stack([arm[:, 0], arm[:, 1] * c + arm[:, 2] * s, arm[:, 2] * c - arm[:, 1] * s], axis=1) + pin - at) @ ax.T\n'
        '        i = ((spots - low) / fine).astype(int); ok = ((i >= 0) & (i < cells.shape)).all(axis=1)\n'
        '        most = [max(was, int(grid[tuple(i[which].T)].sum())) for was, grid, which in zip(most, (cells, near), (ok & out, ok & free))]\n'
        '    return most, [round(float(np.degrees(v)), 1) for v in (min(angles), max(angles))]\n'
        'print(json.dumps({kind: met(kind) for kind in leaves.KINDS}))')
    for kind in ('ankle', 'ankle_roll'):
        most, span = told.get(kind) or ([1, 1], [0.0, 0.0])
        report.check('%s: from %.0f to %.0f deg %d places of the lever are in its rod\'s head and %d by it' % (kind, *span, *most), most == [0, 0] and span[1] - span[0] > 90.0, told)


def test_the_thighs_knuckle_holds_its_tube_inside_and_out(report):
    """`hip_knuckled`: a tube's pocket with air on both faces, print by every hole."""
    told: Any = told_by(
        'from tools.render import bodied, hip_knuckled as hk, hip_laid as hl, hip_thigh as ht, knee_loads as kl, prints\n'
        'at, (r, wall) = ht.knuckled(0.0), kl.tube("knee")\n'
        'solid = hk._solid(at)\n'
        'holds = lambda x, y, z: solid.isInside(cq.Vector(float(x), float(y), float(z)))\n'
        'turns, (x, z), middle = np.linspace(0.0, 2.0 * np.pi, 72, endpoint=False) + 0.01, at.tube, at.end - 0.9 * at.long\n'
        'ring = lambda q, y: [holds(x + q * np.cos(t), y, z + q * np.sin(t)) for t in turns]\n'
        'rib = [max(w for w in np.arange(0.1, 4.0, 0.1) if all(holds(x + 6.0 * a + s * w * b, y, z + 6.0 * b + s * w * a) for s in (-1, 1))) for a, b in ((1, 0), (0, 1)) for y in (middle,)]\n'
        'sleeves = [float(np.hypot(*np.subtract(p, q))) - 2.0 * at.sleeve[0] for i, p in enumerate(at.screws) for q in at.screws[:i]]\n'
        'tris, way = 1e3 * bodied.faces("thigh knuckle"), np.array(prints.piece("thigh knuckle")[1])\n'
        'high = tris @ way\n'
        'foot = tris[high.max(axis=1) < high.min() + 0.15].reshape(-1, 3)\n'
        'across = np.cross(way, (1.0, 0.0, 0.0))\n'
        'print(json.dumps({"air": [at.bore - r, r - wall - at.core], "open": sum(ring(r, middle) + ring(r - wall, middle)), "sleeve": sum(ring(at.bore + 1.0, middle)), "spigot": sum(ring(at.core - 1.0, middle)),\n'
        '                  "rib": 2.0 * min(rib), "sleeves": min(sleeves), "high": float(np.ptp(high)), "foot": [float(np.ptp(foot[:, 0])), float(np.ptp(foot @ across))]}))')
    report.check('the tube has air on either face: %s mm' % told.get('air'), min(told.get('air', [0.0])) >= 0.35 and told.get('open') == 0, told)
    report.check('a sleeve stands whole round it and a spigot in it', told.get('sleeve') == 72 and told.get('spigot') == 72, told)
    report.check("the spigot's ribs are %.1f mm" % told.get('rib', 0.0), told.get('rib', 0.0) >= 4.0, told)
    report.check('between two screws\' sleeves stand %.1f mm' % told.get('sleeves', 0.0), told.get('sleeves', 0.0) >= 2.4, told)
    report.check('its foot is half as broad as it is high: %s mm of %.0f' % (told.get('foot'), told.get('high', 0.0)), 2.0 * min(told.get('foot', [0.0])) >= told.get('high', 1e9), told)


def test_the_calfs_pipes_pass_its_roll_lever(report):
    """`knee_hose`: the knee's hose's pipes pass the roll drive's lever by a millimetre as it turns."""
    told: Any = told_by(
        'from machine.body import drives, skeleton\n'
        'from tools.render import ankle_levered as al, knee_hose as kh, knee_mount as km, leaves\n'
        'hub, pipes = np.array(skeleton.rod("left_", "ankle_roll")[1][1:]), km.points(kh._fitted()[2], 0.0012)\n'
        'lever, off = km.points(al.lever("ankle_roll")[0], 0.0015), pipes[:, 1:] - hub\n'
        'turns = [leaves.ends("ankle_roll", p, r)[3] for p in np.linspace(*drives.TRAVEL["ankle"], 7) for r in np.linspace(*drives.TRAVEL["ankle_roll"], 5)]\n'
        'tree, air = km.tree(lever), []\n'
        'for t in np.linspace(min(turns), max(turns), 25):\n'
        '    c, s = np.cos(t), np.sin(t)\n'
        '    air.append(float(tree.query(np.c_[pipes[:, 0], off @ np.array([[c, -s], [s, c]]).T + hub])[0].min()))\n'
        'print(json.dumps({"air": 1e3 * min(air), "turns": [float(np.degrees(min(turns))), float(np.degrees(max(turns)))]}))')
    report.check('%.1f mm off it' % told.get('air', 0.0), told.get('air', 0.0) >= 1.0, told)


def test_a_covers_screws_stand_in_whole_print(report):
    """`ankle_covered`: 3 mm of its clamp's print all round each insert of a cover."""
    told: Any = told_by(
        'from machine.body import drives, mechatronics, skeleton\n'
        'from tools.render import ankle_covered as ac, ankle_levered as al, bodied, insided, knee_mount as km, leaves\n'
        'far, fine, ways = 0.5 * mechatronics.materials()["fasteners"][ac.SCREW][1] + 3.0, 0.4, np.arange(60) * np.pi / 30.0\n'
        'ring = ((far + 1.0 + far * np.stack([np.cos(ways), np.sin(ways)])) / fine).astype(int)\n'
        'def whole(kind, name):\n'
        '    (spots, face, way), tris, out = ac.stands(kind), 1e3 * bodied.faces(name), []\n'
        '    for y, z in spots:\n'
        '        low = np.array((1e3 * face - (5.0 if way > 0.0 else 0.0), 1e3 * y - far - 1.0, 1e3 * z - far - 1.0))\n'
        '        cells = insided.within(tris - low, fine, (12, *[int((2.0 * far + 2.0) / fine) + 1] * 2))\n'
        '        out.append(int(cells[3:9][:, ring[0], ring[1]].sum()))\n'
        '    return out\n'
        'def air(kind):\n'
        '    _seg, hub, pin, _bend, _ball = skeleton.rod("left_", kind)\n'
        '    (arm, faces), hub, least = al.lever(kind), np.array(hub[1:]), []\n'
        '    arm, tree = km.points(arm, 0.0015), km.tree(km.points([row for row in ac.covers() if pin[0] * row[0][:, 0].mean() > 0.0], 0.001))\n'
        '    for p in np.linspace(*drives.TRAVEL["ankle"], 9):\n'
        '        for r in drives.TRAVEL["ankle_roll"]:\n'
        '            t = leaves.ends(kind, p, r)[3]; c, s = np.cos(t), np.sin(t)\n'
        '            swung = np.c_[arm[:, 0], (arm[:, 1:] - hub) @ np.array([[c, -s], [s, c]]).T + hub]\n'
        '            least += [float(tree.query(q)[0].min()) for q in (swung, *(km.points(part, 0.0015) for part in leaves.laid(kind, p, r, faces) if part))]\n'
        '    return 1e3 * min(least)\n'
        'print(json.dumps({"whole": [whole("ankle", "multi-clamp"), whole("ankle_roll", "collar")], "air": [air(kind) for kind in leaves.KINDS]}))')
    report.check('of 360 places round each screw so many are print: %s' % told.get('whole'), told.get('whole') == [[360] * 3] * 2, told)
    report.check('they keep %s mm off their levers and rods' % told.get('air'), min(told.get('air') or [0.0]) >= 1.0, told)


def test_a_clamps_screws_bear_on_whole_print(report):
    """`pinched`: no air under a clamp's washer, and 3 mm of print all round its insert."""
    told: Any = told_by(
        'from tools.render import bodied, clamps, insided, pinched\n'
        'fine, ways = 0.25, np.arange(48) * np.pi / 24.0\n'
        'def air(name):\n'
        '    tris, out = 1e3 * bodied.faces(name), []\n'
        '    for ears in [clamp.ears for clamp in clamps.of(name)]:\n'
        '        got, run, low, (along, up, _across) = pinched._bought(ears), pinched.line(ears), pinched.seat(), pinched.ways(ears)\n'
        '        rings = [(low - 0.5, r) for r in np.linspace(0.5 * got.hole + 0.6, got.washer - 0.2, 4)] + [(0.5 - low, 0.5 * got.bore - 0.1)]\n'
        '        rings += [(-low - deep, 0.5 * got.bore + 3.0) for deep in np.linspace(0.6, got.long - 0.6, 5)]\n'
        '        for x in pinched.places(ears):\n'
        '            spots = np.concatenate([pinched.at(ears, x, run, a) + r * (np.outer(np.cos(ways), along) + np.outer(np.sin(ways), up)) for a, r in rings])\n'
        '            corner = spots.min(axis=0) - 1.0\n'
        '            cells = insided.within(tris - corner, fine, tuple(int(n) for n in np.ceil((np.ptp(spots, axis=0) + 2.0) / fine)))\n'
        '            out.append(int((~cells[tuple(((spots - corner) / fine).astype(int).T)]).sum()))\n'
        '    return out\n'
        'print(json.dumps({name: air(name) for name in clamps.PRINTS}))')
    report.check('of 480 places round each screw so many are air: %s' % told, len(told) > 1 and not any(sum(row) for row in told.values()), told)


ROSTER = (test_the_robots_levers_and_rods_pass_each_other, test_the_chests_yokes_pass_the_pelviss,
          test_a_rods_head_is_sturdy_round_its_holes, test_a_lever_turns_free_in_its_rods_head,
          test_the_thighs_knuckle_holds_its_tube_inside_and_out,
          test_the_calfs_pipes_pass_its_roll_lever, test_a_covers_screws_stand_in_whole_print,
          test_a_clamps_screws_bear_on_whole_print)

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
