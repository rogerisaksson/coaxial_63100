"""The robot's parametric mechanical head and expressive face (`tools.render.face_built`)."""
import os
import sys
from typing import Any

from tools.dev.focus import chosen
from views_kit import Report

#: Coaxial humanoid build verified in an isolated subprocess per check.
BUILD = 'gynoid_mesomorph_medium_coax'


def _told(code):
    """Run `code` in an isolated subprocess with `COAXIAL_ROBOT=BUILD` and parse its trailing JSON line."""
    import json
    import subprocess
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host, COAXIAL_ROBOT=BUILD)
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json; ' + code],
                         cwd=host, capture_output=True, text=True, env=env)
    return json.loads(run.stdout.strip().splitlines()[-1]) if run.returncode == 0 else {'failed': run.stderr[-500:]}


def test_the_mechanical_face_clears_plates_gimbals_and_neck(report):
    """Verify ovoid cranium, stereo gimbals, flush ear mics, expression linkages, C1 neck clearance and manifolds."""
    got: Any = _told(
        'import numpy as np; '
        'from machine.eyes import gimbal, stereo; '
        'from tools.render import face_built as f; '
        'chk = f.checked(); '
        'neu = f.head_parts(**f.PRESETS["neutral"], plates=True); '
        'spk = f.head_parts(**f.PRESETS["speaking"], plates=True); '
        'smi = f.head_parts(**f.PRESETS["smile"], plates=True); '
        'cur = f.head_parts(**f.PRESETS["curious"], plates=True); '
        'foc = f.head_parts(**f.PRESETS["focused"], plates=True); '
        'bare = f.head_parts(**f.PRESETS["curious"], plates=False); '
        'chin_dy = abs(float(np.vstack([t for t, _ in neu["oled_bezel"]])[:, 1].min() '
        '                    - np.vstack([t for t, _ in spk["oled_bezel"]])[:, 1].min())); '
        'oled_open_dy = float((np.vstack([t for t, _ in spk["oled_mouth_graphic"]])[:, 1].max() '
        '                      - np.vstack([t for t, _ in spk["oled_mouth_graphic"]])[:, 1].min()) '
        '                     - (np.vstack([t for t, _ in neu["oled_mouth_graphic"]])[:, 1].max() '
        '                        - np.vstack([t for t, _ in neu["oled_mouth_graphic"]])[:, 1].min())); '
        'oled_smile_dy = float(np.vstack([t for t, _ in smi["oled_mouth_graphic"]])[:, 1].max() '
        '                      - np.vstack([t for t, _ in neu["oled_mouth_graphic"]])[:, 1].max()); '
        'brow_span = float(np.vstack([t for t, _ in cur["left_brow"]])[:, 1].mean() '
        '                  - np.vstack([t for t, _ in foc["left_brow"]])[:, 1].mean()); '
        'ear_x = float(np.vstack([t for t, _ in neu["left_ear_mic"]])[:, 0].max()); '
        'cranium_x = float(np.vstack([t for t, _ in neu["left_temporal"]])[:, 0].max()); '
        'face_x = float(np.vstack([t for t, _ in neu["left_maxilla"]])[:, 0].max()); '
        'pos, nrm, uv, mat, idx = f.lit_mesh(f.posed("neutral")); '
        'from coaxial.graphics import lit; '
        'from tools.render import clips, face_audit as fa, face_contours as fcon, face_cranium as fc, face_facets as ff, face_honeycomb as fh, face_invariants as fi, face_laid as fl, face_prints as fp, robot_worn as rw, solids; '
        'pans, spots = fp.assembled_panels(screw_free=True); '
        'm2_open = solids.printable([1e3 * t for t, _ in fc.standard_torx_screw("M2")])["open"]; '
        'm3_open = solids.printable([1e3 * t for t, _ in fc.standard_torx_screw("M3")])["open"]; '
        'eo_pts = 1e3 * np.vstack([t for t, _ in f.eye_oled_local()]); '
        'eo_rxy = np.hypot(eo_pts[:, 0], eo_pts[:, 1]); '
        'eo_open = solids.printable([1e3 * t for t, _ in f.eye_oled_local()])["open"]; '
        'nh_keys = sorted(k for k in fc.neck_hull_panels() if k.startswith("neck_conduit")); '
        'seam_dz = max(abs(fl._eval_wing_z(48.0, 176.0) - fl._eval_brow_z(48.0, 174.0)), '
        '              abs(fl._eval_brow_z(48.0, 150.0) - fl._eval_ocheek_z(48.0, 148.0))); '
        'ma = fa.mesh_and_seam_audit(); '
        'gi = fi.geometric_invariants_audit(); '
        'fm = fi.form_invariants_audit(); '
        'audit_ok = (callable(fa.audit_discrepancies) and seam_dz <= 1.5 and len(fc.temple_prof_loop()) >= 12 '
        '            and bool(fm["all_form_ok"]) '
        '            and ma["porcelain_flipped_nrm"] <= 32 and ma["porcelain_sliver_tris"] <= 32 '
        # robot_face_1's tiara-crown gap (front 26, side 21, 3/4 23 px) is 5.6-7.2 mm on this audit
        '            and 5.6 <= ma["tiara_crown_gap_mm"] <= 7.2 and ma["occipital_crown_step_mm"] <= 3.5 '
        '            and ma["icheek_nose_step_mm"] <= 1.5 '
        '            and ma["medial_eye_z_gap_mm"] <= 4.0 and ma["medial_eye_x_gap_mm"] <= 0.10 '
        '            and ma["eye_oled_sphericity_mm"] <= 0.50 and ma["nose_brow_glabella_step_mm"] <= 2.50 '
        '            and ma["nose_nasion_bulge_mm"] <= 0.80 '
        '            and ma["nose_bridge_sag_mm"] >= -0.60 and 35.0 <= ma["nose_columella_deg"] <= 47.0 '
        '            and ma["nostril_min_rx_px"] >= 13.0 and ma["nostril_min_ry_px"] >= 8.0 '
        '            and ma["nostril_arch_ok"] and ma["nostril_fn"] >= 28 '
        '            and ma["jaw_chin_3d_gap_mm"] <= 2.2 '
        '            and (fc.eval_temple_abs_x(166.5, -17.5) - fc.eval_temple_abs_x(191.5, -17.5)) >= 4.5); '
        'geom_ok = (gi["crown_willmore_max"] <= 0.40 and gi["crown_max_asp"] <= 20.0 '
        '           and gi["crown_saddle_max"] <= 1.0 and gi["front_max_asp"] <= 50.0 '
        '           and gi["forehead_saddle_pct"] <= 8.0 and gi["cheek_saddle_pct"] <= 18.0 '
        '           and gi["seam_med_max_mm"] <= 0.70 and gi["fib_alpha_min"] >= 1.25 '
        '           and gi["fib_hf_max_1e4"] <= 18.0 and gi["darboux_occ_j"] <= 0.05 '
        '           and gi["darboux_mastoid_j"] <= 0.05 and gi["darboux_gaze_j"] <= 0.15 '
        '           and bool(gi["main_seq_ok"])); '
        'pan_open = sum(solids.printable([1e3 * t for t, _ in ts])["open"] for ts, _ in pans.values()); '
        'm2_qty = sum(1 for _, _, s in spots if s == "M2"); '
        'm3_qty = sum(1 for _, _, s in spots if s == "M3"); '
        'nca = np.asarray([c for _t, c in rw.neck_skin()], np.uint32); '
        'ntm = rw._part_mat("neck skin", nca); '
        'smask = (nca == fh.SHELL_CF).all(1); '
        'ssoft = int((smask & ((ntm & lit.HARD) == 0)).sum()); '
        'dhard = int((~smask & ((ntm & lit.HARD) != 0)).sum()); '
        'print(json.dumps({"chk": chk, "chin_mm": round(1e3 * chin_dy, 3), '
        '"oled_open_mm": round(1e3 * oled_open_dy, 2), "oled_smile_mm": round(1e3 * oled_smile_dy, 2), '
        '"brow_mm": round(1e3 * brow_span, 2), '
        '"ear_mm": round(1e3 * ear_x, 2), "cranium_mm": round(1e3 * cranium_x, 2), '
        '"face_mm": round(1e3 * face_x, 2), "bare_keys": sorted(bare.keys()), '
        '"verts": int(len(pos)), "tris": int(len(idx)), "target_b_mm": round(1e3 * stereo.BASELINE_M, 2), '
        '"shell_n": int(smask.sum()), "shell_soft": ssoft, "dark_hard": dhard, '
        '"pan_n": len(pans), "pan_open": pan_open, "eo_open": eo_open, '
        '"eo_hole_mm": round(float(eo_rxy.min()), 2), "eo_outer_mm": round(float(eo_rxy.max()), 2), '
        '"nh_keys": nh_keys, "audit_ok": audit_ok, "geom_ok": geom_ok, "gi": gi, "fm": fm, "m2_open": m2_open, "m3_open": m3_open, '
        '"m2_qty": m2_qty, "m3_qty": m3_qty}))'
    )
    chk: Any = got.get('chk') or {}
    report.check('face_built.checked passes with zero plate, gimbal, mount and C1 neck crossings',
                 bool(chk.get('ok')) and chk.get('neck_cross') == 0 and chk.get('mount_cross') == 0
                 and chk.get('lid_shut_cross') == 0 and sum((chk.get('preset_cross') or {'x': 1}).values()) == 0,
                 got.get('failed') or chk)
    report.check('stereo camera gimbals match the 64 mm build stereo baseline and open-edge count stays zero',
                 abs((chk.get('baseline_mm') or 0.0) - (got.get('target_b_mm') or 64.0)) < 1.0
                 and abs((got.get('target_b_mm') or 0.0) - 64.0) < 0.5
                 and 'inner_liner' in (chk.get('open_edges') or {})
                 and sum((chk.get('open_edges') or {'x': 1}).values()) == 0,
                 (chk.get('baseline_mm'), got.get('target_b_mm'), chk.get('open_edges')))
    report.check('robot_worn.lit_mesh applies lit.HARD to every SHELL_CF clavicle gorget triangle only',
                 (got.get('shell_n') or 0) > 0 and got.get('shell_soft') == 0 and got.get('dark_hard') == 0,
                 (got.get('shell_n'), got.get('shell_soft'), got.get('dark_hard')))
    report.check('IPD-calibrated cranium, facial porcelain mask and ear housings match robot_face_1 targets',
                 220.0 <= (chk.get('crown_mm') or 0.0) <= 229.0
                 and 84.0 <= (got.get('cranium_mm') or 0.0) <= 89.5
                 and 74.0 <= (got.get('face_mm') or 0.0) <= 82.0
                 and 86.0 <= (got.get('ear_mm') or 0.0) <= 91.5
                 and {'chassis', 'gaze_servos', 'gaze_linkages', 'brow_servos', 'lid_servos',
                      'oled_driver_pcb'} <= set(got.get('bare_keys') or ()),
                 (chk.get('crown_mm'), got.get('cranium_mm'), got.get('face_mm'), got.get('ear_mm')))
    report.check('fixed curved OLED bezel stays stationary while 2D OLED mouth graphic and brows animate across presets',
                 (got.get('chin_mm') if got.get('chin_mm') is not None else 9.0) == 0.0
                 and (got.get('oled_open_mm') or 0.0) >= 3.0
                 and (got.get('oled_smile_mm') or 0.0) >= 1.8
                 and (got.get('brow_mm') or 0.0) >= 3.5 and (got.get('tris') or 0) >= 4000,
                 (got.get('chin_mm'), got.get('oled_open_mm'), got.get('oled_smile_mm'), got.get('brow_mm'), got.get('tris')))
    report.check('screw-free panels, curved eye OLED displays and standalone M2/M3 Torx screws stay 100% watertight',
                 (got.get('pan_n') or 0) >= 85 and got.get('pan_open') == 0 and got.get('eo_open') == 0
                 and 2.4 <= (got.get('eo_hole_mm') or 0.0) <= 3.2 and 12.5 <= (got.get('eo_outer_mm') or 0.0) <= 16.5
                 and len(got.get('nh_keys') or ()) == 3 and bool(got.get('audit_ok'))
                 and got.get('m2_open') == 0 and got.get('m3_open') == 0
                 and (got.get('m2_qty') or 0) >= 80 and got.get('m3_qty') == 2,
                 (got.get('pan_n'), got.get('pan_open'), got.get('eo_open'), got.get('eo_hole_mm'), got.get('eo_outer_mm'), got.get('audit_ok')))
    report.check('crown Willmore fairness, convex saddle bounds, sub-mm 3D facial seams and 16-view Fibonacci FFT hold',
                 bool(got.get('geom_ok')), got.get('gi'))
    report.check('all nine historical facial form-invariant families (tiara, temple, jaw, nose, nostrils, orbit, screws) hold',
                 bool((got.get('fm') or {}).get('all_form_ok')), got.get('fm'))


def test_terminal_ux_renders_coaxial_mechatronics_and_face(report):
    """The terminal UX and stand render the coaxial build's clamped drives, leaf linkages and face."""
    import numpy as np
    from coaxial.graphics import gynoid, likeness
    from machine.body import figure, mechatronics
    if mechatronics.ROBOT == mechatronics.BASE:
        return
    shell = gynoid.body(dressed=False, see=None, like=likeness.FOUND, plates=True, own_head=True, built=True)
    bare = gynoid.body(dressed=False, see='mechanism', own_head=True, built=True)
    dressed = gynoid.body(dressed=True, see=None, like=likeness.FOUND, own_head=True, built=True)
    s_names, b_names, d_names = ({p[0] for p in who.parts} for who in (shell, bare, dressed))
    wanted = {'mecha_head', 'mecha_neck', 'coax_trunk_pelvis', 'coax_trunk_chest', 'coax_left_pectoral',
              'coax_left_shoulder', 'coax_left_elbow_stator', 'coax_left_hip_yaw', 'coax_left_shank',
              'coaxrod_left_ankle', 'coaxrod_left_ankle_roll', 'coaxrod_spine', 'drive_left_ankle',
              'drive_left_elbow'}
    pose = {'spine': 18.0, 'spine_roll': 8.0, 'left_shoulder': 35.0, 'left_elbow': 55.0,
            'left_hip': -40.0, 'left_knee': 65.0, 'left_ankle': -22.0, 'left_ankle_roll': 9.0}
    pos_s, nrm_s = shell.pose(pose)
    pos_b, nrm_b = bare.pose(pose)
    pos_d, _nrm_d = dressed.pose(pose)
    lines = gynoid.render(figure.stand(), 60, 24, dressed=False, like=likeness.FOUND, own_head=True, built=True)
    report.check('shell, mechanism and dressed UX bodies carry coaxial clamped drives, leaves and posed vertices',
                 wanted <= s_names and {'mecha_head', 'mecha_neck'} <= d_names
                 and {'coax_neck_nod', 'coax_head_turn'} <= b_names
                 and np.isfinite(pos_s).all() and np.isfinite(nrm_s).all()
                 and np.isfinite(pos_b).all() and np.isfinite(nrm_b).all()
                 and np.isfinite(pos_d).all() and len(lines) == 24,
                 (len(shell.index), len(bare.index), len(dressed.index)))
    from coaxial.graphics import mecha_links
    placed = dict(zip([p[0] for p in bare.parts], bare._frames(pose, ((0.0, 0.0, 0.0), np.eye(3)))))
    held, rods = mecha_links.swung(placed), mecha_links.linked()
    slack = max(abs(float(np.linalg.norm(pin - ball)) - rods[key][5]) for key, (_t, _c, _a, pin, ball, _b) in held.items())
    report.check("posed, every crank has turned with its joint and its pin holds its rod's own length off its ball",
                 {'coaxcrank_left_ankle', 'coaxcrank_right_ankle_roll', 'coaxcrank_spine'} <= b_names and slack < 1e-6
                 and min(abs(held[key][2]) for key in ('left_ankle', 'left_ankle_roll', 'spine', 'spine_roll')) > 0.05,
                 (slack, {key: round(float(v[2]), 3) for key, v in held.items()}))


def test_face_pipeline_and_commercial_fdm_print_optimizer(report):
    """Verify commercial FDM SO(3) orientation optimization, MaxRects packing and portable face profiles."""
    import tempfile
    import zipfile
    from PIL import Image, ImageDraw
    from tools.render import face_cranium as fc, face_hull as fhull, face_pipeline as fpl, face_print_opt as fpo

    p1s = fpo.printer_spec('bambu_p1s')
    mk4 = fpo.printer_spec('prusa_mk4')
    mini = fpo.printer_spec('bambu_a1_mini')
    report.check('commercial printer library covers P1S, X1C, A1, A1 Mini, Prusa MK4/CORE One and Voron',
                 {'bambu_p1s', 'bambu_x1c', 'bambu_a1', 'bambu_a1_mini', 'prusa_mk4', 'prusa_core_one', 'voron_24_350'} <= set(fpo.PRINTERS)
                 and p1s['bed_mm'] == (256.0, 256.0, 250.0) and p1s['exclude_mm'] == (18.0, 28.0)
                 and mk4['bed_mm'] == (250.0, 210.0, 220.0) and mini['bed_mm'] == (180.0, 180.0, 180.0),
                 sorted(fpo.PRINTERS))

    dome_mid = fc.cranium_dome_panels()['dome_sagittal_mid']
    vent_l = fc.temporal_amber_vent()
    bed_d, sz_d, info_d = fpo.optimize_orientation(dome_mid, p1s, cosmetic=False)
    bed_v, sz_v, info_v = fpo.optimize_orientation(vent_l, p1s, cosmetic=True)
    dfm_d = fpo.dfm_audit_piece(bed_d, sz_d, 'graphite_dark', p1s, info_d)
    dfm_v = fpo.dfm_audit_piece(bed_v, sz_v, 'amber_gold', p1s, info_v)
    report.check('SO(3) print orientation slashes curved-shell overhangs by over 50% with watertight manifolds',
                 dfm_d['open_edges'] == 0 and dfm_v['open_edges'] == 0
                 and dfm_d['fits_bed'] and dfm_v['fits_bed'] and dfm_d['wall_ok'] and dfm_v['wall_ok']
                 and dfm_d['over_cm2'] < 0.5 * dfm_d['pca_over_cm2']
                 and dfm_v['over_cm2'] < 0.5 * dfm_v['pca_over_cm2']
                 and dfm_d['mass_g'] > 0.0 and dfm_v['est_min'] > 0.0,
                 {'dome': (dfm_d['pca_over_cm2'], dfm_d['over_cm2']), 'vent': (dfm_v['pca_over_cm2'], dfm_v['over_cm2'])})

    items = [('dome_mid', bed_d, sz_d), ('vent_l', bed_v, sz_v)]
    plates_p1s = fpo.pack_plates_maxrects(items, p1s)
    ex_m, ey_m = 1e-3 * p1s['exclude_mm'][0], 1e-3 * p1s['exclude_mm'][1]
    clear_cutter = all(not (x < ex_m and z < ey_m) for pl in plates_p1s for _n, _t, x, z, _a, _d, _tl, _r, _oa in pl)
    with tempfile.TemporaryDirectory() as tmp:
        p3mf = fpo.write_3mf([('dome_mid', [(1e3 * t, c) for t, c in bed_d], (90, 94, 102))], tmp + '/plate.3mf')
        with zipfile.ZipFile(p3mf) as zf:
            names_3mf = set(zf.namelist())
        report.check('MaxRects packs onto P1S clear of cutter exclusion corner and writes valid 3MF',
                     len(plates_p1s) == 1 and clear_cutter and '3D/3dmodel.model' in names_3mf,
                     (len(plates_p1s), clear_cutter, sorted(names_3mf)))

        # Generic opaque-RGB bust reference discovery, matting and portable FaceProfile round-trip
        im_f = Image.new('RGB', (480, 640), (245, 245, 245))
        df = ImageDraw.Draw(im_f)
        df.ellipse((110, 40, 370, 410), fill=(180, 185, 195))
        df.polygon([(80, 640), (190, 500), (290, 500), (400, 640)], fill=(95, 100, 110))
        im_f.save(tmp + '/custom_front.png')
        im_s = Image.new('RGB', (640, 480), (248, 248, 248))
        ImageDraw.Draw(im_s).ellipse((160, 35, 470, 350), fill=(175, 180, 190))
        im_s.save(tmp + '/custom_profile.png')
        refs, mode = fpl.load_face_refs(tmp)
        f_cov, s_cov = float(refs['FRONT']['fg'].mean()), float(refs['SIDE']['fg'].mean())
        hs = fhull.hull_state()
        orig_top = fc.cfg()['crown_top']
        tuned = {**fc.TUNING, 'crown_top': round(orig_top - 1.5, 4)}
        pfile = fpl.save_profile(tmp + '/demo_profile.json', 'demo', tuned, hs, mode=mode)
        loaded = fpl.load_profile(pfile)
        with fpl.apply_profile(loaded):
            active_top = fc.cfg()['crown_top']
        restored_top = fc.cfg()['crown_top']
        report.check('face_pipeline auto-discovers opaque bust refs, mattes shoulders cleanly and round-trips profiles',
                     mode == 'silhouette' and set(refs) == {'FRONT', 'SIDE'}
                     and 0.10 < f_cov < 0.85 and 0.10 < s_cov < 0.85
                     and abs(active_top - (orig_top - 1.5)) < 1e-4 and abs(restored_top - orig_top) < 1e-6,
                     {'mode': mode, 'f_cov': round(f_cov, 3), 's_cov': round(s_cov, 3),
                      'tops': (orig_top, active_top, restored_top)})


def test_the_face_round_reads_what_it_is_shown(report):
    """face_diffs, face_eyes, face_gaps' midline and face_rules on pictures and footprints laid here."""
    import numpy as np
    from tools.render import face_diffs, face_eyes, face_gaps, face_rules
    ref = np.full((60, 80, 3), 230.0)
    ours = ref.copy()
    ref[20:40, 20:50], ours[20:40, 23:53] = 30.0, 30.0
    _overlaid, seen = face_diffs.overlay(ref, ours)
    report.check('a dark block moved 3 px: edges only in each picture, and edges in both',
                 seen['edges_only_ref'] > 0 and seen['edges_only_ours'] > 0 and seen['edges_both'] > 0, seen)
    yy, xx = np.mgrid[:150, :200]
    lum = np.full((150, 200), 220.0)
    lum[((xx - 100) / 70.0) ** 2 + ((yy - 75) / 30.0) ** 2 < 1.0] = 30.0
    lum[5:75, 96:104] = 30.0
    ys, xs = np.nonzero(face_eyes.opening(lum, (0, 200, 0, 150)))
    w, h = (np.ptp(xs) + 1) / face_eyes.UP, (np.ptp(ys) + 1) / face_eyes.UP
    report.check('an eye opening traced, the seam groove reaching into it from above cut off: 140 x 60 px',
                 abs(w - 140.0) < 3.0 and abs(h - 60.0) < 3.0, (w, h))
    a, b = np.zeros((80, 120), bool), np.zeros((80, 120), bool)
    a[10:70, 10:50], b[10:70, 70:110] = True, True
    _q, width, *_normals = face_gaps.midline(face_gaps.sdf(a), face_gaps.sdf(b))
    report.check('two footprints 10 px apart: the gap 10 px wide along the line midway, wider only past their ends',
                 len(width) > 5 and abs(float(np.median(width)) - 10.0) < 0.6 and abs(float(width.min()) - 10.0) < 0.6,
                 (len(width), np.round(np.sort(width), 2)))
    verdicts = {r[0]: r[-1] for r in face_rules.evaluate({'gaps': {'seams': {'icheek_L|mouth': {'offset_mm': [-1.6, -1.1, 0.1]}}},
                                                           'seams': {'front_worst': 0.1}, 'eyes': {'min_iou': 0.5}})}
    report.check('the rules judge what a round measured (a seam\'s median by its index) and leave the rest unjudged',
                 verdicts['seam_black'] == 'PASS' and verdicts['eyes_overlap'] == 'FAIL' and verdicts['mouth_inset'] == 'PASS'
                 and verdicts['seam_black_persp'] == 'n/a' and verdicts['no_crossings'] == 'n/a', verdicts)
    from tools.render import face_camera as fcam
    pts = {'pair0R': (-12.4, 157.9, 66.1), 'pair0L': (12.4, 157.9, 66.1), 'pair1R': (-15.3, 198.7, 55.1),
           'pair1L': (15.3, 198.7, 55.1), 'lensR': (-24.9, 139.5, 40.3), 'lensL': (24.9, 139.5, 40.3), 'keystone': (0.2, 168.7, 66.4)}
    pts.update({f'down{k}': (x, y, z) for k, (x, y, z) in enumerate(((-45.8, 182.9, 30.6), (-47.6, 166.2, 29.9), (-49.9, 153.8, 23.3),
               (-50.8, 124.7, 10.4), (-37.6, 99.7, 26.4), (-24.7, 110.6, 53.7), (-6.7, 115.1, 70.1), (-21.0, 66.1, 39.3), (-7.7, 64.3, 49.0)))})
    pts = {k: np.array(v) for k, v in pts.items()}
    known, eye = fcam.preset(), np.array([0.0, 125.0, 1180.0])
    turn = fcam._rot(np.array([0.06, 0.17, 0.02])) @ np.c_[known['right'], known['up'], known['fwd']]
    known.update(pos=known['pos'] + np.array([160.0, -60.0, 140.0]), right=turn[:, 0], up=turn[:, 1], fwd=turn[:, 2])
    got = fcam.fit({k: ((eye, (p - eye) / np.linalg.norm(p - eye)), fcam.project(known, p)[0]) for k, p in pts.items()}, 40.3)
    miss = max(float(np.abs(fcam.project(got, p) - fcam.project(known, p)).max()) for p in pts.values())
    report.check("a known 3/4 camera solved back from front rays and their 3/4 px alone, no depth given but the lenses': every "
                 'point within 0.05 px',
                 miss < 0.05 and float(np.dot(got['fwd'], known['fwd'])) > np.cos(np.radians(0.05)), (miss, got['turn_deg']))
    from tools.render import face_cells as fcl, face_frames as ffr
    ys, xs = np.mgrid[:44, :66]
    facet = np.where(ys > 30, 2, np.where(xs + 0.4 * ys > 38, 1, 0))
    tone = np.array([150.0, 190.0, 120.0])[facet] + 0.25 * xs * (facet == 0) - 0.3 * ys * (facet == 1) + 0.15 * xs * (facet == 2)
    plate = np.ones(facet.shape, bool)
    xy, tn, centre = fcl.samples(tone + np.random.default_rng(0).normal(0.0, 0.5, tone.shape), plate)
    fits = fcl.fit(xy, tn, ks=(2, 3, 4), starts=4)
    k = fcl.likeliest(fits)
    lab = fcl.cells(facet.shape, centre, fits[k][2])
    own = [float(np.bincount(lab[facet == i]).max()) / float((facet == i).sum()) for i in range(3)]
    seen = fcl.borders(plate, centre, fits[k][2], fits[k][3])
    report.check('three flat facets of a plate, each tilting its own tone, are found as three cells of a power diagram, their borders '
                 'parting the tones as creases',
                 k == 3 and min(own) > 0.97 and fits[3][1] < 0.5 * fits[2][1] and float((seen[:, 2] >= fcl.JUMP).mean()) > 0.9,
                 (k, own, {i: round(f[1], 2) for i, f in fits.items()}))
    ring = (np.hypot(xs - 30, ys - 20) < 12) & (np.hypot(xs - 30, ys - 20) > 7)
    slid = ffr.lay(ring, np.roll(np.roll(ring, -5, 0), 7, 1))
    wanted_mm, jac = np.array([1.5, -2.0, 4.0]), {v: ffr.axes(v) for v in ffr.VIEWS}
    wanted = {v: (*(jac[v] @ wanted_mm), 0.0, 1.0) for v in ffr.VIEWS}
    back, left = ffr.move(wanted, jac)
    torn = dict(wanted, persp=(wanted['persp'][0] + 12.0, wanted['persp'][1], 0.0, 1.0))
    report.check('a frame slid 7 px right and 5 up is read so, one move of a frame answering three pictures is solved back, and a '
                 'picture wanting 12 px more leaves the pictures apart',
                 slid[:2] == (7, -5) and slid[3] == 1.0 and slid[2] < 0.3 and float(np.abs(back - wanted_mm).max()) < 1e-6
                 and max(float(np.hypot(*r)) for r in left.values()) < 1e-6
                 and max(float(np.hypot(*r)) for r in ffr.move(torn, jac)[1].values()) > 3.0, (slid, back))


ROSTER = (test_the_mechanical_face_clears_plates_gimbals_and_neck,
          test_terminal_ux_renders_coaxial_mechatronics_and_face,
          test_face_pipeline_and_commercial_fdm_print_optimizer,
          test_the_face_round_reads_what_it_is_shown)


def main(argv=None):
    """Run every test in ROSTER or the subset selected by `tools.dev.focus.chosen`."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
