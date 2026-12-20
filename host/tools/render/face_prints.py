#!/usr/bin/env python3
"""Converge full-res CAD, export screw-free panel STLs, M2/M3 screws, 3MF assembly and P1S plates."""
import argparse
import json
import os
import pathlib
import struct
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

from tools.render import csg, face_built, face_calibration as fcal, face_cranium as fc, face_honeycomb as fh, face_laid as fl  # noqa: E402
from tools.render import face_print_opt as fpo, prints as pr, solids  # noqa: E402

PLATE_M, TALL_M, CORNER_M, AIR_M = pr.PLATE_M, pr.TALL_M, pr.CORNER_M, pr.AIR_M
write_3mf = fpo.write_3mf
#: How far off the midplane a screw stands at least to have a twin laid on the other side, m: the head's, the jaw's, the
#: neck's. One nearer is the middle's own.
OFF_MIDDLE_M, JAW_OFF_MIDDLE_M, NECK_OFF_MIDDLE_M = 0.001, 0.020, 0.015
#: The head's screws, ISO 14580's: the files one of each is told in, its length, m, and its head's diameter, mm.
M2_STL, M3_STL = 'M2x6_ISO14580_Torx_T6.stl', 'M3x8_ISO14580_Torx_T10.stl'
M2_LONG_M, M3_LONG_M, M2_HEAD_MM, M3_HEAD_MM = 0.0060, 0.0080, 3.8, 5.5
#: What the assembled head is told in, and what a build of it made.
ASSEMBLED_STL, ASSEMBLED_GLB, MANIFEST = 'head_and_neck_assembled.stl', 'head_and_neck_assembled.glb', 'manifest.json'


def bake_tuning_into_source(best):
    """Persist converged `TUNING` into `face_calibration.json` and update `face_cranium.TUNING`."""
    fcal.update_calibration(tuning=best)
    fc.TUNING.update(best)
    fc.CFG_CACHE[:] = ['', fc.TUNING]


def assembled_panels(screw_free=True):
    """Return `(panels_dict, fasteners_torso)` with screw-free counterbored panels and M2/M3 instances."""
    nt, _hr, ht, *_r = fl.anchors()
    ht_v, nt_v = np.asarray(ht, float), np.asarray(nt, float)
    to_h = lambda tris: [(np.asarray(t, float) + ht_v, c) for t, c in tris]
    to_n = lambda tris: [(np.asarray(t, float) + nt_v, c) for t, c in tris]

    def _mirror_since(idx0, x_min=OFF_MIDDLE_M):
        for pt, nrm, sp in list(fh.FASTENER_LOG[idx0:]):
            if pt[0] > x_min:
                fh.FASTENER_LOG.append(((-pt[0], pt[1], pt[2]), (-nrm[0], nrm[1], nrm[2]), sp))

    fh.FASTENER_LOG.clear()
    fh.SCREW_FREE_PANELS = bool(screw_free)
    out, head_spots, neck_spots = {}, [], []
    try:
        for k, ts in fl.frontal_panels().items():
            out[k] = (to_h(ts), 'amber_gold' if 'amber' in k else 'porcelain_white')
        for k, ts in fl.cheek_and_nose_panels().items():
            out[k] = (to_h(ts), 'graphite_dark' if 'pillar' in k else 'porcelain_white')
        for k, ts in fc.cranium_dome_panels().items():
            out[k] = (to_h(ts), 'graphite_dark')

        n0 = len(fh.FASTENER_LOG)
        tv_l, tv_r = fc.temporal_amber_vents()
        _mirror_since(n0, OFF_MIDDLE_M)
        out['temple_amber_vent_L'] = (to_h(tv_l), 'amber_gold')
        out['temple_amber_vent_R'] = (to_h(tv_r), 'amber_gold')

        n0 = len(fh.FASTENER_LOG)
        mp_l = fc.mastoid_panels_left()
        _mirror_since(n0, OFF_MIDDLE_M)
        for k, ts in mp_l.items():
            out[k + '_L'], out[k + '_R'] = (to_h(ts), 'graphite_dark'), (to_h(fh.mirror_x(ts)), 'graphite_dark')

        for k, ts in fc.occipital_panels().items():
            out[k] = (to_h(ts), 'graphite_dark')

        expr = face_built.expressions_posed(0.0, 0.0, 0.0, 0.0, 0.0)
        for k_o, k_e, grp in (('brow_hood_L', 'left_brow', 'graphite_dark'), ('brow_hood_R', 'right_brow', 'graphite_dark'),
                              ('upper_eyelid_L', 'left_upper_lid', 'graphite_dark'), ('upper_eyelid_R', 'right_upper_lid', 'graphite_dark'),
                              ('lower_eyelid_L', 'left_lower_lid', 'graphite_dark'), ('lower_eyelid_R', 'right_lower_lid', 'graphite_dark')):
            out[k_o] = (to_h(expr[k_e]), grp)

        n0 = len(fh.FASTENER_LOG)
        lj_p = fl.lower_jaw_and_oled_panels()
        _mirror_since(n0, JAW_OFF_MIDDLE_M)
        for k, ts in lj_p.items():
            grp = 'electronic_oled' if k == 'flexible_oled_panel' else ('amber_gold' if 'amber' in k else 'carbon_structural')
            out[k] = (to_h(ts), grp)

        n0 = len(fh.FASTENER_LOG)
        ears = fl.ear_microphones()
        _mirror_since(n0, OFF_MIDDLE_M)
        out['ear_housing_L'], out['ear_housing_R'] = (to_h(ears['left_ear_mic']), 'graphite_dark'), (to_h(ears['right_ear_mic']), 'graphite_dark')
        eyes = face_built.eyes_posed((0.0, 0.0, 0.02))
        for k_o, k_e, grp in (('camera_module_L', 'left_camera', 'carbon_structural'), ('camera_module_R', 'right_camera', 'carbon_structural'),
                              ('eye_oled_display_L', 'left_eye_oled', 'electronic_oled'), ('eye_oled_display_R', 'right_eye_oled', 'electronic_oled'),
                              ('gimbal_ring_L', 'left_gimbal', 'carbon_structural'), ('gimbal_ring_R', 'right_gimbal', 'carbon_structural')):
            out[k_o] = (to_h(eyes[k_e]), grp)
        out['cranial_chassis'] = (to_h(fl.chassis_static()), 'carbon_structural')
        for k, ts in fl.inner_liner_panels().items():
            out[k] = (to_h(ts), 'carbon_structural')
        out['compute_heatsink'] = (to_h(fl.compute_heatsink()), 'carbon_structural')
        out['oled_driver_pcb'] = (to_h(face_built.oled_driver_module()), 'electronic_oled')
        out['oled_mouth_pixels'] = (to_h(expr['oled_mouth_graphic']), 'electronic_oled')
        head_spots = [(tuple(np.asarray(pt) + ht_v), nrm, sp) for pt, nrm, sp in fh.FASTENER_LOG]

        fh.FASTENER_LOG.clear()
        for k, ts in fc.neck_armor_panels().items():
            out[k] = (to_n(ts), 'carbon_structural' if ('sleeve' in k or 'clevis' in k) else ('amber_gold' if 'amber' in k else 'graphite_dark'))
        for pt, nrm, sp in list(fh.FASTENER_LOG):
            neck_spots.append((tuple(np.asarray(pt) + nt_v), nrm, sp))
            if pt[0] > NECK_OFF_MIDDLE_M:
                neck_spots.append((tuple(np.array([-pt[0], pt[1], pt[2]]) + nt_v), (-nrm[0], nrm[1], nrm[2]), sp))
    finally:
        fh.SCREW_FREE_PANELS = False
        fh.FASTENER_LOG.clear()
    return out, head_spots + neck_spots


def _to_zup_mm(tris_yup_m):
    return [(np.stack([1e3 * np.asarray(t, float)[:, 0], -1e3 * np.asarray(t, float)[:, 2],
                       1e3 * np.asarray(t, float)[:, 1]], axis=1), col) for t, col in tris_yup_m]


def export_cad_glb(out_glb, preset='neutral'):
    """Export vertex-colored CAD head mesh with smooth crease-grouped `NORMAL` attributes to glTF 2.0 `.glb`.
    known(glTF 2.0's own: the targets of a buffer of vertices and of indices, the types float32, uint32 and byte, the bytes
    of a .glb's header and its two chunks')"""
    pos, nrm, _uv, mat, idx = face_built.lit_mesh(face_built.posed(preset))
    verts = pos.astype('<f4')
    nrms = (nrm / np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)).astype('<f4')
    vcols = np.c_[(mat >> 16) & 255, (mat >> 8) & 255, mat & 255, np.full(len(mat), 255, np.uint32)].astype(np.uint8)
    faces = idx.astype('<u4')
    pathlib.Path(out_glb).parent.mkdir(parents=True, exist_ok=True)
    vb, nb, cb, ib = verts.tobytes(), nrms.tobytes(), vcols.tobytes(), faces.reshape(-1).tobytes()
    pad_b = lambda b: b + b'\x00' * ((4 - len(b) % 4) % 4)
    vb_p, nb_p, cb_p, ib_p = pad_b(vb), pad_b(nb), pad_b(cb), pad_b(ib)
    bin_blob = vb_p + nb_p + cb_p + ib_p
    o_n, o_c, o_i = len(vb_p), len(vb_p) + len(nb_p), len(vb_p) + len(nb_p) + len(cb_p)
    gltf = {
        'asset': {'version': '2.0'}, 'scene': 0, 'scenes': [{'nodes': [0]}], 'nodes': [{'mesh': 0}],
        'meshes': [{'primitives': [{'attributes': {'POSITION': 0, 'NORMAL': 1, 'COLOR_0': 2}, 'indices': 3, 'mode': 4}]}],
        'buffers': [{'byteLength': len(bin_blob)}],
        'bufferViews': [
            {'buffer': 0, 'byteOffset': 0, 'byteLength': len(vb), 'target': 34962},
            {'buffer': 0, 'byteOffset': o_n, 'byteLength': len(nb), 'target': 34962},
            {'buffer': 0, 'byteOffset': o_c, 'byteLength': len(cb), 'target': 34962},
            {'buffer': 0, 'byteOffset': o_i, 'byteLength': len(ib), 'target': 34963},
        ],
        'accessors': [
            {'bufferView': 0, 'componentType': 5126, 'count': len(verts), 'type': 'VEC3',
             'min': verts.min(0).astype(float).tolist(), 'max': verts.max(0).astype(float).tolist()},
            {'bufferView': 1, 'componentType': 5126, 'count': len(nrms), 'type': 'VEC3'},
            {'bufferView': 2, 'componentType': 5121, 'normalized': True, 'count': len(vcols), 'type': 'VEC4'},
            {'bufferView': 3, 'componentType': 5125, 'count': int(faces.size), 'type': 'SCALAR'},
        ],
    }
    jb = json.dumps(gltf, separators=(',', ':')).encode('utf-8')
    jb += b' ' * ((4 - len(jb) % 4) % 4)
    with open(out_glb, 'wb') as f:
        f.write(struct.pack('<III', 0x46546C67, 2, 28 + len(jb) + len(bin_blob)))
        f.write(struct.pack('<II', len(jb), 0x4E4F534A) + jb)
        f.write(struct.pack('<II', len(bin_blob), 0x004E4942) + bin_blob)
    return {'path': str(out_glb), 'verts': int(len(verts)), 'faces': int(len(faces))}


def build_all(out_dir, printer='bambu_p1s', jobs=None, shaped=None):
    """Export screw-free panel STLs, M2/M3 Torx screws, assembly and optimized FDM printer plates. `shaped` gives
    the panels and the screws' spots to export in place of the head as built ((panels, spots) as assembled_panels
    returns them, a head rebuilt from pictures): the drawn sheets and the .glb, which show the head as built, are
    then left out."""
    root = pathlib.Path(out_dir)
    hw_dir, asm_dir = root / 'hardware', root / 'assembly'
    for d in (hw_dir, asm_dir):
        d.mkdir(parents=True, exist_ok=True)

    m2_local, m3_local = fc.standard_torx_screw('M2'), fc.standard_torx_screw('M3')
    m2_mm = [(1e3 * (t + (0.0, 0.0, M2_LONG_M)), c) for t, c in m2_local]
    m3_mm = [(1e3 * (t + (0.0, 0.0, M3_LONG_M)), c) for t, c in m3_local]
    csg.stl(m2_mm, str(hw_dir / M2_STL), scale=1.0)
    csg.stl(m3_mm, str(hw_dir / M3_STL), scale=1.0)
    m2_audit, m3_audit = solids.printable([t for t, _ in m2_mm]), solids.printable([t for t, _ in m3_mm])

    panels, fastener_spots = shaped if shaped is not None else assembled_panels(screw_free=True)
    kit = fpo.export_printer_kit(panels, root, printer_name=printer, jobs=jobs, render_sheet=True)
    asm_objs_3mf, asm_all_yup = [], []
    for name, (tris_torso, _grp) in panels.items():
        asm_all_yup += tris_torso
        asm_objs_3mf.append((name, _to_zup_mm(tris_torso), tris_torso[0][1] if tris_torso else (200, 200, 200)))

    m2_placed, m3_placed = [], []
    for pt, nrm, spec in fastener_spots:
        (m2_placed if spec == 'M2' else m3_placed).extend(fc.place_screw(m2_local if spec == 'M2' else m3_local, pt, nrm))
    if m2_placed:
        asm_all_yup += m2_placed
        asm_objs_3mf.append(('fasteners_M2x6_ISO14580_Torx_T6', _to_zup_mm(m2_placed), fh.BOLT_RIM))
    if m3_placed:
        asm_all_yup += m3_placed
        asm_objs_3mf.append(('fasteners_M3x8_ISO14580_Torx_T10', _to_zup_mm(m3_placed), fh.BOLT_RIM))

    csg.stl(_to_zup_mm(asm_all_yup), str(asm_dir / ASSEMBLED_STL), scale=1.0)
    write_3mf(asm_objs_3mf, asm_dir / 'head_and_neck_assembled.3mf')
    glb_info = None
    if shaped is None:
        glb_info = export_cad_glb(asm_dir / ASSEMBLED_GLB)
        face_built.render_sheets(str(asm_dir))

    summary = {
        'printer': kit['printer'], 'panel_count': kit['panel_count'],
        'open_edge_panels': kit['open_edge_panels'],
        'hardware_fasteners': {
            'M2x6_ISO14580_Torx_T6': {'stl': str(hw_dir / M2_STL),
                                      'qty': sum(1 for _p, _n, sp in fastener_spots if sp == 'M2'),
                                      'head_diam_mm': M2_HEAD_MM, 'thread_mm': 2.0, 'length_mm': 6.0, 'open_edges': m2_audit['open']},
            'M3x8_ISO14580_Torx_T10': {'stl': str(hw_dir / M3_STL),
                                       'qty': sum(1 for _p, _n, sp in fastener_spots if sp == 'M3'),
                                       'head_diam_mm': M3_HEAD_MM, 'thread_mm': 3.0, 'length_mm': 8.0, 'open_edges': m3_audit['open']},
        },
        'p1s_plate_count': kit['plate_count'], 'p1s_over_bounds': kit['over_bounds_panels'],
        'pca_overhang_cm2': kit['pca_overhang_cm2'], 'optimized_overhang_cm2': kit['optimized_overhang_cm2'],
        'overhang_reduction_pct': kit['overhang_reduction_pct'],
        'total_bed_contact_cm2': kit['total_bed_contact_cm2'], 'support_free_count': kit['support_free_count'],
        'total_mass_g': kit['total_mass_g'], 'total_print_hours': kit['total_print_hours'],
        'assembly_stl': str(asm_dir / ASSEMBLED_STL),
        'assembly_3mf': str(asm_dir / 'head_and_neck_assembled.3mf'),
        'assembly_glb': glb_info, 'plates_sheet': kit['plates_sheet'],
        'plates': kit['plates'], 'panels': kit['panels'],
    }
    (root / MANIFEST).write_text(json.dumps(summary, indent=2), encoding='utf-8')
    return summary


def main(argv=None):
    """Run automated full-res convergence loop then generate all panel STLs, assembly and FDM plates."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--ref-dir', default=None)
    ap.add_argument('--converge', action='store_true')
    ap.add_argument('--rounds', type=int, default=1)
    ap.add_argument('--jobs', type=int, default=12)
    from tools.render import face_printers
    ap.add_argument('--printer', default='bambu_p1s', choices=sorted(face_printers.PRINTERS))
    args = ap.parse_args(argv)

    os.environ.setdefault('COAXIAL_ROBOT', 'gynoid_mesomorph_medium_coax')
    if args.converge and args.ref_dir:
        from tools.render import face_contours as fcon, face_converge, face_hull as fhull
        conv_res, hist = face_converge.converge(args.ref_dir, os.path.join(args.out_dir, 'deltas'), args.rounds, args.jobs)
        bake_tuning_into_source(conv_res['tuning'])
        fhull.bake_hull_into_source(conv_res['hull'])
        if conv_res.get('loops'):
            fcon.bake_contours_into_source(conv_res['loops'], conv_res.get('holes'))
        fin_s = hist[-1]['summary']
        print(f'[converged] stages={len(hist) - 1} view_match={fin_s["mean_view_match"] * 100:.4f}% '
              f'panel_match={fin_s["mean_panel_match"] * 100:.4f}% obj={fin_s["objective"]:.5f}')

    chk = face_built.checked()
    if not chk['ok']:
        print('ERROR: face_built.checked() failed:', chk, file=sys.stderr)
        return 1
    summary = build_all(args.out_dir, printer=args.printer, jobs=args.jobs)
    print(json.dumps({k: summary[k] for k in ('panel_count', 'open_edge_panels', 'hardware_fasteners', 'p1s_plate_count',
                                              'p1s_over_bounds', 'overhang_reduction_pct', 'total_mass_g', 'total_print_hours',
                                              'assembly_3mf', 'plates_sheet')}, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
