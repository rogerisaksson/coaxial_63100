#!/usr/bin/env python3
"""Converge full-res CAD, export screw-free panel STLs, M2/M3 screws, 3MF assembly and bed plates."""
import argparse
import json
import os
import pathlib
import struct
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

from tools.cores import ROBOT_VAR  # noqa: E402
from tools.render import csg, face_built, face_calibration as fcal, face_cranium as fc, face_honeycomb as fh, face_laid as fl  # noqa: E402
from tools.render import face_print_opt as fpo, solids  # noqa: E402

write_3mf = fpo.write_3mf
#: How far off the midplane a screw stands at least to have a twin laid on the other side, m: the head's, the jaw's, the
#: neck's. One nearer is the middle's own.
OFF_MIDDLE_M, JAW_OFF_MIDDLE_M, NECK_OFF_MIDDLE_M = 0.001, 0.020, 0.015
#: Two logged screws nearer than this along every axis are one, m.
ONE_SPOT_M = 1e-4
#: The head's screws, ISO 14580's, by their thread: the name each is told by, its head's and its thread's diameter and its
#: length, mm.
SCREWS = {'M2': ('M2x6_ISO14580_Torx_T6', 3.8, 2.0, 6.0), 'M3': ('M3x8_ISO14580_Torx_T10', 5.5, 3.0, 8.0)}
#: What the assembled head is told in, and what a build of it made.
ASSEMBLED_STL, ASSEMBLED_3MF, ASSEMBLED_GLB = 'head_and_neck_assembled.stl', 'head_and_neck_assembled.3mf', 'head_and_neck_assembled.glb'
MANIFEST = 'manifest.json'
#: The brows and lids, and what moves in the eyes, as panels: a panel's name, the part it is, its filament.
MOVING = (('brow_hood_L', 'left_brow', 'graphite_dark'), ('brow_hood_R', 'right_brow', 'graphite_dark'),
          ('upper_eyelid_L', 'left_upper_lid', 'graphite_dark'), ('upper_eyelid_R', 'right_upper_lid', 'graphite_dark'),
          ('lower_eyelid_L', 'left_lower_lid', 'graphite_dark'), ('lower_eyelid_R', 'right_lower_lid', 'graphite_dark'))
EYES = (('camera_module_L', 'left_camera', fpo.BOUGHT), ('camera_module_R', 'right_camera', fpo.BOUGHT),
        ('eye_oled_display_L', 'left_eye_oled', fpo.BOUGHT), ('eye_oled_display_R', 'right_eye_oled', fpo.BOUGHT),
        ('gimbal_ring_L', 'left_gimbal', 'carbon_structural'), ('gimbal_ring_R', 'right_gimbal', 'carbon_structural'))


def bake_tuning_into_source(best):
    """Persist converged `TUNING` into `face_calibration.json` and update `face_cranium.TUNING`."""
    fcal.update_calibration(tuning=best)
    fc.TUNING.update(best)
    fc.CFG_CACHE[:] = ['', fc.TUNING]


def _moved(tris, by):
    """Triangles moved by `by`, m."""
    return [(np.asarray(t, float) + by, c) for t, c in tris]


def _twinned(first, off_m=OFF_MIDDLE_M):
    """The screws logged since `first` that stand more than `off_m` off the midplane logged again on its other side,
    where none is logged there yet (within ONE_SPOT_M)."""
    for pt, nrm, sp in list(fh.FASTENER_LOG[first:]):
        there = (-pt[0], pt[1], pt[2])
        if pt[0] > off_m and all(max(abs(a - b) for a, b in zip(there, q)) > ONE_SPOT_M for q, _n, _s in fh.FASTENER_LOG[first:]):
            fh.FASTENER_LOG.append((there, (-nrm[0], nrm[1], nrm[2]), sp))


def _shell():
    """{panel: (triangles, filament)} of the head's shell, in the head's frame, its screws logged."""
    out = {k: (ts, 'amber_gold' if 'amber' in k else 'porcelain_white') for k, ts in fl.frontal_panels().items()}
    out.update({k: (ts, 'graphite_dark' if 'pillar' in k else 'porcelain_white') for k, ts in fl.cheek_and_nose_panels().items()})
    first = len(fh.FASTENER_LOG)
    out.update({k: (ts, 'graphite_dark') for k, ts in fc.cranium_dome_panels().items()})
    _twinned(first)
    first = len(fh.FASTENER_LOG)
    out['temple_amber_vent_L'], out['temple_amber_vent_R'] = ((ts, 'amber_gold') for ts in fc.temporal_amber_vents())
    _twinned(first)
    first = len(fh.FASTENER_LOG)
    mastoid = fc.mastoid_panels_left()
    _twinned(first)
    for k, ts in mastoid.items():
        out[k + '_L'], out[k + '_R'] = (ts, 'graphite_dark'), (fh.mirror_x(ts), 'graphite_dark')
    first = len(fh.FASTENER_LOG)
    out.update({k: (ts, 'graphite_dark') for k, ts in fc.occipital_panels().items()})
    _twinned(first)
    return out


def _jaw_filament(panel):
    """The filament of one of the jaw's and the mouth's screen's panels."""
    if panel == 'flexible_oled_panel':
        return fpo.BOUGHT
    return 'amber_gold' if 'amber' in panel else 'carbon_structural'


def _features():
    """{panel: (triangles, filament)} of the brows, the lids, the jaw, the ears, the eyes and what the shell hides, in the
    head's frame, its screws logged."""
    expr = face_built.expressions_posed(0.0, 0.0, 0.0, 0.0, 0.0)
    out = {name: (expr[part], grp) for name, part, grp in MOVING}
    first = len(fh.FASTENER_LOG)
    jaw = fl.lower_jaw_and_oled_panels()
    _twinned(first, JAW_OFF_MIDDLE_M)
    out.update({k: (ts, _jaw_filament(k)) for k, ts in jaw.items()})
    first = len(fh.FASTENER_LOG)
    ears = fl.ear_microphones()
    _twinned(first)
    out['ear_housing_L'], out['ear_housing_R'] = (ears['left_ear_mic'], 'graphite_dark'), (ears['right_ear_mic'], 'graphite_dark')
    eyes = face_built.eyes_posed(face_built.PRESETS['neutral']['gaze'])
    out.update({name: (eyes[part], grp) for name, part, grp in EYES})
    out['cranial_chassis'] = (fl.chassis_static(), 'carbon_structural')
    out.update({k: (ts, 'carbon_structural') for k, ts in fl.inner_liner_panels().items()})
    out['compute_heatsink'] = (fl.compute_heatsink(), fpo.BOUGHT)
    out['oled_driver_pcb'] = (face_built.oled_driver_module(), fpo.BOUGHT)
    out['oled_mouth_pixels'] = (expr['oled_mouth_graphic'], fpo.BOUGHT)
    return out


def _head():
    """{panel: (triangles, filament)} of the head, in its own frame, its screws logged."""
    return {**_shell(), **_features()}


def _neck():
    """{panel: (triangles, filament)} of the neck's armour, in the neck's frame, its screws logged, each beside its twin."""
    out = {k: (ts, 'carbon_structural' if ('sleeve' in k or 'clevis' in k) else ('amber_gold' if 'amber' in k else 'graphite_dark'))
           for k, ts in fc.neck_armor_panels().items()}
    logged = list(fh.FASTENER_LOG)
    fh.FASTENER_LOG.clear()
    for spot in logged:
        fh.FASTENER_LOG.append(spot)
        _twinned(len(fh.FASTENER_LOG) - 1, NECK_OFF_MIDDLE_M)
    return out


def assembled_panels(screw_free=True):
    """Return `(panels_dict, fasteners_torso)` with screw-free counterbored panels and M2/M3 instances."""
    nt, _hr, ht, *_r = fl.anchors()
    fh.SCREW_FREE_PANELS = bool(screw_free)
    out, spots = {}, []
    try:
        for made, at in ((_head, np.asarray(ht, float)), (_neck, np.asarray(nt, float))):
            fh.FASTENER_LOG.clear()
            out.update({k: (_moved(ts, at), grp) for k, (ts, grp) in made().items()})
            spots += [(tuple(np.asarray(pt) + at), nrm, sp) for pt, nrm, sp in fh.FASTENER_LOG]
    finally:
        fh.SCREW_FREE_PANELS = False
        fh.FASTENER_LOG.clear()
    return out, spots


def to_zup_mm(tris_yup_m):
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


def _screw(spec, hw_dir):
    """(a screw of SCREWS along +z from its head's seat, m; how many open edges it has), told in `hw_dir` stood on its tip."""
    name, _head, _thread, long_mm = SCREWS[spec]
    local = fc.standard_torx_screw(spec)
    stood = [(1e3 * (t + (0.0, 0.0, 1e-3 * long_mm)), c) for t, c in local]
    csg.stl(stood, str(hw_dir / f'{name}.stl'), scale=1.0)
    return local, solids.printable([t for t, _c in stood])['open']


def _assembly(panels, placed, asm_dir):
    """The head whole, its `panels` and the screws `placed` {thread: triangles} a thread an object, as .stl and .3mf."""
    whole, objects = [], []
    for name, (tris, _grp) in panels.items():
        whole += tris
        objects.append((name, to_zup_mm(tris), tris[0][1] if tris else fpo.PLAIN_RGB))
    for spec, tris in placed.items():
        if tris:
            whole += tris
            objects.append((f'fasteners_{SCREWS[spec][0]}', to_zup_mm(tris), fh.BOLT_RIM))
    csg.stl(to_zup_mm(whole), str(asm_dir / ASSEMBLED_STL), scale=1.0)
    write_3mf(objects, asm_dir / ASSEMBLED_3MF)


def build_all(out_dir, printer='corexy_256', jobs=None, shaped=None, hardware=None):
    """Export screw-free panel STLs, M2/M3 Torx screws, assembly and optimized FDM printer plates. `shaped` gives
    the panels and the screws' spots to export in place of the head as built ((panels, spots) as assembled_panels
    returns them, a head rebuilt from pictures): the drawn sheets and the .glb, which show the head as built, are
    then left out. `hardware` ({item: how many}) names what else the kit is put together with: inserts, nuts."""
    root = pathlib.Path(out_dir)
    hw_dir, asm_dir = root / 'hardware', root / 'assembly'
    for d in (hw_dir, asm_dir):
        d.mkdir(parents=True, exist_ok=True)
    screws = {spec: _screw(spec, hw_dir) for spec in SCREWS}

    panels, spots = shaped if shaped is not None else assembled_panels(screw_free=True)
    kit = fpo.export_printer_kit(panels, root, printer_name=printer, jobs=jobs, render_sheet=True)
    _assembly(panels, {spec: [tri for pt, nrm, sp in spots if sp == spec for tri in fc.place_screw(local, pt, nrm)]
                       for spec, (local, _open) in screws.items()}, asm_dir)
    glb_info = None
    if shaped is None:
        glb_info = export_cad_glb(asm_dir / ASSEMBLED_GLB)
        face_built.render_sheets(str(asm_dir))

    fasteners = {name: {'stl': str(hw_dir / f'{name}.stl'), 'qty': sum(1 for _p, _n, sp in spots if sp == spec),
                        'head_diam_mm': head, 'thread_mm': thread, 'length_mm': long_mm, 'open_edges': screws[spec][1]}
                 for spec, (name, head, thread, long_mm) in SCREWS.items()}
    fasteners.update({item: {'qty': int(n)} for item, n in sorted((hardware or {}).items())})
    summary = {
        'printer': kit['printer'], 'panel_count': kit['panel_count'],
        'open_edge_panels': kit['open_edge_panels'], 'hardware_fasteners': fasteners,
        'plate_count': kit['plate_count'], 'over_bounds': kit['over_bounds_panels'],
        'pca_overhang_cm2': kit['pca_overhang_cm2'], 'optimized_overhang_cm2': kit['optimized_overhang_cm2'],
        'overhang_reduction_pct': kit['overhang_reduction_pct'],
        'total_bed_contact_cm2': kit['total_bed_contact_cm2'], 'support_free_count': kit['support_free_count'],
        'total_mass_g': kit['total_mass_g'], 'total_print_hours': kit['total_print_hours'],
        'assembly_stl': str(asm_dir / ASSEMBLED_STL), 'assembly_3mf': str(asm_dir / ASSEMBLED_3MF),
        'assembly_glb': glb_info, 'plates_sheet': kit['plates_sheet'],
        'plates': kit['plates'], 'panels': kit['panels'],
    }
    (root / MANIFEST).write_text(json.dumps(summary, indent=2), encoding='utf-8')
    return summary


def _converged(args):
    """The face converged on the pictures told, its tuning, hull and contours baked into the source."""
    from tools.render import face_contours as fcon, face_converge, face_hull as fhull
    conv_res, hist = face_converge.converge(args.ref_dir, os.path.join(args.out_dir, 'deltas'), args.rounds, args.jobs)
    bake_tuning_into_source(conv_res['tuning'])
    fhull.bake_hull_into_source(conv_res['hull'])
    if conv_res.get('loops'):
        fcon.bake_contours_into_source(conv_res['loops'], conv_res.get('holes'))
    fin_s = hist[-1]['summary']
    print(f'[converged] stages={len(hist) - 1} view_match={fin_s["mean_view_match"] * 100:.4f}% '
          f'panel_match={fin_s["mean_panel_match"] * 100:.4f}% obj={fin_s["objective"]:.5f}')


def main(argv=None):
    """Run automated full-res convergence loop then generate all panel STLs, assembly and FDM plates."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--out-dir', required=True)
    ap.add_argument('--ref-dir', default=None)
    ap.add_argument('--converge', action='store_true')
    ap.add_argument('--rounds', type=int, default=1)
    ap.add_argument('--jobs', type=int, default=12)
    from tools.render import face_printers
    ap.add_argument('--printer', default='corexy_256', choices=sorted(face_printers.PRINTERS))
    args = ap.parse_args(argv)

    os.environ.setdefault(ROBOT_VAR, fcal.HEAD_BUILD)
    if args.converge and args.ref_dir:
        _converged(args)

    chk = face_built.checked()
    if not chk['ok']:
        print('ERROR: face_built.checked() failed:', chk, file=sys.stderr)
        return 1
    summary = build_all(args.out_dir, printer=args.printer, jobs=args.jobs)
    print(json.dumps({k: summary[k] for k in ('panel_count', 'open_edge_panels', 'hardware_fasteners', 'plate_count',
                                              'over_bounds', 'overhang_reduction_pct', 'total_mass_g', 'total_print_hours',
                                              'assembly_3mf', 'plates_sheet')}, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
