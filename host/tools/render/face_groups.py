"""One part's group of the id picture rebuilt alone, its honeycomb by a plain cap where speed is asked."""
import numpy as np

from tools.render import (
    face_contours as fcon, face_cranium as fc, face_delta, face_honeycomb as fh, face_hull as fhull, face_laid as fl, face_ray as fr,
)


def _fast_profile_cap(loop_name, eval_abs_x, bezel_mm=2.5, chamfer_mm=0.65):
    cam = fr.CANONICAL_CAMERAS['profile90']
    uv = [(-float(px), -float(py)) for px, py in fcon.active_loop(loop_name)]
    surf = lambda u, v, off: fr.canon_to_head(fr.project_profile_ray_x(-float(u), -float(v), 1, cam, eval_abs_x, float(off) / fr.SCALE_M)[0])
    cap = fh.curved_poly_plate(uv, surf, wall=bezel_mm * fr.SCALE_M, chamfer=chamfer_mm * fr.SCALE_M,
                               corner_r=0.0, col=fh.AMBER_GOLD, rim_col=fh.AMBER_DARK, step=16.0)
    return cap + fh.mirror_x(cap)


#: How far inside the front jaw's edge the rear jaw's cap stands, mm.
JAW_REAR_IN_MM = 0.12


def _proxy_rebuilt(pid, p, ht_v, grps):
    """A hexagon part's group by its profile's cap alone, for a quick score."""
    if pid == 'temple-hex-bezels':
        tris = _fast_profile_cap('PROF_TEMPLE_LOOP', fc.eval_temple_abs_x, bezel_mm=1.42, chamfer_mm=0.52)
    elif pid == 'jaw-front-hex':
        tris = _fast_profile_cap('PROF_JAW_FRONT_LOOP', fcon.eval_jaw_front_x, bezel_mm=1.95, chamfer_mm=0.52)
    else:
        tris = _fast_profile_cap('PROF_JAW_REAR_LOOP', lambda y, z: min(
            fhull.front_jaw_max_x(y, z) - JAW_REAR_IN_MM,
            p['jaw_r_x0'] + p['jaw_r_sy'] * float(y) - p['jaw_r_sz'] * float(z) + fhull.panel_offset('jaw-rear-hex', y, z)),
                                 bezel_mm=2.10, chamfer_mm=0.52)
    grps[pid] = face_delta.pack_id_group(pid, tris, ht_v)
    return


def rebuild_single_group(grps, pid, fast_proxy=False):
    """Rebuild ONLY `pid`'s `.stl`-quantized triangles; known(form: the parts' bevels, walls and lugs, mm, as the
    fitter lays them)."""
    ht_v, p = np.asarray(fl.anchors()[2], float), fc.cfg()
    if fast_proxy and pid in ('jaw-front-hex', 'jaw-rear-hex', 'temple-hex-bezels'):
        return _proxy_rebuilt(pid, p, ht_v, grps)
    if pid == 'temple-hex-bezels':
        tl, tr = fc.temporal_amber_vents()
        grps[pid] = face_delta.pack_id_group(pid, tl + tr, ht_v)
    elif pid == 'forehead-wings':
        grps[pid] = face_delta.pack_id_group(pid, fl.front_plate('TIARA_LOOP', fl.eval_wing_z, fh.AMBER_GOLD, fh.AMBER_DARK, 0.68, 3.6), ht_v)
    elif pid == 'face-outer-cheeks':
        zy = fl.cheek_lug()
        grps[pid] = face_delta.pack_id_group(pid, fl.front_plate('OCHEEK_L_LOOP', fl.eval_ocheek_z, bd=0.72, th=3.7) + zy + fl.front_plate('OCHEEK_R_LOOP', fl.eval_ocheek_z, bd=0.72, th=3.7) + fh.mirror_x(zy), ht_v)
    elif pid == 'face-oled-mouth':
        op = fr.camera_ray_planar_panel(fcon.active_loop('MOUTH_LOOP'), fr.CANONICAL_CAMERAS['front'], fl.eval_mouth_z, bevel_outset_px=2.8, bevel_depth_mm=0.66, thickness_mm=2.8, col=fh.MOUTH_SCREEN, rim_col=fh.CRANIUM_RIM, corner_r_px=6.6)
        grps[pid] = face_delta.pack_id_group(pid, op + fl.oled_mouth_pixels(0.0, 0.0), ht_v)
    elif pid in ('forehead-diamond', 'face-brows'):
        fp = fl.frontal_panels()
        grps[pid] = face_delta.pack_id_group(pid, {'forehead-diamond': fp['brow_amber_keystone'], 'face-brows': fp['forehead_porcelain_L'] + fp['forehead_porcelain_R']}[pid], ht_v)
    elif pid in ('face-inner-cheeks', 'face-nose'):
        cp = fl.cheek_and_nose_panels()
        grps[pid] = face_delta.pack_id_group(pid, {'face-inner-cheeks': cp['cheek_inner_L'] + cp['cheek_inner_R'], 'face-nose': cp['nose_porcelain']}[pid], ht_v)
    elif pid in ('jaw-chin-cap', 'jaw-front-hex', 'jaw-rear-hex'):
        jp = fl.lower_jaw_and_oled_panels()
        grps[pid] = face_delta.pack_id_group(pid, {'jaw-chin-cap': jp['chin_amber_bridge'], 'jaw-front-hex': jp['jaw_amber_front_L'] + jp['jaw_amber_front_R'],
                                                   'jaw-rear-hex': jp['jaw_amber_rear_L'] + jp['jaw_amber_rear_R']}[pid], ht_v)
