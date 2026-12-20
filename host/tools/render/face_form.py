"""The face's form, a family of its invariants each: what it measures, whether it holds."""
import numpy as np

from tools.render import (
    clips, face_calibration as fcal, face_cap as fcap, face_contours as fcon, face_cranium as fc, face_facets as ff,
    face_fold as fold, face_honeycomb as fh, face_hull as fhull, face_junctions as fj, face_laid as fl, face_ray as fr,
)


def _poly_turns(pts):
    """Return `(edge_lengths, interior_turn_deg)` around a closed 2D polygon."""
    p = np.asarray(pts, float)
    e = np.roll(p, -1, 0) - p
    el = np.maximum(np.hypot(e[:, 0], e[:, 1]), 1e-9)
    u = e / el[:, None]
    up = np.roll(u, 1, 0)
    ang = np.degrees(np.arccos(np.clip((up * u).sum(1), -1.0, 1.0)))
    return el, ang


def _grid_amp_mm(pid):
    """How far panel `pid`'s fitted grid swings (mm)."""
    grid = fhull.hull_state()['panel_grids'].get(pid)
    if not grid:
        return 0.0
    arr = np.asarray(grid, float)
    return round(float(arr.max() - arr.min()), 4)


def _canon(tris, *tones):
    """The corners (canonical mm) of those of `tris` in `tones`, of all where none is given."""
    return fr.head_to_canon(np.vstack([t for t, c in tris if not tones or c in tones]))


def _apart(a, b):
    """The least way between the points `a` and `b`."""
    return round(float(np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(2)).min()), 2)


#: The turn (deg) of a corner of the tiara that folds back on itself.
HAIRPIN_DEG = 145.0


def tiara(ma):
    """The tiara's outline: simple, unfolded, symmetric, its lower edge notched, its gap to the crown (`ma`: the mesh
    audit's); known(form: robot_face_1's notch, its corners and its top, front px)."""
    tl = np.asarray(ff.round_eye_loop('TIARA_LOOP', fcon.active_loop('TIARA_LOOP')), float)
    hairpins = int((_poly_turns(tl)[1] > HAIRPIN_DEG).sum())
    t_mir = np.column_stack([2.0 * fcal.MID_PX - tl[:, 0], tl[:, 1]])
    sym_err = round(float(np.sqrt(((tl[:, None, :] - t_mir[None, :, :]) ** 2).sum(2)).min(1).max()), 3)
    notch = bool(not any(446.5 < x < 453.5 and 162.5 < y < 168.5 for x, y in tl)
                 and any(446.0 <= x <= 454.0 and 168.5 <= y <= 171.0 for x, y in tl)
                 and min((y for x, y in tl if 446.0 <= x <= 454.0), default=999.0) <= 161.5)
    simple = bool(fcap.simple2d(tl))
    ok = simple and hairpins == 0 and sym_err <= 0.50 and notch and fj.TIARA_GAP[0] <= ma['tiara_crown_gap_mm'] <= fj.TIARA_GAP[1]
    return {'tiara_ok': ok, 'tiara_simple': simple, 'tiara_hairpins': hairpins, 'tiara_sym_err_px': sym_err, 'tiara_bot_notch_ok': notch}


#: A fitted grid that should lie flat may swing this far (mm); what is told where nothing is there to measure (mm).
FLAT_MM, NONE_MM = 0.05, 9.0
#: The temple: a stair's turn (deg), its least bulge (mm), and its gaps (mm) to the brow's end, robot_face_1's 39 px in
#: its 3/4 picture and 41 in its side one (nearer than 9.5, as it was held, either shows 15 px too little), and to the
#: crown.
STAIR_DEG, BULGE_MM, BROW_GAP_MIN, BROW_GAP_MAX, CROWN_GAP_MIN, CROWN_GAP_MAX = 35.0, 4.5, 11.0, 15.0, 4.0, 12.5


def temple(neu):
    """The temple's frame on the neutral head `neu`: its outline, its bulge, what it crosses, its gaps; known(form: the
    temple's middle and over it, and how far out the brow's end and the crown's side begin, canonical mm)."""
    pl = np.asarray(fc.temple_prof_loop(), float)
    p_len, p_ang = _poly_turns(pl)
    po_amp, simple = _grid_amp_mm('temple-hex-bezels'), bool(fcap.simple2d(pl))
    stairs = int(((p_len < 8.0) & (p_ang > STAIR_DEG)).sum())
    conv = round(float(fc.eval_temple_abs_x(166.5, -17.5) - fc.eval_temple_abs_x(191.5, -17.5)), 2)
    cross = int(clips.crossed(neu['left_temporal'], neu['cranium_dome'] + neu['cranium_occipital'] + neu['left_ear_mic']
                              + neu['cranium_frontal'] + neu['left_maxilla'] + neu['left_orbital_pillar']))
    frame = _canon(neu['left_temporal'], fh.AMBER_GOLD)[::8]
    brow, crown = _canon(neu['cranium_frontal'], fh.SHELL_CF), _canon(neu['cranium_dome'], fh.CRANIUM_DARK)
    brow_mm, crown_mm = _apart(frame, brow[brow[:, 0] > 35.0][::4]), _apart(frame, crown[crown[:, 0] > 35.0][::8])
    ok = (po_amp <= FLAT_MM and simple and stairs == 0 and conv >= BULGE_MM
          and cross == 0 and BROW_GAP_MIN <= brow_mm <= BROW_GAP_MAX and CROWN_GAP_MIN <= crown_mm <= CROWN_GAP_MAX)
    return {'temple_ok': ok, 'temple_po_amp_mm': po_amp, 'temple_simple': simple,
            'temple_stairsteps': stairs, 'temple_convexity_mm': conv, 'temple_cross': cross,
            'temple_brow_3d_mm': brow_mm, 'temple_crown_3d_mm': crown_mm}


#: The jaw: the step between its two frames' laws and the front frame's gap to the chin, the most (mm).
JAW_STEP_MM, JAW_CHIN_MM = 0.15, 2.2


def jaw(ma):
    """The jaw's two frames: amber and bolted both, apart, on one surface at their seam; known(form: points along that seam,
    canonical mm)."""
    jp = fl.lower_jaw_and_oled_panels()
    straight = all(any(c == fh.AMBER_GOLD for _t, c in jp[k]) and any(c == fh.BOLT_RIM for _t, c in jp[k])
                   for k in ('jaw_amber_front_L', 'jaw_amber_rear_L'))
    cross = int(clips.crossed(jp['jaw_amber_front_L'], jp['jaw_amber_rear_L']))
    step = round(max(abs(fcon.eval_jaw_front_x(fy, fz) - fcon.eval_jaw_rear_x(fy, fz))
                     for fy, fz in ((108.0, 12.0), (96.0, 16.0), (84.0, 20.0), (74.0, 24.0))), 3)
    ok = bool(straight and cross == 0 and step <= JAW_STEP_MM and ma['jaw_chin_3d_gap_mm'] <= JAW_CHIN_MM)
    return {'jaw_ok': ok, 'jaw_straight_ok': straight, 'jaw_seam_cross': cross, 'jaw_seam_x_step_mm': step}


#: The nose: its bridge off a straight line (mm rms, most), its columella (deg), how far the nasion bulges and the
#: bridge sags and how far it stands over the brows at the glabella, the most (mm).
BRIDGE_RMS_MM, BRIDGE_OFF_MM, COLUMELLA_MIN, COLUMELLA_MAX = 0.20, 0.40, 38.0, 45.0
NASION_MM, SAG_MM, GLABELLA_MM = 0.60, -0.45, 2.25


def nose(neu, ma):
    """The nose's bridge, straight by the midline, its columella, nasion and sag, and its steps over the cheeks and the
    brows; known(form: the straight bridge, canonical mm)."""
    po_amp, vn = _grid_amp_mm('face-nose'), _canon(neu['nasal_bridge'], fh.SHELL_CF)
    mid_b = vn[(np.abs(vn[:, 0]) < 1.5) & (vn[:, 1] >= 114.5) & (vn[:, 1] <= 131.5)]
    rl = np.array([NONE_MM])
    if len(mid_b) >= 4:
        sl, icp = np.polyfit(mid_b[:, 1], mid_b[:, 2], 1)
        rl = np.abs(mid_b[:, 2] - (sl * mid_b[:, 1] + icp))
    lin_rms, lin_max = round(float(np.sqrt(np.mean(rl ** 2))), 4), round(float(rl.max()), 4)
    profile = (po_amp <= FLAT_MM and lin_rms <= BRIDGE_RMS_MM and lin_max <= BRIDGE_OFF_MM
               and COLUMELLA_MIN <= ma['nose_columella_deg'] <= COLUMELLA_MAX
               and ma['nose_nasion_bulge_mm'] <= NASION_MM and ma['nose_bridge_sag_mm'] >= SAG_MM)
    base = bool(1.0 <= ma['icheek_nose_step_mm'] <= 2.0 and ma['nose_brow_glabella_step_mm'] <= GLABELLA_MM)
    return {'nose_profile_ok': profile, 'nose_po_amp_mm': po_amp, 'nose_bridge_lin_rms_mm': lin_rms, 'nose_bridge_lin_max_mm': lin_max,
            'nose_base_ok': base, 'icheek_nose_step_mm': ma['icheek_nose_step_mm'],
            'nose_brow_glabella_step_mm': ma['nose_brow_glabella_step_mm']}


#: The nostrils: the least triangles in their vaults and floors, how far the columella's foot stands
#: over the mouth (mm) and their half-widths and half-heights (front px), the least.
VAULT_TRIS, FLOOR_TRIS, FOOT_MM, NOSTRIL_RX, NOSTRIL_RY = 800, 48, 0.30, 14.5, 8.5


def nostrils(neu, ma):
    """The nostrils: two, vaulted and floored, as wide and high as they must be, the columella's foot over the mouth;
    known(form: that foot by the midline and the mouth under it, canonical mm)."""
    nhs = [h for h in ff.sculpt_nose_holes(fcon.active_holes('NOSE_LOOP'), fc.cfg().get('nose_wx', 1.0)) if not h[5]]
    ao_set, vn = frozenset(ff.NOSTRIL_AO_COLS), _canon(neu['nasal_bridge'], fh.SHELL_CF)
    vault = sum(1 for _t, c in neu['nasal_bridge'] if c in ao_set)
    floor = sum(1 for _t, c in neu['nasal_bridge'] if c == fold.NOSTRIL_FLOOR)
    foot = vn[(np.abs(vn[:, 0]) < 2.2) & (vn[:, 1] >= 99.5) & (vn[:, 1] <= 102.0)]
    sub_dz = round(float(foot[:, 2].max() - fl.eval_mouth_z(0.0, 100.5)) if len(foot) else -NONE_MM, 2)
    ok = (len(nhs) == 2 and vault >= VAULT_TRIS and floor >= FLOOR_TRIS and sub_dz >= FOOT_MM
          and ma['nostril_min_rx_px'] >= NOSTRIL_RX and ma['nostril_min_ry_px'] >= NOSTRIL_RY
          and bool(ma['nostril_arch_ok']) and ma['nostril_fn'] >= 32)
    return {'nostril_ok': ok, 'nostril_count': len(nhs), 'nostril_fillet_tris': vault,
            'nostril_floor_tris': floor, 'subnasale_mouth_dz_mm': sub_dz}


#: The eye: how far its display strays from a sphere, the cheek's gap before it, least and most, and beside it (mm); the
#: share of the cheek that may bend as a saddle (%).
SPHERE_MM, EYE_GAP_MIN, EYE_GAP_MAX, EYE_BESIDE_MM, CHEEK_SADDLE = 0.35, 0.5, 3.5, 0.05, 18.0


def eyes(ma, cf):
    """The eye's display round and clear of the cheek, the cheek and the forehead no saddle (`cf`: the curvature audit's)."""
    ok = (ma['eye_oled_sphericity_mm'] <= SPHERE_MM and EYE_GAP_MIN <= ma['medial_eye_z_gap_mm'] <= EYE_GAP_MAX
          and ma['medial_eye_x_gap_mm'] <= EYE_BESIDE_MM and cf['cheek_saddle_pct'] <= CHEEK_SADDLE
          and cf['forehead_saddle_pct'] <= 6.0)
    return {'eye_orbit_ok': ok, **{k: ma[k] for k in ('eye_oled_sphericity_mm', 'medial_eye_z_gap_mm', 'medial_eye_x_gap_mm')}}


#: A screw's tone, its red at least; the mouth's bend (1/mm) the most and its lips' width (mm) the least; a front cap's
#: longest triangle to its height and the plates' step at their seams (mm), the most.
SCREW_LIT, MOUTH_BEND, LIPS_MM, NEEDLE, SEAM_MM = 50, 0.05, 31.0, 45.0, 0.65


def screws(neu):
    """Screws seen on every bolted part, their tone lit."""
    return {'screws_ok': (fh.BOLT_RIM[0] >= SCREW_LIT and all(any(c == fh.BOLT_RIM for _t, c in neu[k])
                          for k in ('cranium_frontal', 'nasal_bridge', 'left_maxilla', 'left_temporal', 'oled_bezel')))}


def mouth(neu):
    """The mouth's display bent no tighter than it may be, glowing, its lips wide enough; known(form: its midline from foot to
    lip, canonical mm)."""
    from coaxial.graphics import lit
    from tools.render import face_built as fb
    po_amp, ys_m = _grid_amp_mm('face-oled-mouth'), np.arange(72.0, 106.5, 2.0)
    zs_m = [fl.eval_mouth_z(0.0, float(y)) for y in ys_m]
    d2_max = round(max(abs(zs_m[i + 1] - 2.0 * zs_m[i] + zs_m[i - 1]) / 4.0 for i in range(1, len(ys_m) - 1)), 4)
    mat = fb.lit_mesh({'oled_screen': neu['oled_screen'], 'oled_mouth_graphic': neu['oled_mouth_graphic']})[3]
    glow, lip_pts = bool(((mat & np.uint32(lit.GLOW)) != 0).any()), _canon(neu['oled_mouth_graphic'])
    lip_w_mm = round(float(lip_pts[:, 0].max() - lip_pts[:, 0].min()), 2)
    ok = bool(po_amp <= FLAT_MM and d2_max <= MOUTH_BEND and glow and lip_w_mm >= LIPS_MM)
    return {'mouth_ok': ok, 'mouth_po_amp_mm': po_amp, 'mouth_d2_max': d2_max, 'mouth_glow_ok': glow, 'mouth_lip_width_mm': lip_w_mm}


def mesh(ma, cf, sc):
    """The plates' caps without slivers, flips or needles, flush at their seams (`sc`: the seam audit's)."""
    return {'mesh_quality_ok': (ma['porcelain_sliver_tris'] <= 16 and ma['porcelain_flipped_nrm'] <= 32
                                and cf['front_max_asp'] <= NEEDLE and sc['seam_med_max_mm'] <= SEAM_MM)}
