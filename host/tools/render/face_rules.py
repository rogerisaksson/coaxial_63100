"""The user's standing face requirements, stated and checked by every face round, never asked twice."""

#: How the face is worked on, as the user has had to say again and again; every round's report opens on these.
PRACTICES = (
    'Run a face round and read its pictures before every claim and after every compaction: diff against '
    'robot_face_1 first, and never report what a picture contradicts.',
    "The user's stated form wins over the pixel metric.",
    'Model from the reference, never by tweaking: edge detection on robot_face_1, landmarks triangulated from its '
    'front, side and 3/4 pictures, planes and polygons through them; no law terms, Gaussian bumps, blends or seam '
    'targets pressed into a fit.',
    "Creases only where robot_face_1's shading breaks; every other edge and surface rounded.",
    "Compare through exactly robot_face_1's perspective and scale: its 3/4 camera solved from its own front and 3/4 "
    "pictures alone (its screws' rays, mirror pairs equally deep: face_camera), held in face_ray's threeQuarter preset "
    'and never fitted together with our shape; what differs there is shape. The 3/4 picture is the master, exact; the '
    'front, side and back pictures best effort.',
    'Keep the machine alive: at most two raster processes at once, the commit charge checked before every heavy '
    'run with 25 GB left free, heavy runs one after another.',
    "Every panel is a printed shell: its edge folded over a round into a wall in the panel's tone, at least 1.8 mm "
    'thick, never a sheet.',
    "The black between the panels as wide as robot_face_1's, seam by seam (face_seams: its pictures and ours split "
    'alike along their dark), never one gap pressed on every seam.',
    "Eyes as compact as robot_face_1's, never drawn out toward the temples.",
    'The inner cheek next to the nose never stands out or hides the nose seam from the side; under the eyes the '
    "cheeks stand as deep as robot_face_1's.",
    'Nose: the Y toward the forehead visible; no folds across its rows; nostrils bored upward toward the bridge, '
    "softly rounded, never decals or black holes, at the reference's size and arched inward; the tip rounded; the "
    "upper-lip edge just under the nostril; a small white lip at the septum's foot, never hooked.",
    'No crumpled or smeared surfaces: plates are planes or smooth rounds, never numerics converged by force.',
    'The mouth display sits under the plates around its upper lip, never level with them or standing out.',
    "The nose's upper bridge, before its Y, low enough that the far eye shows past it in 3/4; where the diamond, the "
    "brows and the nose's screw meet nothing stands out.",
    "The plates' polygons around the eyes as robot_face_1's; the eye's outer side trimmed to a short tail.",
    "The jaw frames' amber rims even and true, never warped.",
    'The white brow plate convex all over, no lip turned up toward the tiara; no eyelid edge standing out: a '
    "plate's rim only falls to its neighbour, never rises.",
    "The mouth display's top right under the nose's base, no step in between; the facets' creases where "
    "robot_face_1's 3/4 picture has them.",
    "Every surface a facet and every edge a line, nothing crumpled: a plate's free edges robot_face_1's straight "
    "lines in its 3/4 picture laid onto the facets, never the trace's steps; its screws where that picture has them.",
)

#: What a round measures against a bound: key, the requirement, the round's number (a dotted path in its results),
#: how it compares, the bound.
CHECKS = (
    ('persp_camera', "The 3/4 view through robot_face_1's own camera: the preset lays its screws and lenses within "
     '2 px of their fresh solve from its two pictures (px).', 'shots.camera.preset_drift_px', '<=', 2.0),
    ('screws_seen', "Every screw as deep as robot_face_1's 3/4 picture shows it over its place in front (the one "
     'furthest off, mm).', 'shots.camera.screws_off_max_mm', '<=', 1.5),
    ('seam_black', "The black between the panels as wide as robot_face_1's on every seam in front (the worst seam's "
     'width off its, as a share).', 'seams.front_worst', '<=', 0.15),
    ('seam_black_persp', "The black between the panels as robot_face_1's in 3/4, the master view (the worst seam's width "
     'off its, as a share).', 'seams.persp_worst', '<=', 0.25),
    ('shell_walls', "No panel edge painted the gap's dark: every wall in its panel's tone (dark wall triangles).",
     'gaps.shells.dark_walls', '<=', 0),
    ('shell_thick', 'Every panel at least 1.8 mm thick (the thinnest, mm).', 'gaps.shells.min_thick_mm', '>=', 1.8),
    ('eyes_overlap', "The eye openings overlap robot_face_1's (IoU of the worse eye).", 'eyes.min_iou', '>=', 0.92),
    ('eyes_compact', "Eyes as compact as robot_face_1's, never drawn out past it toward the temples: width over "
     'height at most 6 % over its (the worse eye).', 'eyes.max_aspect_over', '<=', 0.06),
    ('cheek_nose_depth', "The inner cheek at robot_face_1's depth along the nose seam (side view, largest offset, mm).",
     'profile.nose_seam.max_abs', '<=', 1.5),
    ('cheek_outer_depth', "The inner cheek at robot_face_1's depth along the outer seam (side view, largest offset, "
     'mm).', 'profile.outer_seam.max_abs', '<=', 1.5),
    ('no_crumples', 'No crumpled plate: at most 1 % of any cap\'s interior edges bend opposite ways at their two ends '
     '(the most crumpled plate, %).', 'gaps.crumples.max_flipped_pct', '<=', 1.0),
    ('rims_fall', 'No rim rises: the brows and the outer cheeks as built stand nowhere over their own planes, convex '
     'to their edges (the most along the normal, mm; the lips that stood there were 0.8 to 2.7).', 'guards.over_planes_mm',
     '<=', 0.25),
    ('edges_straight', "The plates' free edges straight in the 3/4 picture, as robot_face_1's are (the most a free side "
     'bows off its chord there, px).', 'guards.free_edge_bow_px', '<=', 1.0),
    ('lip_under_nose', "The mouth display's top right under the nose's base: the base stands over it by no more than "
     'the plates overhang it (mm).', 'guards.subnasale_mouth_dz_mm', '<=', 2.5),
    ('nose_seam_seen', 'The nose stands over the inner cheek so that the seam shows from the side (step at the seam, '
     'mm).', 'guards.icheek_nose_step_mm', '>=', 1.0),
    ('nose_no_tower', 'The nose never towers over the inner cheek (step at the seam, mm).', 'guards.icheek_nose_step_mm',
     '<=', 2.0),
    ('mouth_inset', 'The mouth display under the inner cheeks along its upper lip (their caps apart at the seam, '
     'median mm; - = the display under).', 'gaps.seams.icheek_L|mouth.offset_mm.1', '<=', -0.6),
    ('mouth_inset_even', 'The mouth display under the inner cheeks along its whole top edge, its corners too (the '
     'shallowest tenth of the seam, mm).', 'gaps.seams.icheek_L|mouth.offset_mm.2', '<=', -0.5),
    ('keystone_lean', "The keystone stands out no further than robot_face_1's from the brows' screws (its screw's "
     "depth over theirs, off robot_face_1's, mm).", 'shots.camera.keystone_lean_mm', '<=', 1.5),
    ('form_guards', 'Every form invariant holds (face_invariants.form_invariants_audit).', 'guards.all_form_ok', '==',
     True),
    ('no_crossings', 'No crossing parts in the neutral preset.', 'guards.crossings', '<=', 0),
)


def value(results, path):
    """The number at dotted `path` in a round's results (a part in digits indexes a list), None where the round did
    not measure it."""
    cur = results
    for part in path.split('.'):
        if isinstance(cur, list) and part.isdigit() and int(part) < len(cur):
            cur = cur[int(part)]
        elif isinstance(cur, dict) and part in cur:
            cur = cur[part]
        else:
            return None
    return cur


def evaluate(results):
    """[(key, requirement, value, how, bound, verdict)] for every check: PASS, FAIL or n/a (not measured)."""
    out = []
    for key, text, path, how, bound in CHECKS:
        v = value(results, path)
        if v is None:
            verdict = 'n/a'
        else:
            ok = v <= bound if how == '<=' else (v >= bound if how == '>=' else v == bound)
            verdict = 'PASS' if ok else 'FAIL'
        out.append((key, text, v, how, bound, verdict))
    return out
