"""One face round against robot_face_1: pictures, diffs, the user's standing requirements checked.

Run between iterations, and after every compaction, before any face work is reported:

    python -X utf8 -m tools.render.face_round --ref-dir DIR --out DIR [--against EARLIER_DIR] [--skip STAGES]

Every stage runs in this one process, one raster at a time (a raster process holds ~4.7 GB of commit charge).
The report (round.md, numbers in round.json) opens on the user's standing practices (face_rules.PRACTICES), then
every requirement (face_rules.CHECKS) PASS or FAIL beside its value and, with --against, its value last round.
"""
import argparse
import json
import pathlib
import time

#: The stages of a round, in the order they run.
STAGES = ('shots', 'diffs', 'gaps', 'seams', 'eyes', 'profile', 'frames', 'pixels', 'cast', 'guards')
#: What a round leaves beside its pictures: its numbers and its report; and the pictures its readers open, ours beside the
#: reference in front and from the side, and the side's part ids.
ROUND_JSON, ROUND_MD = 'round.json', 'round.md'
FRONT_PNG, SIDE_PNG, SIDE_IDS_PNG = 'ref_ours_front.png', 'ref_ours_side.png', 'ids_side.png'
#: The pictures diffed and zoomed (face_diffs.REGIONS), by the name of their reference | ours file.
DIFFED = ('front', 'side', 'persp')


def _guards():
    from tools.render import face_audit as fa, face_built as fb, face_invariants as fi
    fm, ma = fi.form_invariants_audit(), fa.mesh_and_seam_audit()
    out = {k: fm.get(k) for k in ('all_form_ok', 'tiara_ok', 'crown_arch_ok', 'nose_profile_ok', 'nose_base_ok',
                                  'nostril_ok', 'eye_orbit_ok', 'mesh_quality_ok', 'subnasale_mouth_dz_mm')}
    out.update({k: ma.get(k) for k in ('icheek_nose_step_mm', 'medial_eye_z_gap_mm', 'porcelain_sliver_tris',
                                       'porcelain_flipped_nrm')})
    out['crossings'] = int(fb.preset_crossings('neutral'))
    from tools.render import face_cranium as fc, face_cut, face_gaps, face_laid as fl
    out['over_planes_mm'] = round(face_gaps.over_planes({**fl.frontal_panels(), **fl.cheek_and_nose_panels()}), 3)
    out['free_edge_bow_px'] = max(face_cut.bows(fc.cache_key()).values(), default=0.0)
    return out


def _pixels(ref_dir, out):
    from tools.render import face_pixels
    rep = face_pixels.measure(ref_dir, str(out / 'pixels'))
    return {'mean_err_pct': round(100 * rep['mean_err'], 3),
            'views': {v: round(100 * d['err'], 3) for v, d in rep['views'].items()}}


def _diffs(out):
    from tools.render import face_diffs
    return {v: face_diffs.write(v, out / f'ref_ours_{v}.png', out) for v in DIFFED if (out / f'ref_ours_{v}.png').exists()}


def run(ref_dir, out, skip=()):
    """Every stage not in `skip`, its results and seconds (a skipped stage keeps what the round already in `out`
    measured, as its pictures stay); the requirements judged; round.json written."""
    from tools.render import face_cast, face_eyes, face_frames, face_gaps, face_profile, face_rules, face_seams, face_shots
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    kept = json.loads((out / ROUND_JSON).read_text(encoding='utf-8')) if (out / ROUND_JSON).exists() else {}
    res: dict = {'seconds': {}, **{s: kept[s] for s in skip if s in kept}}
    steps = {'shots': lambda: face_shots.shoot(ref_dir, out),
             'diffs': lambda: _diffs(out),
             'gaps': face_gaps.measure,
             'seams': lambda: face_seams.measure(out),
             'eyes': lambda: face_eyes.measure(out / FRONT_PNG, out),
             'profile': lambda: face_profile.measure(out / SIDE_PNG, out / SIDE_IDS_PNG),
             'frames': lambda: face_frames.measure(out),
             'pixels': lambda: _pixels(ref_dir, out),
             'cast': lambda: face_cast.measure(ref_dir, out),
             'guards': _guards}
    for name in STAGES:
        if name in skip:
            continue
        t = time.time()
        res[name] = steps[name]()
        res['seconds'][name] = round(time.time() - t, 1)
        print('  %-8s %6.1f s' % (name, res['seconds'][name]), flush=True)
    res['rules'] = face_rules.evaluate(res)
    (out / ROUND_JSON).write_text(json.dumps(res, indent=1, default=str), encoding='utf-8')
    return res


def _fmt(v):
    return '-' if v is None else ('%.3f' % v if isinstance(v, float) else str(v))


def _numbers(res):
    """The report's lines on the stages' numbers, the cast's aside."""
    lines, cam = [], res.get('shots', {}).get('camera')
    if cam:
        lines.append("- **3/4 camera (robot_face_1's own, from its two pictures; the preset's drift from it, our screws' depth off its)**: `%s`" % json.dumps(
            {k: cam.get(k) for k in ('turn_deg', 'from_below_deg', 'roll_deg', 'distance_mm', 'preset_drift_px', 'residuals_px')}))
    for name in (n for n in ('pixels', 'eyes', 'profile', 'guards') if n in res):
        body = {k: v for k, v in res[name].items() if k != 'rows'} if isinstance(res[name], dict) else res[name]
        lines.append('- **%s**: `%s`' % (name, json.dumps(body, default=str)))
    if 'gaps' in res:
        gaps = res['gaps']
        lines.append('- **gaps (all seams, mm in space)**: `%s`' % json.dumps(gaps['all']))
        lines.append('- **shells**: `%s`' % json.dumps(gaps['shells']))
        lines.append('- **crumples (flipped curvature, %% of interior edges)**: `%s`' % json.dumps(gaps['crumples']))
        lines.append('- **flush (caps apart at the seam, mm; the worst seam)**: `%s`' % json.dumps(gaps.get('flush')))
        lines += ['  - %s: px %s, mm %s, step %s, offset %s' % (k, v['px'], v['mm'], v['step_mm'], v.get('offset_mm'))
                  for k, v in gaps['seams'].items()]
    if 'frames' in res:
        lines.append('- **frames (the shift each picture wants px; the one move mm across, up, forward; what it leaves the pictures apart px)**:')
        lines += ['  - %s: %s, move %s, apart %s' % (k, json.dumps(v['shift_px']), v.get('move_mm'), v.get('disagree_px'))
                  for k, v in res['frames'].items()]
    return lines


def _cast_told(cast):
    """The report's lines on the pictures `cast` back onto the head."""
    lines = ["- **cast (robot_face_1's pictures laid back on the head; points no picture's head covers %%, painted from the "
             'twin %%, classed differently by two pictures %%)**: `%s`' % json.dumps({k: cast.get(k) for k in ('unseen_pct', 'mirrored_pct', 'apart')}),
             '  - repainted through each camera, its own picture painting first (pixels off %%: head, neck; master %s, %s %% of the points '
             'carved to its silhouette, %s of its pixels lifted): %s' % (cast.get('master'), cast.get('carved_pct'), cast.get('lifted'), ', '.join(
                 '%s %.3f, %.3f' % (v, r['head']['off_pct'], r['neck']['off_pct']) for v, r in cast.get('off', {}).items()))]
    if cast.get('warp'):
        lines.append("  - points moved to the pictures' outlines in %d rounds (outlines apart %%, before -> after): %s; parts moved over 4 mm "
                     '(median, ninth decile mm): %s' % (cast['warp']['rounds'], ', '.join('%s %.2f -> %.2f' % (v, a, b) for v, (a, b) in cast['warp']['misfit'].items()),
                                                        json.dumps({k: m for k, m in cast['warp']['moved_mm'].items() if m[1] > 4.0})))
    return lines + ['  - %s: %s' % (n, ', '.join('%s dz %+.1f mm, alike %.3f -> %.3f (lift %.3f)' % (pair, r['dz_mm'], r['agree'], r['best'], r['lift'])
                                                 for pair, r in rows.items()) or 'no two classes seen') for n, rows in cast['plates'].items()]


def report(res, out, earlier=None):
    """round.md in `out`: practices, requirements (beside last round's values with `earlier`), stage numbers, files."""
    from tools.render import face_rules
    before = {r[0]: r[2] for r in (earlier or {}).get('rules', ())}
    lines = ['# Face round against robot_face_1', '', '## Standing practices', '']
    lines += ['- ' + p for p in face_rules.PRACTICES]
    lines += ['', '## Requirements', '', '| verdict | requirement | value | bound | last round |', '|---|---|---|---|---|']
    for key, text, v, how, bound, verdict in res['rules']:
        lines.append('| %s | %s (`%s`) | %s | %s %s | %s |' % (verdict, text, key, _fmt(v), how, _fmt(bound), _fmt(before.get(key))))
    lines += ['', '## Numbers', ''] + _numbers(res) + (_cast_told(res['cast']) if 'cast' in res else [])
    lines += ['', '## Pictures', '']
    lines += ['- ' + p.name for p in sorted(pathlib.Path(out).glob('*.png'))]
    (pathlib.Path(out) / ROUND_MD).write_text('\n'.join(lines) + '\n', encoding='utf-8')


def main(argv=None):
    """Run a round, write its report, print the requirements that fail; exit 1 while any does."""
    ap = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    ap.add_argument('--ref-dir', required=True, help="robot_face_1's reference pictures")
    ap.add_argument('--out', required=True, help="this round's directory: pictures, round.md and round.json")
    ap.add_argument('--against', help="an earlier round's directory: its values beside this round's")
    ap.add_argument('--skip', default='', help='stages left out, comma-separated: ' + ', '.join(STAGES))
    args = ap.parse_args(argv)
    earlier = json.loads((pathlib.Path(args.against) / ROUND_JSON).read_text(encoding='utf-8')) if args.against else None
    res = run(args.ref_dir, args.out, {s.strip() for s in args.skip.split(',') if s.strip()})
    report(res, args.out, earlier)
    failing = [r for r in res['rules'] if r[-1] == 'FAIL']
    for key, text, v, how, bound, _verdict in failing:
        print('FAIL %-18s %s %s %s  - %s' % (key, _fmt(v), how, _fmt(bound), text))
    print('%d of %d requirements fail; report: %s' % (len(failing), len(res['rules']), pathlib.Path(args.out) / ROUND_MD))
    return 1 if failing else 0


if __name__ == '__main__':
    raise SystemExit(main())
