"""Declarative JSON loader and atomic writer for calibrated face CAD parameters and contours."""
import json
import os
import pathlib
from typing import Any

#: Which of a hole's numbers is a whole one where told so, its place in the row.
HOLE_COUNT = 5

CALIBRATION_PATH = pathlib.Path(__file__).with_name('face_calibration.json')


#: The front picture's midline (px), about which the face is symmetric, and how far (px) an outline may be drawn off its
#: trace there by straight lines.
MID_PX, TRACE_PX = 450.0, 0.62
#: The greatest difference one byte carries in a packed table or outline (-128 marks a wider one).
BYTE = 126
#: The byte that says the number after it takes two bytes, too long for one: a hull's, or a contour's step.
IN_TWO = -128
#: The build whose head this is, named before the body is read (`mechatronics.COAX`, read with it).
HEAD_BUILD = 'gynoid_mesomorph_medium_coax'


def load_calibration() -> dict[str, Any]:
    """Read `face_calibration.json` as `{tuning, contours_packed, panel_holes_px, seam_gaps_mm}`."""
    raw = json.loads(CALIBRATION_PATH.read_text(encoding='utf-8'))
    holes = {
        k: tuple(
            tuple(int(v) if i == HOLE_COUNT and float(v).is_integer() else float(v) for i, v in enumerate(h))
            for h in vs
        )
        for k, vs in raw['panel_holes_px'].items()
    }
    return {
        'tuning': {k: float(v) for k, v in raw['tuning'].items()},
        'contours_packed': str(raw['contours_packed']),
        'panel_holes_px': holes,
        'seam_gaps_mm': {k: float(v) for k, v in raw.get('seam_gaps_mm', {}).items()},
    }


def _tuning_merged(raw, tuning):
    """The tuning told over the one held, its knobs in the order they stood."""
    ks = list(raw['tuning'])
    merged = {k: round(float(tuning[k]), 4) for k in ks if k in tuning}
    for k, v in tuning.items():
        if k not in merged:
            merged[k] = round(float(v), 4)
    raw['tuning'] = merged


def update_calibration(tuning=None, contours_packed=None, panel_holes_px=None, seam_gaps_mm=None) -> None:
    """Atomically update one or more sections of `face_calibration.json`."""
    raw = json.loads(CALIBRATION_PATH.read_text(encoding='utf-8'))
    if tuning is not None:
        _tuning_merged(raw, tuning)
    if contours_packed is not None:
        raw['contours_packed'] = str(contours_packed)
    if panel_holes_px is not None:
        raw['panel_holes_px'] = {
            k: [[round(float(h[0]), 1), round(float(h[1]), 1), round(float(h[2]), 2),
                 round(float(h[3]), 2), round(float(h[4]), 3),
                 int(round(float(h[5]))) if float(h[5]).is_integer() else round(float(h[5]), 3)]
                for h in vs]
            for k, vs in panel_holes_px.items()
        }
    if seam_gaps_mm is not None:
        raw['seam_gaps_mm'] = {k: round(float(seam_gaps_mm[k]), 3) for k in sorted(seam_gaps_mm)}
    tmp = CALIBRATION_PATH.with_name(f'{CALIBRATION_PATH.name}.{os.getpid()}.tmp')
    try:
        tmp.write_text(json.dumps(raw, indent=2) + '\n', encoding='utf-8', newline='\n')
        os.replace(tmp, CALIBRATION_PATH)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
