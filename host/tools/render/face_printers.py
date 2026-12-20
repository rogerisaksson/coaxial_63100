"""The printers the plates are laid for and the filaments the panels are printed in."""
from typing import Any

#: Commercial FDM printer profiles (`bed_mm`, `exclude_mm`, `nozzle_mm`, `layer_mm`, `max_overhang_deg`, `gap_mm`, `margin_mm`, `flow_mm3_s`, `xy_hole_comp_mm`).
PRINTERS: dict[str, dict[str, Any]] = {
    'corexy_256': {'label': 'CoreXY 256 mm, enclosed', 'bed_mm': (256.0, 256.0, 250.0), 'exclude_mm': (18.0, 28.0),
                  'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 14.0, 'xy_hole_comp_mm': 0.15},
    'corexy_256_fast': {'label': 'CoreXY 256 mm, enclosed, fast', 'bed_mm': (256.0, 256.0, 250.0), 'exclude_mm': (18.0, 28.0),
                  'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 16.0, 'xy_hole_comp_mm': 0.14},
    'bedslinger_256': {'label': 'Bed slinger 256 mm, open', 'bed_mm': (256.0, 256.0, 256.0), 'exclude_mm': (0.0, 0.0),
                 'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 48.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 14.0, 'xy_hole_comp_mm': 0.16},
    'bedslinger_180': {'label': 'Bed slinger 180 mm, open', 'bed_mm': (180.0, 180.0, 180.0), 'exclude_mm': (0.0, 0.0),
                      'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 48.0, 'gap_mm': 4.5, 'margin_mm': 4.5, 'flow_mm3_s': 12.0, 'xy_hole_comp_mm': 0.16},
    'bedslinger_250': {'label': 'Bed slinger 250 by 210 mm, open', 'bed_mm': (250.0, 210.0, 220.0), 'exclude_mm': (0.0, 0.0),
                  'nozzle_mm': 0.4, 'layer_mm': 0.15, 'max_overhang_deg': 48.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 12.0, 'xy_hole_comp_mm': 0.15},
    'corexy_250': {'label': 'CoreXY 250 by 220 mm, enclosed', 'bed_mm': (250.0, 220.0, 270.0), 'exclude_mm': (0.0, 0.0),
                       'nozzle_mm': 0.4, 'layer_mm': 0.15, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 15.0, 'xy_hole_comp_mm': 0.14},
    'corexy_350': {'label': 'CoreXY 350 mm, enclosed', 'bed_mm': (350.0, 350.0, 330.0), 'exclude_mm': (0.0, 0.0),
                     'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 50.0, 'gap_mm': 5.0, 'margin_mm': 6.0, 'flow_mm3_s': 18.0, 'xy_hole_comp_mm': 0.15},
    'enclosed_256': {'label': 'Enclosed 256 mm FDM, heated chamber', 'bed_mm': (256.0, 256.0, 250.0), 'exclude_mm': (18.0, 28.0),
                     'nozzle_mm': 0.4, 'layer_mm': 0.16, 'max_overhang_deg': 45.0, 'gap_mm': 5.0, 'margin_mm': 5.0, 'flow_mm3_s': 14.0,
                     'xy_hole_comp_mm': 0.15, 'chamber_c': 60.0},
    'generic_220': {'label': 'Generic 220 FDM', 'bed_mm': (220.0, 220.0, 250.0), 'exclude_mm': (0.0, 0.0),
                    'nozzle_mm': 0.4, 'layer_mm': 0.20, 'max_overhang_deg': 45.0, 'gap_mm': 6.0, 'margin_mm': 6.0, 'flow_mm3_s': 10.0, 'xy_hole_comp_mm': 0.18},
}

#: Filament group density, effective fill ratio, cosmetic flag and overhang cap (deg).
GROUP_MATERIALS: dict[str, dict[str, Any]] = {
    'porcelain_white': {'polymer': 'PLA-Matte', 'density': 1.24, 'fill': 0.42, 'cosmetic': True, 'cap_deg': 48.0},
    'amber_gold': {'polymer': 'PLA-Silk/PETG', 'density': 1.25, 'fill': 0.45, 'cosmetic': True, 'cap_deg': 48.0},
    'graphite_dark': {'polymer': 'PETG-CF/PLA-CF', 'density': 1.26, 'fill': 0.48, 'cosmetic': False, 'cap_deg': 50.0},
    'carbon_structural': {'polymer': 'PAHT-CF', 'density': 1.18, 'fill': 0.58, 'cosmetic': False, 'cap_deg': 50.0},
}
PRINT_ORDER = ('porcelain_white', 'amber_gold', 'graphite_dark', 'carbon_structural')


def printer_spec(name='corexy_256', bed_mm=None, nozzle_mm=None, max_overhang_deg=None, gap_mm=None):
    """Return a mutable commercial printer specification with optional field overrides."""
    key = str(name).lower().replace('-', '_').replace(' ', '_')
    if key not in PRINTERS:
        raise ValueError(f'Unknown printer {name!r}; valid: {sorted(PRINTERS)}')
    sp = {**PRINTERS[key], 'name': key}
    if bed_mm is not None:
        sp['bed_mm'] = tuple(float(x) for x in bed_mm)
    if nozzle_mm is not None:
        sp['nozzle_mm'] = float(nozzle_mm)
    if max_overhang_deg is not None:
        sp['max_overhang_deg'] = float(max_overhang_deg)
    if gap_mm is not None:
        sp['gap_mm'] = float(gap_mm)
    return sp
