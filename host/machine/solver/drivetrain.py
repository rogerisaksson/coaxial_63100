"""Wave-drive gearbox, brushless outrunner, switching-decimation, and elastic-cable solvers.

    wb = drivetrain.wave_box(diameter_m, efficiency, g_gpa, allow_mpa, rho_kg_m3, min_wall_m)
    wb = drivetrain.stated(row, g_gpa, allow_mpa, rho_kg_m3, min_wall_m)   # ... a bought box's own figures kept
    body, hub = drivetrain.nosed(diameter_m, long_m, nose_m, wall_m, fit)   # fit: play, print, pad, band, bush, least, disc, m
    kg = drivetrain.fitted(nose_m, hub, fit, clear_m, dense)
    kv = drivetrain.kv_from_flux(pole_pairs, flux_vs)
    tau = drivetrain.peak_torque(pole_pairs, flux_vs, amps)
    j = drivetrain.outrunner_inertia(mass_kg, can_m, ring_share, kv, kv_ref)
    loop_hz, step_s = drivetrain.control_rates(pwm_hz)
    wave, twist = drivetrain.cable_waves(radius_m, kg_m, ei_nm2, gj_nm2)

Pure functions of geometry, kinematics, and material constants (`math` alone): a motor's or a
gearbox's datasheet states outer dimensions, ratio, efficiency, backlash, and electromagnetic
windings, while the static compiler derives torsional compliance, shock capacity, preload drag,
carrier inertia, and explicit cable wave speeds through these laws.
"""
import math
from typing import NamedTuple

#: Hollow roller-race bore share `D_bore / D` of a pancake wave-drive housing (`1 - 0.7^2 = 0.51`).
BORE_SHARE = 0.70
#: Two-lobe Tresca shear root factor `(1 / 8)^3 = 1 / 512` and preload radial strain `1e-5 / 0.01`.
LOBE_SHEAR_INV = 512.0
#: FOC current-loop decimation from PWM carrier (`pwm / 20`) and mechanical step decimation (`loop / 5`).
FOC_DECIMATION, STEP_DECIMATION = 20.0, 5.0
#: Clamped-clamped Euler-Bernoulli fundamental mode factor `(beta_1 L)^2 = 4.73004^2`.
FIRST_CLAMPED_MODE = 22.37
#: Wave-drive axial length over bore, flexspline torsional ring divisor, cam bore share, and mesh loss share.
LENGTH_BORE_SHARE, RING_STIFFNESS_DIV, CAM_BORE_SHARE, FRICTION_LOSS_SHARE = 0.4, 35.0, 0.8, 0.2
#: Half-minute seconds per half-revolution (`60 / 2`) converting `rad/s` (`pi / 30`) to `rpm`.
RPM_HALF_TURN = 30.0


class WaveBox(NamedTuple):
    """Derived physical properties of a one-stage steel roller wave-drive gearbox."""
    length_share: float
    fill_share: float
    mass_kg: float
    stiffness_nm_rad: float
    shock_nm: float
    drag_nm: float
    input_j_share: float
    zeta: float
    friction_share: float
    mesh_rad_s: float


def wave_box(diameter_m, efficiency, g_gpa, allow_mpa, rho_kg_m3, min_wall_m):
    """Solve `WaveBox` mechanics from outer `diameter_m`, `efficiency`, and steel properties."""
    d, eff = float(diameter_m), float(efficiency)
    g_pa, allow_pa = float(g_gpa) * 1e9, float(allow_mpa) * 1e6
    d2 = d * d
    d3 = d2 * d
    fill = round(1.0 - BORE_SHARE * BORE_SHARE, 2)
    length_share = round(LENGTH_BORE_SHARE * BORE_SHARE, 2)
    mass_kg = fill * float(rho_kg_m3) * 0.25 * math.pi * length_share * d3
    r_b = 0.5 * BORE_SHARE
    rb3_over_l = (r_b * r_b * r_b) / length_share
    k_raw = (2.0 * math.pi / RING_STIFFNESS_DIV) * g_pa * float(min_wall_m) * rb3_over_l * d2
    stiffness = float(round(k_raw, -2))
    shock = round((allow_pa / LOBE_SHEAR_INV) * d3, 1)
    loss = 1.0 - eff
    drag = (loss * (g_pa * 1e-5) / LOBE_SHEAR_INV) * d3
    cam_d = CAM_BORE_SHARE * BORE_SHARE
    cam_d2 = cam_d * cam_d
    input_j = round(0.5 * cam_d2 * cam_d2, 2)
    return WaveBox(
        length_share=length_share,
        fill_share=fill,
        mass_kg=mass_kg,
        stiffness_nm_rad=stiffness,
        shock_nm=shock,
        drag_nm=drag,
        input_j_share=input_j,
        zeta=round(3.0 * loss, 4),
        friction_share=round(FRICTION_LOSS_SHARE * loss, 4),
        mesh_rad_s=round(FRICTION_LOSS_SHARE * loss, 4),
    )


def stated(row, g_gpa, allow_mpa, rho_kg_m3, min_wall_m):
    """The `WaveBox` of a gearbox's datasheet `row`: solved from its diameter and its efficiency (`wave_box`), what
    the row states of the unit itself laid over that - a bought box's own mass (`mass_kg`), the torque it takes
    momentarily (`shock_nm`) and its length (`length_m`, a share of its diameter); a row that states none of
    them is as solved."""
    box = wave_box(row['diameter_m'], row['efficiency'], g_gpa, allow_mpa, rho_kg_m3, min_wall_m)
    over = {k: float(row[k]) for k in ('mass_kg', 'shock_nm') if k in row}
    if 'length_m' in row:
        over['length_share'] = float(row['length_m']) / float(row['diameter_m'])
    return box._replace(**over)


def nosed(diameter_m, long_m, nose_m, wall_m, fit):
    """((radius, length) m of a bought unit's still body, of its joint's hub): a unit `diameter_m` round and
    `long_m` long whose output's end is a still nose (`nose_m`: its diameter, its length) round a small turning
    flange. The body is the unit less its nose. The hub is the outgoing link's cap over a collar of the incoming
    link's housing round the nose: the collar `play_m` off the nose and a printed wall `print_m` thick, a layer
    of elastomer `pad_m` and a steel band `band_m` round it, the bush's wall `bush_m`, then the cap's rim, a
    printed wall again. The hub is as long as the nose with the disc `disc_m` on its flange and no shorter than
    the fit that catches the cap's flange: the housing's front wall `wall_m` - which the unit hangs in -, the
    cap's flange and its keeper - `least_m` each -, the bush's flange and a ring of the same, a shim under each on
    its layer of elastomer, the unit's play. The hub's first part is that wall, still; the cap turns. `fit`: those
    (play_m, print_m, pad_m, band_m, bush_m, least_m, disc_m)."""
    play_m, print_m, pad_m, band_m, bush_m, least_m, disc_m = fit
    nose_d, nose_l = float(nose_m[0]), float(nose_m[1])
    radius = 0.5 * nose_d + play_m + print_m + pad_m + band_m + bush_m + print_m
    catch = wall_m + 2.0 * (pad_m + band_m + bush_m + least_m) + play_m
    return (0.5 * float(diameter_m), float(long_m) - nose_l), (radius, max(nose_l + disc_m, catch))


def fitted(nose_m, hub, fit, clear_m, dense):
    """The mass, kg, of what a bought unit's joint is fitted with at its least sizes (`nosed`, its `fit`): the cap - its rim as
    long as the hub, its flange -, the keeper round its ties' bores `clear_m`, the flanged bush and its ring, the
    two shims and the journal's band, the elastomer under them, the disc on the unit's flange. `dense`: kg/m3 of
    the print, the bush, the elastomer, steel and the disc's metal."""
    print_kg, bush_kg, pad_kg, steel_kg, disc_kg = dense
    play_m, print_m, pad_m, band_m, bush_m, least_m, disc_m = fit
    nose_d = float(nose_m[0])
    journal = 0.5 * nose_d + play_m + print_m + pad_m + band_m               # the bush's bore's radius
    bush, inner = journal + bush_m, journal + bush_m + print_m               # the bush's outside; the rim's, the faces' inner
    outer = inner + least_m

    def ring(a, b):
        return math.pi * (b * b - a * a)
    face = ring(inner, outer)
    cap = ring(bush, inner) * hub[1] + face * least_m
    keeper = ring(inner + play_m, outer + play_m + clear_m + print_m) * least_m
    sleeve = ring(journal, bush) * least_m + ring(bush, outer) * bush_m + face * bush_m
    shims = 2.0 * face * band_m + ring(journal - band_m, journal) * least_m
    soft = 2.0 * face * pad_m + ring(journal - band_m - pad_m, journal - band_m) * least_m
    disc = 0.25 * math.pi * nose_d * nose_d * disc_m
    return print_kg * (cap + keeper) + bush_kg * sleeve + steel_kg * shims + pad_kg * soft + disc_kg * disc


def kv_from_flux(pole_pairs, flux_vs):
    """Three-phase SVPWM line-to-line velocity constant, rpm/V, from `pole_pairs` and `flux_vs`."""
    return RPM_HALF_TURN / (math.pi * math.sqrt(3.0) * float(pole_pairs) * float(flux_vs))


def peak_torque(pole_pairs, flux_vs, amps):
    """Three-phase PMSM electromagnetic torque `1.5 * p * lambda * I_q`, N m."""
    return 1.5 * float(pole_pairs) * float(flux_vs) * float(amps)


def held_top(drag, kt, viscous, amps):
    """A drive's steady top, rad/s, on a clamp of `amps`: where they turn, through its torque constant
    `kt`, all of its quadratic `drag` and its `viscous` loss."""
    return (math.sqrt(viscous * viscous + 4.0 * drag * kt * amps) - viscous) / (2.0 * drag)


def noload_rad_s(volts, pole_pairs, flux_vs):
    """Unloaded SVPWM mechanical ceiling speed `V_dc / (sqrt(3) * p * lambda)`, rad/s."""
    return float(volts) / (math.sqrt(3.0) * float(pole_pairs) * float(flux_vs))


def outrunner_inertia(mass_kg, can_m, ring_share, kv=None, kv_ref=None):
    """Outrunner rotor inertia, kg m^2, from can diameter, mass, and pole-ring scaling."""
    r = 0.5 * float(can_m)
    scale = 1.0
    if kv is not None and kv_ref is not None and float(kv) > float(kv_ref):
        scale = (float(kv_ref) / float(kv)) ** (1.0 / 6.0)
    j = float(ring_share) * scale * float(mass_kg) * r * r
    return round(j, -int(math.floor(math.log10(j))) + 2)


def control_rates(pwm_hz):
    """`(current_loop_hz, world_step_s)` decimated from inverter switching frequency `pwm_hz`."""
    loop_hz = float(pwm_hz) / FOC_DECIMATION
    return loop_hz, round(STEP_DECIMATION / loop_hz, 6)


def joint_viscous(min_efficiency):
    """Passive drivetrain viscous joint damping, N m s/rad, from gearbox mechanical loss."""
    return round(3.0 * (1.0 - float(min_efficiency)), 4)


def cable_waves(radius_m, kg_m, ei_nm2, gj_nm2):
    """`(bending_wave_m2_s, torsion_wave_m_s)` Courant step scales for an elastic cable."""
    r, kgm = float(radius_m), float(kg_m)
    wave = 0.5 * math.pi * math.pi * math.sqrt(float(ei_nm2) / kgm)
    twist = 0.5 * math.pi * math.sqrt(2.0 * float(gj_nm2) / kgm) / r
    return wave, twist


def cable_damping(length_m, link_m, kg_m, ei_nm2, zeta):
    """`(first_rad_s, modal_nms, critical_nms)` Kelvin-Voigt joint damping of a clamped cable."""
    L, ell, kgm = float(length_m), float(link_m), float(kg_m)
    first = FIRST_CLAMPED_MODE / (L * L) * math.sqrt(float(ei_nm2) / kgm)
    crit = 2.0 * float(ei_nm2) / (ell * first)
    return first, float(zeta) * crit, crit
