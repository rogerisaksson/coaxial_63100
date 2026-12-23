"""The suite's acts as phases of the robot's text (`machine.texts.maneuver`).

    phases = acts.ACTS[op](params, released, at, modes, body)   # an act's phases

They are the robot's law's own quantities: an envelope's knee is its height (`modal`'s axial), where a
seat is seen the knee and ankle that land its hips on it (`figure.SEAT_Y`, `SEAT_R`, `HIP_DROP`), its
centre of mass where its posture puts it (`seated.com`). A contact's threshold is the robot's support's
own (`impedance.PROP_ON`, `waits.borne_rows`). A cross-fade is the furniture taking the robot - what
bears it panned to it (`ortho.MANIFOLDS`) - or its soles; a cascade or a gate a phase a node (no
reaction wheel of its arms); a recline its trunk's ramp; a pendulum its pelvis listed and turned onto its
hip; a seek its fists set on a seat over its shins.
"""
import math

from machine import libm
from machine.body import drives, figure
from machine.law import impedance, somatic
from machine.texts import ortho
from machine.moves import anatomy, leap, seated
from machine.stack import wrench
from machine.errors import MachineError
from machine.texts.acts_hands import over_seat, parted, sought
from machine.texts.acts_nodes import (ARMS, BUSES, ENVELOPES, LEGS, NODES, PLANTAR, SIDES, Phase, propped, sprung,
                                      weighs as _weighs)

#: The robot's ZMP's words (`modal`): let go, in its support.
NONE, SUPPORT = 0.0, 1.0
#: A row's grain, ms: the wire's.
GRAIN_MS = 1
#: A contact wavefront's frames as support buses.
WAVEFRONT = {':greater-trochanter-r': ':trochanter-lateral', ':greater-trochanter-l': ':trochanter-lateral',
             ':ischial-sacral': ':ischial-bilateral', ':scapular-dorsal': ':scapular-dorsal', ':occipital': ':occipital'}
#: The robot's pelvis's half-width across, m: its hips' height over what it lies on its side on
#: (`figure.BODY`).
LAIN = next(0.5 * abs(b[0] - a[0]) + r for seg, r, a, b in figure.BODY if seg == 'pelvis' and a[0] != b[0])
#: A recline is supine where the robot's soles bear less than this share of it: its centre of mass is then asked no less than
#: SUPINE_BACK of its sagittal mode behind where it stands.
SUPINE, SUPINE_BACK = 0.12, -1.2
#: Sat upright where the seat bears this share of the robot at least, its hands then in its lap; its arms' fold, of their
#: mode's unit, with its hands planted.
UPRIGHT, PLANTED_FOLD = 0.9, 0.2


def _curve(p):
    """The shape of an act's curve (`ortho.SHAPES`), linear unsaid."""
    shape = p.get('curve', ':linear').lstrip(':').replace('-', '_')
    if shape not in ortho.SHAPES:
        raise MachineError('refused: a %s curve; the robot\'s blends are %s' % (shape, ', '.join(ortho.SHAPES)))
    return shape


def _legs_to(joints, at, trunk, landing, sat, modes, body):
    """(knee, ankle) rad an envelope ends at: landed on the seat seen as its law presses it - the highest its top's
    telling allows (`at['level']`, `furniture.seen`), its seek the rest (`field.seek`) -, where the seat holds them once
    sat, or as its `joints` say."""
    if landing:
        pressed = impedance.PROP_ON * body['weight'] / modes['mode_axial_compression'][1]
        return seated.landed(seated.sat(at['seat'] + at.get('level', 0.0)) - pressed, at['behind'] - leap.MIDDLE, at['seat'],
                             trunk, at.get('stool'), at.get('hip_depth', 0.0))
    if sat:
        return at['knee'], at['ankle']
    return joints.get(':tibiofemoral', at['knee']), joints.get(':talocrural', at['ankle'])


def _arms_to(p, at, trunk, seen, sat, modes):
    """An envelope's arms' and pelvis's targets: one ahead and one behind over a seat seen, toward the thighs or over the seat
    before a recline, hanging once sat on fists that bore the robot."""
    reclines = seen and bool(at.get('reclines'))
    seat = {'mode_arm_swing': 0.0 if reclines or at.get('stool') else math.copysign(p.get('appendage-counterweight', {}).get('flexion-rad', 0.0), at['aside']),
            'mode_pelvis_turn': at['turn']}
    at['swung'] = seat['mode_arm_swing'] if seen else at.get('swung', 0.0)
    targets = {m: v * seen / modes[m][0] for m, v in seat.items()} if seen or sat else {}
    # no fists to seek: its hands toward its thighs as it comes down - braced from the start, its arms stood 71-94 deg back
    at['lap'] = reclines and not at.get('sought')
    targets.update((zip(ARMS, anatomy.on_thighs(modes, trunk)) if at['lap'] else over_seat(at.get('trunk', 0.0), modes))
                   if reclines else {})
    targets.update(dict.fromkeys(ARMS, 0.0) if sat and at.get('palmed') else {})
    return targets


def _envelope(p, at, modes, body):
    """An envelope: a phase to its targets along its curve over its time, its counterweight the robot's
    trunk's pitch, what bears it panned as it says (`manifold-pan`). A descent over a seen seat lands
    the robot's hips on it (`seated.landed`) pressed 5.7 mm (`impedance.PROP_ON`; 40 mm, it bore 2.5 of the
    robot and threw it off), its pelvis square to its edge (0.05-0.1 rad off, 11 docks of 20 fell), its arms
    one ahead and one behind, the seat's side's ahead (hanging, a hand met it in 34 docks of 50). Sat, a
    preload's knee and ankle are where the seat and the robot's soles hold them, its arms hanging - its fists
    off a seat they bore on (`acts_hands.sought`): swung 25 deg either way, a sole rose 58 mm and it fell; it
    slides the robot forward off the seat as the kernel's egress has it (`somatic.EGRESS_M_S`)."""
    stage = ENVELOPES[p['mode']]
    joints = dict(p.get('joint-targets', ()))
    trunk = p.get('axial-counterweight', {}).get('dc-offset-rad', 0.0)
    seen = stage == 'descent' and at['seat'] is not None
    sat = stage == 'preload' and at['seat'] is not None
    at['hip_depth'] = p.get('hip-depth', at.get('hip_depth', 0.0))
    at['knee'], at['ankle'] = _legs_to(joints, at, trunk, seen, sat, modes, body)
    at['leaned'] = (p['duration-ms'], _curve(p))
    # the robot's height only where it bends its knee: a preload's asked its seat's modelled 10 mm under where
    # it sat, its legs let go and its soles bore nothing in 20 ms
    targets = {'mode_axial_compression': seated.axial(at['knee'], modes, body)} if seen or ':tibiofemoral' in joints else {}
    targets['mode_sagittal_shift'], ms = (
        seated.preloaded(at['knee'], at['ankle'], trunk, at.get('trunk', 0.0), p['duration-ms'], _curve(p), modes, body=body)
        if sat else (seated.com(at['knee'], at['ankle'], trunk, modes, body), p['duration-ms']))
    targets.update(_arms_to(p, at, trunk, seen, sat, modes))
    targets.update({'mode_pitch_attitude': trunk / modes['mode_pitch_attitude'][0]} if 'axial-counterweight' in p else {})
    # held at the robot's rest's springs (`_paced`): at sagittal 300 its hips ended 2.8 cm back on the edge
    springs = {m: sprung(m, 1.0, 1.0, modes) for m in targets if m != 'mode_arm_swing'}
    return [Phase(stage, p['mode'], ms, ms, targets, springs, None, None, shape=_curve(p),
                  weighs=_weighs(p.get('manifold-pan')), slide=somatic.EGRESS_M_S if sat else None)]


def met(ps, seen):
    """(m/s, m) of a stunt's phases `ps` on the furniture `seen` (`furniture.seen`): the least speed its contacts let the
    robot meet what bears it at - inf where none says one - and how far over its telling its top may lie."""
    return min((p.met for p in ps if p.met is not None), default=math.inf), float(seen[6]) if len(seen) > 6 else 0.0


def _contact(p, then, at, modes, body):
    """A contact's threshold: a seat's, the robot's support's own (`impedance.PROP_ON`) - the acts it releases
    wait for it, the first laid at the descent's start, met no faster than it says (`max-impact-velocity-mps`,
    `Phase.met`) -; its soles', its share of the robot: the acts it releases wait till its soles bear it
    (`ortho.SOLES`); a limb prop's on one side (`acts_nodes.SIDES`), its share: the acts it releases wait till that
    limb bears it (`ortho.PALM_L`, `ortho.PALM_R`)."""
    plantar, side = p['sensor-bus'] in PLANTAR, SIDES.get(p['sensor-bus'])
    if not plantar and side is None and p['trigger-fz-ratio'] != impedance.PROP_ON:
        raise MachineError('refused: a seat bears the robot from %g of its weight (impedance.PROP_ON), not %g'
                           % (impedance.PROP_ON, p['trigger-fz-ratio']))
    waits = (('soles', p['trigger-fz-ratio']) if plantar else ('contact',) if side is None
             else (('palmar-l', 'palmar-r')[side], p['trigger-fz-ratio']))
    out = [phase for op, q, more in then for phase in ACTS[op](q, more, at, modes, body)]
    speed = p.get('max-impact-velocity-mps') if not plantar and side is None else None
    return [out[0]._replace(waits=waits, met=speed)] + out[1:] if out else out


def _settled(p, at, seat, ms, shape, modes, body):
    """The trunk's settling on the `seat` after a cross-fade onto it, back as it leaned over its descent, its time and curve;
    none where the act says none."""
    settle, (leaned, curve) = p.get('thoracic-settle-rad'), at.get('leaned', (ms, shape))
    at['trunk'] = settle if settle is not None and seat else at.get('trunk', 0.0)
    if settle is None or not seat:
        return []
    return [Phase('contact', 'settle', leaned, leaned, {
        'mode_pitch_attitude': settle / modes['mode_pitch_attitude'][0],
        'mode_sagittal_shift': seated.com(at['knee'], at['ankle'], settle, modes, body),
        **(dict(zip(ARMS, anatomy.on_thighs(modes, settle))) if at.get('lap') else {})}, {}, None, None, shape=curve)]


def _crossfade(p, then, at, modes, body):
    """A cross-fade: the furniture taking the robot - its ZMP let go, its knees held where its hips met the
    seat (bent on, its feet came off the floor: no height said, its descent's and its seek's kept - asked at the
    seat as told, 3 cm low, its legs let go under a spring still stiff, its thighs took it at the front edge and 10
    sits of 21 fell), its legs at its post-contact gain -, then its trunk settled
    on it, its centre of mass where it sits so (`seated.com`; left at its heels its law folded the robot over
    it and stood it up), back as it leaned over its descent, its time and curve, its legs still at their
    post-contact gain; or its soles, its ZMP engaged and its slide over the seat ended. Settled as the seat took the
    robot, or after it in its 0.32 s, its centre of mass asked 11 cm back at 5.4 m/s^2, its soles pushed its hips 2 cm
    up off it; at its rest's stiffness, its soles gripping, its legs lifted it off the lodge's loose 5 kg chair, slid it
    8 cm out and its trunk fell back 37 deg onto its fists, the chair tipped 11 deg: its sit passed 1 of 18 starts,
    19 of 21 so. On a seat no higher than the robot's popliteal height the robot lands on its heels and rises
    from its feet (`seated.landed`), and its legs keep the share its soles keep (`supported.legs`): let go
    while its soles bore 63 % of it, its dorsiflexed shanks shoved its pelvis forward at the seat's friction,
    45 N 0.40 m up, and tipped the lodge's loose low chair over its front legs in 4 starts of 9."""
    plantar, ms, shape = p['to-bus'] in PLANTAR, p['transfer-time-ms'], _curve(p)
    seat = not plantar and at['seat'] is not None
    at['knee'] = seated.knee(seated.sat(at['seat']), at['ankle']) if seat else at['knee']
    left = p.get('source-residual-weight', 0.0)
    kept = left * (p['from-bus'] in PLANTAR and seat and at['seat'] <= seated.POPLITEAL)
    post = libm.power(10.0, at.get('legs-db', 0.0) / 20.0)
    gain = 1.0 if plantar else post + kept * (1.0 - post)
    springs = {m: sprung(m, 1.0 if 'pelvis' in m else gain, 1.0, modes) for node in LEGS for m in NODES[node]}
    fade = Phase('contact', 'crossfade', ms, ms, {}, springs, SUPPORT if plantar else NONE, None, shape=shape,
                 weighs=_weighs(((p['from-bus'], left), (p['to-bus'], 1.0 - left))), slide=0.0 if plantar else None)
    at['weighs'] = fade.weighs
    return [fade] + _settled(p, at, seat, ms, shape, modes, body)


def _cascade(p, then, at, modes, body):
    """An impedance cascade: a phase a node in its order, its modes at its dB and damping ramp - the robot's
    arms held where they rest (`_resting`)."""
    gain, (z0, z1) = libm.power(10.0, p['stiffness-atten-db'] / 20.0), p['damping-ratio-ramp']
    return [Phase('rest', node, p['node-stagger-ms'], p['node-stagger-ms'], {},
                  {m: _resting(m, gain, z1 / z0, modes) for m in NODES[node]}, None, None)
            for node in p['propagation-order']]


def _resting(mode, gain, zeta, modes):
    """(stiffness, damping) of `mode` let go to `gain` of the robot's rest's, its arms held where they rest
    as a pressing contact's point is (`wrench.W_STILL`)."""
    held = mode == 'mode_arm_swing'
    return sprung(mode, wrench.W_STILL / wrench.W_POSTURE if held else gain, 1.0 if held else zeta, modes)


def _gates(p, then, at, modes, body):
    """Gates a node at a time: high-Z the robot's modes' springs none, closed-loop its rest's, what bears it
    panned where they say so (a wake's pan to its soles, 0.85, capped the seat at 0.15 of it as it sat
    upright: the handover's lean pans it, `supported.panned`)."""
    on = p['bridge-state'] == ':pwm-active-closed-loop'
    ms = p.get('torque-ramp-ms', p.get('torque-decay-ms'))
    return [Phase('wake' if on else 'rest', node, p['stagger-ms'], ms, {},
                  {m: sprung(m, 1.0, 1.0, modes) if on else _resting(m, 0.0, 1.0, modes) for m in NODES[node]},
                  None, None, weighs=_weighs(p.get('manifold-pan'))) for node in p['nodes']]


def _equilibrium(p, then, at, modes, body):
    """The robot's rest on the furniture: the acts it releases wait till it bears the robot
    (`impedance.PROP_ON`) and its dwell after."""
    if p['min-distributed-fz-ratio'] != impedance.PROP_ON:
        raise MachineError('refused: the furniture bears the robot from %g of its weight (impedance.PROP_ON), not %g'
                           % (impedance.PROP_ON, p['min-distributed-fz-ratio']))
    return [Phase('rest', 'equilibrium', p['dwell-verify-ms'], p['dwell-verify-ms'], {}, {}, None, ('contact',))] + [
        phase for op, q, more in then for phase in ACTS[op](q, more, at, modes, body)]


def _arms_laid(weighs, spine, modes):
    """A recline's arms: in the lap sat upright with no hand down, braced behind where the hands bear; as they are where it
    says nothing of what bears the robot."""
    if weighs is None:
        return {}
    palmed = weighs[ortho.PALMAR] > 0.0
    lap = (not palmed and weighs[0] == 0.0
           and weighs[BUSES[':ischial-bilateral']] >= UPRIGHT and weighs[BUSES[':scapular-dorsal']] == 0.0)
    reach, fold = (anatomy.on_thighs(modes)[:2] if lap
                   else (seated.braced(spine) * palmed / modes['mode_arm_reach'][0], PLANTED_FOLD * palmed))
    return {'mode_arm_reach': reach, 'mode_arm_fold': fold, 'mode_arm_swing': 0.0}


def _propped(side, ahead, modes):
    """The arm modes of a limb prop on one `side`: its fist planted `ahead` m of the robot's pelvis's middle
    (`seated.planted`), the other at its lap's height (`acts_hands.parted`)."""
    shoulder, elbow = seated.planted(ahead)
    return parted(side, shoulder, elbow + seated.STAND_ELBOW, modes)


def _recline_springs(weighs, supine, modes):
    """A recline's springs: the robot's rest's, its sagittal one's damping alone lying down; its legs' none where its back
    bears half of it, its arms a pressing contact's where its hands bear."""
    sag = (0.0, modes['mode_sagittal_shift'][2]) if supine else sprung('mode_sagittal_shift', 1.0, 1.0, modes)
    springs = {'mode_sagittal_shift': sag}
    springs.update({m: sprung(m, 1.0, 1.0, modes) for m in ('mode_pitch_attitude', 'mode_pelvis_turn', 'mode_limb_lift')})
    if weighs is None:
        return springs
    if weighs[BUSES[':scapular-dorsal']] >= 0.5:
        springs['mode_axial_compression'] = (0.0, 0.0)
    springs['mode_arm_reach'] = sprung('mode_arm_reach', wrench.W_STILL / wrench.W_POSTURE if weighs[ortho.PALMAR] > 0.0 else 1.0, 1.0, modes)
    springs['mode_arm_fold'] = sprung('mode_arm_fold', 1.0, 1.0, modes)
    return springs


def _recline(p, then, at, modes, body):
    """A recline: the robot's trunk, centre of mass (`seated.com`), pelvis turn and knee sweep, what bears it
    panned (`manifold-pan`); its hands planted if palmed (`seated.braced`/`planted`) or resting lightly on
    mid-thighs (`anatomy.on_thighs`) if upright on a chair (`ischial >= 0.9`, `plantar == 0`, `palmar == 0`)."""
    sweep = p.get('counterweight-limb-sweep', {})
    at['knee'], at['ankle'] = sweep.get('tibiofemoral-flex-rad', (at['knee'],))[-1], p.get('talocrural-rad', at['ankle'])
    trunk, weighs = p['torso-pitch-ramp'][-1], _weighs(p.get('manifold-pan'))
    spine = max(trunk, math.radians(drives.TRAVEL['spine'][0]))
    supine = weighs is not None and weighs[0] < SUPINE
    com = seated.com(at['knee'], at['ankle'], spine, modes, body)
    targets = {'mode_axial_compression': seated.axial(at['knee'], modes, body),
               'mode_pitch_attitude': trunk / modes['mode_pitch_attitude'][0],
               'mode_sagittal_shift': min(com, SUPINE_BACK) if supine else com,
               'mode_pelvis_turn': p.get('axial-yaw-ramp', (0.0,))[-1] / modes['mode_pelvis_turn'][0]}
    if 'limb-lift' in sweep:
        targets['mode_limb_lift'] = sweep['limb-lift']
    targets.update(_arms_laid(weighs, spine, modes))
    side = propped(p.get('manifold-pan'))
    if side is None:
        targets.update(zip(ARMS, seated.planted(p['carpal-ahead-m'], modes)) if 'carpal-ahead-m' in p else ())
    else:
        if 'carpal-ahead-m' not in p:
            raise MachineError('refused: a limb prop with no point; the robot plants its fist :carpal-ahead-m of its pelvis')
        targets.update(_propped(side, p['carpal-ahead-m'], modes))
    springs = _recline_springs(weighs, supine, modes)
    if side is not None:
        springs['mode_arm_swing'] = springs['mode_arm_reach']
    chain = p.get('contact-chain', ('recline',))
    what, ms = str(chain[-1]) if len(chain) > 1 else 'recline', p['duration-ms']
    return [Phase('recline', what, ms, ms, targets, springs, None, None, weighs=weighs, slide=p.get('slide-speed-mps'))]


def _pendulum(p, then, at, modes, body):
    """A coupled pendulum: the robot's trunk down onto its hip while its legs swing up onto the mattress as
    its counterweight, its pelvis turned to lie along the bed - its hip bearing the robot (the wavefront's
    first, `BUSES`), its ZMP let go, its legs at the furniture's gain -, one phase over its time: its pelvis's
    list toward the fulcrum's side and its turn to the bed's axis, its hips as high as lying on its side puts
    them (LAIN over the fulcrum's touchdown), its trunk straight along it. A slew past the robot's modes'
    reach (`ortho.REACH`) is refused: the text's 1.57 rad rolls its base onto its hip, where its list mode
    tilts its pelvis against its standing legs - at its reach, 0.9 rad, its soles bore all of it beside the
    bed, its neck swung 1 363 deg/s."""
    lever = p['coupled-lever-dynamics']
    side = -1.0 if str(p['fulcrum-node']).endswith('-r') else 1.0
    at['knee'] = seated.knee(1e-3 * figure.SCALE * p['fulcrum-touchdown-z-mm'] + LAIN, at['ankle'])
    turned = {'mode_pelvis_list': lever['torso-list-slew-rad'][-1], 'mode_pelvis_turn': lever['pelvic-yaw-slew-rad'][-1]}
    for m, v in turned.items():
        if abs(v) > ortho.REACH * modes[m][0]:
            raise MachineError('refused: a pendulum of %g rad on %s; the robot\'s modes reach %g (ortho.REACH)'
                               % (v, m, ortho.REACH * modes[m][0]))
    targets = {m: side * v / modes[m][0] for m, v in turned.items()}
    targets.update({
        'mode_axial_compression': seated.axial(at['knee'], modes, body), 'mode_pitch_attitude': 0.0,
        'mode_sagittal_shift': 0.0})
    gain = libm.power(10.0, at.get('legs-db', 0.0) / 20.0)
    springs = {m: sprung(m, gain, 1.0, modes) for node in LEGS for m in NODES[node]}
    springs.update({m: sprung(m, 1.0, 1.0, modes) for m in targets})
    first = str(p['contact-wavefront'][0])
    return [Phase('contact', 'pendulum', p['total-duration-ms'], p['total-duration-ms'], targets, springs, NONE, None,
                  shape=_curve(p), weighs=_weighs(((WAVEFRONT[first], 1.0),)))]


def _latch(p, then, at, modes, body):
    """A latch: the robot's vector where it is read at its time, the reference its gains come back on with no
    error (`ortho.LATCH`, `waits.latched_rows`)."""
    return [Phase('wake', 'latch', GRAIN_MS, GRAIN_MS, {}, {}, None, None, True)]


def _compliance(p, then, at, modes, body):
    """A furniture's compliance: the robot's legs' gain after the contact, kept where it says none (a mattress's
    notch); its spring and notch the world's."""
    at['legs-db'] = p.get('post-contact-limb-gain-db', at.get('legs-db', 0.0))
    return []


#: Each act: (its params, the acts it releases, the robot's running place, its modes, its body) ->
#: phases.
ACTS = {'trigger-one-shot-envelope': lambda p, then, at, modes, body: _envelope(p, at, modes, body),
        'on-contact-threshold': _contact, 'crossfade-support-manifold': _crossfade,
        'cascade-impedance-envelope': _cascade, 'cascade-actuator-gates': _gates,
        'on-manifold-equilibrium': _equilibrium, 'stage-sequential-manifold': _recline,
        'configure-contact-compliance': _compliance, 'latch-current-encoders': _latch,
        'stage-coupled-pendulum': _pendulum, 'seek-auxiliary-manifold': sought}
