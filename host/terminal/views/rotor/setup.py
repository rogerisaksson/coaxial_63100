"""CLI flags, parameter validation, preflight link, and teardown for the rotor observer view."""
import argparse
import math
import sys
import time
import types

from coaxial.comm.session import standing
from coaxial.control.commission import Commissioning
from coaxial.errors import RigError
from terminal.ui import aspect as _aspect, screen as _screen
from terminal.ui.screen import FPS_CAP, PORT, closing, mode_of, open_rig, say
from terminal.ui.stage import stage
from terminal.views.rotor import motions
from terminal.views.rotor.keys import LIMITS, MODES, RATING_A
from terminal.views.rotor.thermal import policy_margin
from tools.emu import world as worlds


def sane(args):
    """Refuse a run outside LIMITS, and the two relations between them."""
    for name, (lo, hi) in LIMITS.items():
        value = getattr(args, name)
        if value is None:
            continue
        if not lo <= value <= hi:
            raise SystemExit('--%s %s is outside %s..%s' % (
                name.replace('_', '-'), value, lo, hi))
    if args.i_max is not None and args.i_trip is not None \
            and args.i_max > args.i_trip:
        raise SystemExit('--i-max %s is above --i-trip %s: the clamp cannot '
                         'exceed the trip' % (args.i_max, args.i_trip))
    if args.v_inj is not None and args.v_inj > 0.2 * args.vdc / math.sqrt(3.0):
        raise SystemExit('--v-inj %s is more than a fifth of the link\'s '
                         'linear range (%.2f V at %.0f V)'
                         % (args.v_inj, 0.2 * args.vdc / math.sqrt(3.0),
                            args.vdc))


def parameters(args):
    """The drive and model parameters the switches asked for, SI."""
    drive = {}
    for name, key in (('kp', 'drv_kp'), ('ki', 'drv_ki'),
                      ('l1', 'drv_l1'), ('l2', 'drv_l2'),
                      ('i_max', 'drv_i_max'), ('i_trip', 'drv_i_trip'),
                      ('w_lo', 'drv_w_lo'), ('w_hi', 'drv_w_hi'),
                      ('inj_periods', 'drv_inj_periods')):
        if getattr(args, name) is not None:
            drive[key] = getattr(args, name)
    model = {}
    for name in ('vdc', 'load', 'noise', 'theta0', 'sat', 'j', 'b'):
        if getattr(args, name) is not None:
            model[name] = getattr(args, name)
    return drive, model


def eps_gain(params, v_inj, ts):
    """Demodulated amps per radian, from the record's Ld and Lq."""
    ld, lq = params['motor_ld'], params['motor_lq']
    return v_inj * ts * (lq - ld) / (ld * lq) if ld > 0.0 and lq > 0.0 else 0.0


def rearm_after_trip(rig, origin, view):
    """The stand-in's operator: re-arm the stage after a thermal trip."""
    if origin.real or not view.get('spin'):
        return
    budget = view.get('budget') or {}
    if not budget.get('trips') or budget.get('tripped'):
        return
    if view['state'].get('stage_enabled') or rig.gates.is_on():
        return
    rig.gates.on(bypass_sto=True, ignore_interlock=True)
    view['rearms'] = view.get('rearms', 0) + 1
    view['said'] = ('re-armed after thermal trip %d - the stand-in\'s '
                    'operator; the envelope is %d %% of the span'
                    % (budget['trips'],
                       int(round(100.0 * policy_margin(view)))))


def aspect_of(args):
    """What makes the can round on this terminal."""
    return _aspect.aspect_of(args.cell_aspect)


def parse_args(argv, description=''):
    p = argparse.ArgumentParser(description=description)
    p.add_argument('--port', default=PORT)
    p.add_argument('--simulated', action='store_true')
    p.add_argument('--frames', type=int, default=0)
    p.add_argument('--hz', type=float, default=FPS_CAP)
    # A terminal size to fit to: a piped run draws as that terminal would
    # (`tools/render/ansi2png.py` rasters it).
    p.add_argument('--width', type=int, default=None)
    p.add_argument('--height', type=int, default=None)
    p.add_argument('--source', choices=('model', 'adc'), default=None,
                   help="the drive's samples: the model, or the converters. Default: the "
                        'converters on an emulated board - its plant is its motor - the '
                        'model elsewhere')
    p.add_argument('--motor', help='a profile, a file or a name in coaxial/profiles/, written first')
    p.add_argument('--cell-aspect', type=float, default=None,
                   help='what makes the can round on this terminal. The '
                        'geometry is exactly round at 2.0 - measured, 25.16 '
                        'cell-widths each way - so an ellipse is the font '
                        'being taller than one by two. The steps are coarse: '
                        'a row is four dots, about 8 %% of the diameter, so '
                        'the value that rounds it is not always the font\'s '
                        'true ratio. Try 2.4 if it looks stretched in Y.')
    p.add_argument('--slots', type=int, default=24,
                   help='stator teeth to draw. Not a measurement: the slot '
                        'count is not in the calibration record and cannot '
                        'be inferred from the pole count, which is. The '
                        'poles are drawn from the record either way.')
    p.add_argument('--mode', choices=MODES, default='sensorless')
    p.add_argument('--switch', action='store_true',
                   help='let A arm the stage: gates.on(bypass_sto=True)')
    p.add_argument('--interlock', action='store_true',
                   help='honour the arming interlock when A arms')
    p.add_argument('--afe', action='store_true', help='switch AFE_ON on')
    p.add_argument('--start', action='store_true', help='start at once')
    p.add_argument('--segment', choices=sorted({st[0] for st in motions.CYCLE}),
                   help="the demo from this segment on: SPIN, SERVO, STEPPER, FIXED WING, ...")
    for name, default in (('iq', 0.0), ('id', 0.0), ('omega', 300.0),
                          ('accel', 1500.0), ('v_inj', 1.0), ('vd', 0.5),
                          ('vdc', 63.0)):
        p.add_argument('--' + name.replace('_', '-'), type=float, default=default)
    p.add_argument('--inj-periods', type=int, default=None)
    for name in ('kp', 'ki', 'l1', 'l2', 'i_max', 'i_trip', 'w_lo', 'w_hi',
                 'load', 'noise', 'theta0', 'sat', 'j', 'b'):
        p.add_argument('--' + name.replace('_', '-'), type=float, default=None)
    return p.parse_args(argv)


def preflight(rig, args, demo=False):
    """Profile, parameters, source - every one checked, then written. A demo board's gains are
    commissioning's arithmetic on its record's motor: the record's placeholders (l1 0.1, l2 100)
    lost the rotor from standstill in 27 ms on the drive core."""
    d = rig.board.drive
    d.off()
    if args.motor:
        got = d.configure(profile=args.motor)['profile']
        say('ok', 'motor', got['name'])
    drive_params, model_params = parameters(args)
    if drive_params:
        d.configure(**drive_params)
    if model_params:
        d.model.configure(**model_params)
    if demo:
        written = Commissioning(rig).gains()['written']
        args.v_inj = written.get('drv_inj_volts', args.v_inj)
        if drive_params:
            d.configure(**drive_params)
    else:
        # Injection on from the start: at standstill it is the only innovation
        # (without it the estimate ran 71 degrees from the model's rotor).
        d.configure(drv_inj_volts=args.v_inj,
                    drv_eps_gain=eps_gain(d.params(), args.v_inj, d.state()['ts'] or 20e-6))
    params = d.params()
    d.configure(source=args.source)
    say('ok', 'source', '%s%s' % (args.source, ' - the board integrates its own '
                                  'rotor' if args.source == 'model' else ''))
    say('ok', 'trip', '%.1f A clamp, %.1f A trip, rating %.0f'
        % (params['drv_i_max'], params['drv_i_trip'], RATING_A))
    return params


def demo_stage(rig, origin):
    """Give a demo board a bridge to switch: the stand-in's, the emulated MCU's."""
    if not _screen.demo(origin):
        return
    rig.board.gate_drivers.configure(bypass_break=True)
    rig.board.gate_drivers.on()


#: The demo's damping: 5e-4 puts 0.1 A at 100 rpm, the range that decides
#: this drive (the chain stops at 27 rpm, 20 rad/s electrical). The
#: placeholder 1e-5 put 0.08 A at 3900 rpm.
DEMO_B = 5e-4

#: Rotor and load, kg m^2: a 63100 can alone is ~5.4e-4 (0.64 kg at 29 mm);
#: the placeholder 2e-5 reached 3000 rpm inside one frame. A stand-in's
#: number: a bench writes its own (--j, a motor profile).
DEMO_J = 8e-3

#: The exposure the magnets are drawn over, s: 1/80 s streaks them past ~100 rpm and makes
#: them a band well before the demo's top.
SHUTTER_S = 1.0 / 80.0

#: The torque current it comes up with, and the step `+` and `-` walk it
#: by on the model.
DEMO_IQ = 0.06

DEMO_STEP = 0.01

#: A clamp the load can reach, and the trip at the board's rating: at the record's 5 A the
#: legs took 0.4 W against 1.8 W of housekeeping; on the dyno's sink at 63 V, 50 A left the
#: switches at 0.60 of their span at the most, never throttled. The observer's crossover goes
#: with the clamp: at 90 A it handed over at 129 rad/s, over DYNO's spool on the 10 A under
#: it, 118.
DEMO_I_MAX = 70.0

DEMO_I_TRIP = 100.0

#: The iq step on a board, and on the stand-in's ADC source.
BOARD_STEP = 0.1


def _model_defaults(args):
    """The demo's motor on the model: the damping, the inertia and the torque current
    above, where the caller left them."""
    if args.b is None:
        args.b = DEMO_B
    if args.j is None:
        args.j = DEMO_J
    if not args.iq:
        args.iq = DEMO_IQ


def demo_defaults(args, origin):
    """What a demo board comes up doing, and the iq step to walk it: the stand-in's and the
    emulated MCU's model carry the demo's rotor, not the record's 2e-5 placeholder."""
    if not _screen.demo(origin):
        return BOARD_STEP
    args.start = True
    if args.i_max is None:
        args.i_max = DEMO_I_MAX
    if args.i_trip is None:
        args.i_trip = DEMO_I_TRIP
    if args.source != 'model':
        return BOARD_STEP
    _model_defaults(args)
    return DEMO_STEP


#: Where the page runs on `native://`: its dyno, the pack's 63 V on a fan's sink
#: (board/emu/worlds/dyno.json); `--vdc` the stand-in's.
DYNO = 'native://?world=dyno'


def _link(args):
    """(rig, params, was_on, step) with the front end where the source needs it;
    None when the board would not open."""
    rig = open_rig('LINKING ROTOR OBSERVER', port=DYNO if args.port == 'native://' else args.port,
                   power_afe=False,
                   execution_mode=mode_of(args))
    if rig is None:
        return None
    origin, board = rig.origin, rig.board
    if not origin.real:
        # The stand-in on the dyno's sink as an emulated board's world has it, and touring its
        # rooms as the identification earns them: TH OBS walks UNCR, CONV, STABLE on the foot.
        rig.thermal.configure(application=worlds.mounted(worlds.load('dyno')))
        rig.thermal.situation('tour')
    if args.source is None:
        # An emulated board's plant is its motor (board/emu/worlds/bench.json, the demo's
        # flywheel): driven, its currents heat the board and its NTC reads them.
        args.source = 'adc' if origin.real and _screen.demo(origin) else 'model'
    was_on = board.afe.is_on()
    # An emulated or simulated board follows the schematic: its stage's supply is the STO
    # chain's, whose pilot detector runs off AFE_ON.
    want_afe = args.afe or args.source == 'adc' or _screen.demo(origin)
    if want_afe != was_on:
        board.afe.write(want_afe)
        time.sleep(0.3)
    if origin.real and _screen.demo(origin):
        # An emulated board's NTC every 2 s of its time, as the thermal page takes it: at the
        # record's 30 the identification moved a step every 3 wall s at the pages' haste.
        board.thermal.configure(sample_every_s=2.0)
    say('ok' if origin.real else 'warn', 'link',
        '%s - %s' % (origin.label, standing(origin)))
    # The demo's defaults first: `preflight` hands `args` to the model.
    view_step = demo_defaults(args, origin)
    demo_stage(rig, origin)
    try:
        return rig, preflight(rig, args, _screen.demo(origin)), was_on, view_step
    except RigError as exc:
        say('fail', 'drive', str(exc))
        rig.close()
        return None


def _sized(args, board_view):
    """The size the page is fitted to: the one asked for, the terminal's,
    or None piped - the nominal drawing."""
    if args.width and args.height:
        return types.SimpleNamespace(width=args.width, height=args.height)
    return board_view.size if board_view.is_terminal else None


def _console_for(args):
    """The console the page draws on - and, piped at a size, laid out for
    that terminal rather than for the eighty columns a pipe is assumed to
    be: the frame cropped the foot's WINDING to DING otherwise, measured.
    """
    board_view = stage()
    if args.width and args.height and not board_view.is_terminal:
        board_view.width, board_view.height = args.width, args.height
    return board_view


def _restore_view(rig, board, view, was_on, console):
    """Restore motor stage, drive mode, AFE rail and print the closing summary."""
    done = []
    try:
        if view.get('world_drag'):
            view['world_drag'](0.0, 0.0)
            done.append(('world', 'the demo\'s loads off its shaft'))
        board.drive.off()
        done.append(('drive', 'off, the compares released'))
        board.drive.configure(source='adc')
        rig.gates.off()
        done.append(('gate stage', 'disarmed, MOE clear, the break back'))
        board.gate_drivers.configure(sync=False)
        if board.afe.is_on() != was_on:
            board.afe.write(was_on)
        done.append(('AFE_ON', 'back the way it was found'))
    except RigError as exc:
        done.append(('putting it back', 'FAILED: %s' % exc))
    rig.close()
    sys.stdout.write('\n')
    closing(done, console, 0)
