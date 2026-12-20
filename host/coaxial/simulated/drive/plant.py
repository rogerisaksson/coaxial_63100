"""The stand-in's motor: the model the law runs on, and what the board's other parts read of it."""
import math
from typing import Any, Callable, Optional

from coaxial.devices.drive import MODE_NAMES, MODEL_IDS
from coaxial.simulated.drive.locked import rotor_locked
from motor.pmsm import RAD_S_PER_RPM
from tools.cores import stand

#: 1 / sqrt 3: beta off two phases.
INV_SQRT3 = 1.0 / math.sqrt(3.0)


class DrivePlant:

    """The PMSM under the stand-in's drive (drive_model.c): its parameters, its truth, and the
    currents, duties and speed the stand-in's heat, converters and shaft sensor take off it."""

    #: Whether the bridge switches, the board's gate drivers' (`SimulatedDrive`'s, as the board wires it).
    switching: Optional[Callable[[], Any]]

    # What the class this mixes into brings.
    DEFAULTS: Any
    _advance: Any
    _counted: Any
    _law: Any
    _lib: Any
    _lock: Any
    _model: Any
    _now: Any
    _now_row: Any
    _params: Any
    _slot: Any
    _source: Any
    _stage: Any
    _switching: Any

    @rotor_locked
    def _set_model(self, **values):
        for name in values:
            if name not in MODEL_IDS:
                raise ValueError('%r is not a model parameter; they are %s'
                                 % (name, ', '.join(MODEL_IDS)))
        self._advance()                          # the old parameters' time, first
        self._model.update({k: float(v) for k, v in values.items()})
        # Live, as Board_DriveModelParam writes them under a turning rotor.
        self._law.model_params(**self._model)
        # Pole pairs divide the rotor's own angle: a different motor, at rest.
        if 'pole_pairs' in values:
            self._lib.world_drive_rest(self._slot)
        return dict(values)

    @rotor_locked
    def _read_model(self):
        """The rotor the law runs on, and the estimate beside it."""
        law, _row = self._now()
        motor = self._law.model_state()
        return {'source': self._source, 'theta': motor['theta'], 'omega': motor['omega'],
                'id': motor['id'], 'iq': motor['iq'], 'vdc': self._model['vdc'],
                'theta_hat': law['theta_hat'], 'omega_hat': law['omega_hat'],
                'error': (law['theta_hat'] - motor['theta'] + math.pi) % math.tau - math.pi}

    @rotor_locked
    def _reset_model(self):
        """The rotor back to theta0, at rest - the contract `drive.py` states."""
        self._advance()
        self._lib.world_drive_rest(self._slot)
        return True

    # -- what the board's other parts read -------------------------------

    @rotor_locked
    def sample(self):
        """What a sampler in the control interrupt sees now: the phases' amps - none on a
        bridge that does not switch, the model source's being its own -, whether it does, the
        link; and what its sync counted since it was last asked - each phase's mean square
        and the link's mean amps (`world_drive_window`), the last where it counted nothing."""
        if self.switching:
            row, on = self._now_row(), self._stage()[1]
        else:
            law, row = self._now()
            on = law['mode'] != 0.0
        amps = (row['amps_u'], row['amps_v'], row['amps_w']) if on else (0.0, 0.0, 0.0)
        counted = stand.window(self._slot)
        if counted['periods']:
            self._counted = ((counted['sq_u'], counted['sq_v'], counted['sq_w']),
                             counted['link_amps'])
        squares, link = self._counted if on else ((0.0, 0.0, 0.0), 0.0)
        return {'amps': amps, 'switching': bool(on), 'link': self._model['vdc'],
                'squares': squares, 'link_amps': link}

    @rotor_locked
    def _carrying(self):
        """(amps, electrical angle) of the stator's current vector now."""
        row = self._now_row()
        alpha = row['amps_u']
        beta = (row['amps_v'] - row['amps_w']) * INV_SQRT3
        return math.hypot(alpha, beta), math.atan2(beta, alpha) % math.tau

    @rotor_locked
    def _duty(self):
        """What the modulator put on the compares last period; none on an open bridge."""
        self._advance()
        rbuf = stand.row_raw(self._slot)
        if not rbuf[3]:
            return (0.0, 0.0, 0.0)
        return (rbuf[4], rbuf[5], rbuf[6])

    @rotor_locked
    def _dq(self):
        """(id, iq, vd, vq) in the loop's frame, this period."""
        law, _row = self._now()
        return law['id'], law['iq'], law['vd'], law['vq']

    @rotor_locked
    def _omega(self):
        """The loop's frame, rad/s electrical: the command's in a command frame, the estimate's
        sensorless, none off."""
        law, _row = self._now()
        mode = MODE_NAMES[int(law['mode'])]
        if mode in ('hold', 'volt'):
            return law['omega_cmd']
        return law['omega_hat'] if mode == 'sensorless' else 0.0

    @property
    def _mode(self):
        """The law's mode, by name."""
        with self._lock:
            self._advance()
            return MODE_NAMES[int(self._law.mode_and_omega()[0])]

    @property
    def _mech(self):
        """The shaft, rad mechanical, unwrapped: what a shaft sensor reads."""
        with self._lock:
            self._advance()
            return stand.row_raw(self._slot)[10]

    @rotor_locked
    def rpm(self):
        """The rotor, rpm mechanical, as board_thermal.c's speed_now takes it: off the estimate
        the loop runs on, by the record's pole pairs; none while off. By the bench motor's 7 the
        QUAD page's 63100, 14, cooled its boards on 2 941 rpm at 1 471."""
        self._advance()
        mode, omega_hat = self._law.mode_and_omega()
        if mode == 0.0:
            return 0.0
        pairs = self._params.get('motor_pole_pairs') or self.DEFAULTS['motor_pole_pairs']
        return abs(omega_hat) / pairs / RAD_S_PER_RPM
