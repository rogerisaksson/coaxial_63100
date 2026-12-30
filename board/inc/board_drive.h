/** board_drive.h - What cmd_drive.c may ask of the control law. */
#ifndef BOARD_DRIVE_H
#define BOARD_DRIVE_H

#include "drive.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Once, after the calibration record has loaded and TIM1 is running. */
void Board_DriveInit(void);

/** The drive as it stands. Read only; the interrupt writes it. */
const drive_t *Board_Drive(void);

/** The PWM period the drive integrates over, seconds. */
float Board_DriveTs(void);

/** The drive to one that asks a current of it - the board's loop, the joint -, under Board_IrqHold: one that lets go
    takes its ask along. */
drive_t *Board_DriveAsked(void);

/** Enter a mode; refused, nothing changes. Off, the compares are let go at once, the bridge open. */
const char *Board_DriveSetMode(uint8_t mode);

/** The drive's setpoints by id (`Board_DriveSetpoint`), each in its integer unit. */
#define DRIVE_SP_ID_REF          0U  /**< mA */
#define DRIVE_SP_IQ_REF          1U  /**< mA */
#define DRIVE_SP_THETA           2U  /**< mrad */
#define DRIVE_SP_OMEGA           3U  /**< mrad/s */
#define DRIVE_SP_ACCEL           4U  /**< mrad/s2 */
#define DRIVE_SP_VD              5U  /**< mV */
#define DRIVE_SP_VQ              6U  /**< mV */
#define DRIVE_SP_POL_VOLTS       7U  /**< mV */
#define DRIVE_SP_POL_PERIODS     8U  /**< PWM periods */
#define DRIVE_SP_POL_GAP         9U  /**< PWM periods */

/** The on-board motor model's parameters by id (`Board_DriveModelParam`), each in its integer unit. */
#define DRIVE_MP_R               0U  /**< uohm */
#define DRIVE_MP_LD              1U  /**< nH */
#define DRIVE_MP_LQ              2U  /**< nH */
#define DRIVE_MP_LAMBDA          3U  /**< uVs */
#define DRIVE_MP_POLE_PAIRS      4U  /**< a count */
#define DRIVE_MP_SAT             5U  /**< ppm */
#define DRIVE_MP_I_SAT           6U  /**< mA */
#define DRIVE_MP_J               7U  /**< nkg m2 */
#define DRIVE_MP_B               8U  /**< nNms */
#define DRIVE_MP_LOAD            9U  /**< uNm */
#define DRIVE_MP_V_DT           10U  /**< mV */
#define DRIVE_MP_I_KNEE         11U  /**< mA */
#define DRIVE_MP_VDC            12U  /**< mV */
#define DRIVE_MP_NOISE          13U  /**< uA */
#define DRIVE_MP_THETA0         14U  /**< urad */
#define DRIVE_MP_SUBSTEPS       15U  /**< a count */

/** One setpoint by id, in its integer unit - see cmd_drive.c. */
const char *Board_DriveSetpoint(uint8_t id, int32_t value);
void Board_DriveSetpointsGet(int32_t *out);

/** Put both frames at an angle. */
void Board_DriveSetTheta(int32_t microradians);

/** The window since the last take, then a new one. */
void Board_DriveWindowTake(drive_window_t *out);

void Board_DriveMomentsArm(uint32_t periods);
void Board_DriveMoments(drive_moments_t *out);

/** What one step cost in raw CYCCNT, last and worst. */
void Board_DriveCycles(uint32_t *last, uint32_t *max);
void Board_DriveCyclesReset(void);

/** The worst end of a step in TIM1 ticks past the trigger - conversion,
    interrupt entry and step together, against the period's 2 x ARR. */
uint16_t Board_DriveExitTicks(void);

/** Take the parameters out of the calibration record. */
void Board_DriveParamsFromCal(void);

/** Where the samples come from: 0 the converters, 1 the model. */
const char *Board_DriveSetSource(uint8_t source);

/** One model parameter by id, in its integer unit - see cmd_drive.c. */
const char *Board_DriveModelParam(uint8_t id, int32_t value);

/** The rotor back to theta0, at rest, the pipeline empty. */
void Board_DriveModelReset(void);

/** Mean square phase currents (A^2) from the virtual model since the last
    call, then zeroed. False if no model samples ran since. */
bool Board_DriveModelMeanSquare(float *out);

/** From ADC3's injected end-of-sequence: the triple in raw centred codes,
    the DC link raw single-ended. */
void Board_DriveOnSample(const int16_t *phase, uint32_t dcbus_raw);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_DRIVE_H */
