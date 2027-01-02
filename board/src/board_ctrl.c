/** board_ctrl.c - The board's loop: ctrl_loop's, its angle the A1335's, its guard the IRQ's. */
#include "board.h"
#include "board_ctrl.h"
#include "board_drive.h"
#include "board_irq.h"
#include "board_limits.h"

#include <math.h>

#define ANGLE_REG_ANG 0x20U                /* the A1335's angle register */
#define ANGLE_BITS    0x0FFFU                /* the A1335's twelve */
#define DEG_PER_COUNT (360.0f / 4096.0f)

static ctrl_loop_t s;
/* The A1335's readings counted as the loop last looked, and the loop's ticks since the count moved. */
static uint32_t s_seen;
static uint32_t s_since;

/* The shaft's angle, deg, for a tick: NAN without a reading of the angle register, or with none newer than
   ANGLE_STALE_S on the loop's clock - its reads stopped: failed, held by the host, or kept off. A loop closed on
   it closes on a shaft that is no longer there. */
static float fresh_angle(void)
{
  board_angle_state_t a;
  float angle = NAN;

  Board_AngleState(&a);
  if (a.updates != s_seen)
  {
    s_seen = a.updates;
    s_since = 0U;
  }
  else if (s_since < UINT32_MAX)
  {
    s_since++;
  }
  else
  {
    /* A count that has not moved in UINT32_MAX ticks stays as stale as it was. */
  }
  if (a.have && (a.reg == ANGLE_REG_ANG) && (((float)s_since * s.dt) < ANGLE_STALE_S))
  {
    const uint32_t counts = (uint32_t)a.value & ANGLE_BITS;

    angle = (float)counts * DEG_PER_COUNT;
  }
  return angle;
}

void Board_CtrlTick(drive_t *d)
{
  if (ctrl_loop_due(&s))
  {
    const float angle = (s.measured == CTRL_LOOP_ANGLE) ? fresh_angle() : NAN;

    ctrl_loop_step(&s, d, angle);
  }
}

void Board_CtrlState(board_ctrl_state_t *out)
{
  const uint32_t masked = Board_IrqHold();

  ctrl_loop_state(&s, out);
  /* A row plays by the samples that tick it: with none it stands, and its lease runs out. */
  out->playing = out->playing && Board_SyncArmed();
  Board_IrqRelease(masked);
}

const char *Board_CtrlSlot(uint8_t slot, uint8_t kind, const float *params, uint8_t n)
{
  const uint32_t masked = Board_IrqHold();
  const char    *err = ctrl_loop_slot(&s, slot, kind, params, n);

  Board_IrqRelease(masked);
  return err;
}

const char *Board_CtrlWire(uint8_t measured, uint8_t command, uint16_t hz)
{
  const uint32_t masked = Board_IrqHold();
  const char    *err = ctrl_loop_wire(&s, Board_DriveTs(), measured, command, hz);

  Board_IrqRelease(masked);
  return err;
}

const char *Board_CtrlRows(const uint16_t *ms, const float *setpoint, uint8_t n)
{
  const uint32_t masked = Board_IrqHold();
  const char    *err = ctrl_loop_rows(&s, ms, setpoint, n);

  Board_IrqRelease(masked);
  return err;
}

void Board_CtrlClear(void)
{
  const uint32_t masked = Board_IrqHold();

  ctrl_rows_clear(&s.r);
  Board_IrqRelease(masked);
}

const char *Board_CtrlRun(bool on)
{
  const uint32_t masked = Board_IrqHold();
  const char *why = ctrl_loop_run(&s, Board_DriveAsked(), on);

  if (on && (why == NULL))
  {
    s_since = 0U;
  }
  Board_IrqRelease(masked);
  return why;
}
