/** cmd_wbc.c - The loop and step ticked on the robot's stand, a sole swung too: 0x6E, device 13. */
#include "board.h"
#include "cmd.h"
#include "comms_limits.h"
#include "wire.h"
#include "wbc.h"
#include "wbc_model.h"
#include "wbc_solve.h"

#include <math.h>
#include <string.h>

/** Ticks one request runs at most: the first cold, the rest warm on the same stand. */
#define WBC_TICKS_MAX 16U
/** Op 2's swung knee, asked folded to this, rad. */
#define WBC_SWUNG_KNEE 0.6

/* The loop's state, 496 KB, lives in the acquisition ring while it ticks (`Board_DaqLend`),
   the step's 55 KB there too; the body, 33 KB, the ask and the out in DTCM. */
_Static_assert(sizeof(wbc_stack_t) <= DAQ_BYTES, "the loop's state outgrew the ring");
_Static_assert(sizeof(wbc_wrench_t) <= DAQ_BYTES, "the step's state outgrew the ring");
static wbc_body_t s_body;
static wbc_ask_t  s_ask;
static wbc_out_t  s_out;

static int32_t milli_of(double x)
{
  const double scaled = x * 1000.0;
  int32_t milli;

  if (!isfinite(x))
  {
    milli = 0;
  }
  else if (scaled >= (double)INT32_MAX)
  {
    milli = INT32_MAX;
  }
  else if (scaled <= (-(double)INT32_MAX - 1.0))    /* INT32_MIN */
  {
    milli = INT32_MIN;
  }
  else
  {
    milli = (int32_t)lrint(scaled);
  }
  return milli;
}

/** The robot's stand, the model's own: the pelvis's frame, and the ask that keeps it - both soles,
    the turns and the posture as they are. */
static void stand(wbc_frame_t *base, wbc_ask_t *ask)
{
  static int s_ready;

  if (s_ready == 0)
  {
    (void)memset(&s_body, 0, sizeof(s_body));
    s_ready = 1;
  }
  (void)memcpy(base->r, wbc_stand_base, sizeof(base->r));
  (void)memcpy(base->p, &wbc_stand_base[9], sizeof(base->p));
  (void)memset(ask, 0, sizeof(*ask));
  ask->stance[1] = 1;
  ask->stance[0] = 1;
  ask->mu[1] = WBC_MU;
  ask->mu[0] = WBC_MU;
  wbc_body_pose(&s_body, base, wbc_stand_q);
  wbc_quat_of(s_body.t[0].r, ask->turn[0]);
  wbc_quat_of(s_body.t[wbc_trunk].r, ask->turn[1]);
  for (int j = 0; j < WBC_DRIVEN; j++)
  {
    ask->posture[j] = wbc_stand_q[wbc_driven[j] - 1];
    ask->derate[j] = 1.0;
    ask->lo[j] = -HUGE_VAL;
    ask->hi[j] = HUGE_VAL;
  }
}

/** Whether an op's `ticks` are as many as one runs. */
static bool ticks_fit(uint8_t ticks)
{
  return (ticks != 0U) && (ticks <= WBC_TICKS_MAX);
}

#define DRIVES_TOLD 3   /* the drives a tick's reply tells the torque of */

/** `ticks` ticks of the loop on the robot's stand from a cleared memory in `s`, and what they took and gave. */
static void ticked(wr_t *out, wbc_stack_t *s, uint8_t ticks)
{
  wbc_frame_t base;
  double      u[WBC_N];
  uint32_t    first = 0U;
  uint32_t    last = 0U;

  (void)memset(u, 0, sizeof(u));
  stand(&base, &s_ask);
  wbc_stack_init(s);
  for (uint8_t k = 0U; k < ticks; k++)
  {
    const uint32_t t0 = Board_Cycles();

    Board_StoKeepalive();
    wbc_stack_step(&s_body, s, &base, wbc_stand_q, u, &s_ask, &s_out);
    last = Board_Cycles() - t0;
    first = (k == 0U) ? last : first;
  }
  wr_u32(out, first);
  wr_u32(out, last);
  wr_u32(out, Board_SysClkHz());
  wr_u8(out, (uint8_t)s_out.held);
  wr_u8(out, (uint8_t)s_out.passes);
  wr_u8(out, (uint8_t)s_out.stuck);
  for (int j = 0; j < DRIVES_TOLD; j++)
  {
    wr_i32(out, milli_of(s_out.tau[j]));
  }
}

/** op 0 - `ticks` ticks of the loop on the robot's stand (the model's own) from a cleared memory:
    the first's and the last's cycles, the bounds held and the set's changes at the last, the first
    three drives' torques. */
static cmd_status_t h_wbc_tick(rd_t *in, wr_t *out)
{
  const uint8_t ticks = rd_u8(in);
  const bool    asked = rd_ok(in) && ticks_fit(ticks);
  /* misra-deviation(11.3): the acquisition ring lent as the loop's state, 8-aligned, sized above */
  wbc_stack_t  *s = asked ? (wbc_stack_t *)Board_DaqLend(sizeof(*s)) : NULL;
  cmd_status_t  st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!asked)
  {
    st = CMD_ERR_VALUE;
  }
  else if (s == NULL)
  {
    wr_took(out, "the acquisition runs, and the loop's state lives in its ring - stop it first");
  }
  else
  {
    ticked(out, s, ticks);
  }
  return st;
}

/** The step's state, lent before anything is laid for the step: NULL, the refusal written, while the acquisition
    runs in it. */
static wbc_wrench_t *lent(wr_t *out)
{
  /* misra-deviation(11.3): the acquisition ring lent as the step's state, 8-aligned, sized above */
  wbc_wrench_t *w = (wbc_wrench_t *)Board_DaqLend(sizeof(*w));

  if (w == NULL)
  {
    wr_took(out, "the acquisition runs, and the step's state lives in its ring - stop it first");
  }
  return w;
}

/** `ticks` ticks of the step without an active set (wbc_wrench.c) in `w` for `ask` at the robot's stand's
    pose: the first's and the last's cycles, the first three drives' torques, each sole's
    load. */
static void stepped(wr_t *out, wbc_wrench_t *w, uint8_t ticks, const wbc_frame_t *base, const wbc_ask_t *ask)
{
  double   u[WBC_N];
  uint32_t first = 0U;
  uint32_t last = 0U;

  (void)memset(u, 0, sizeof(u));
  wbc_wrench_init(w);
  for (uint8_t k = 0U; k < ticks; k++)
  {
    const uint32_t t0 = Board_Cycles();

    Board_StoKeepalive();
    wbc_wrench_step(&s_body, w, base, wbc_stand_q, u, ask, &s_out);
    last = Board_Cycles() - t0;
    if (k == 0U)
    {
      first = last;
    }
  }
  wr_u32(out, first);
  wr_u32(out, last);
  wr_u32(out, Board_SysClkHz());
  for (int j = 0; j < 3; j++)
  {
    wr_i32(out, milli_of(s_out.tau[j]));
  }
  wr_i32(out, milli_of(s_out.bears[0]));
  wr_i32(out, milli_of(s_out.bears[1]));
}

/** op 1 - the step on the robot's stand. */
static cmd_status_t h_wbc_step(rd_t *in, wr_t *out)
{
  const uint8_t ticks = rd_u8(in);
  const bool    asked = rd_ok(in) && ticks_fit(ticks);
  wbc_wrench_t *w = asked ? lent(out) : NULL;
  wbc_frame_t   base;
  cmd_status_t  st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!asked)
  {
    st = CMD_ERR_VALUE;
  }
  else if (w != NULL)
  {
    stand(&base, &s_ask);
    stepped(out, w, ticks, &base, &s_ask);
  }
  else
  {
    /* Not lent, and why is told. */
  }
  return st;
}

#define STRIDES_WHOLE 100U   /* op 2's hundredths, whole */

/** op 2 - the step with the robot's right sole swung where it is, its knee asked folded, and the
    left's moment past its room: its four rounds; striding `strides` hundredths, what the
    floor cannot give the robot's inertia's (wbc_cone.c) - whole at 100, the rounds beside it
    between. */
static cmd_status_t h_wbc_swung(rd_t *in, wr_t *out)
{
  const uint8_t ticks = rd_u8(in);
  const uint8_t strides = rd_u8(in);
  const bool    asked = rd_ok(in) && ticks_fit(ticks) && (strides <= STRIDES_WHOLE);
  wbc_wrench_t *w = asked ? lent(out) : NULL;
  wbc_frame_t   base;
  cmd_status_t  st = CMD_OK;

  if (!rd_ok(in))
  {
    st = CMD_ERR_LENGTH;
  }
  else if (!asked)
  {
    st = CMD_ERR_VALUE;
  }
  else if (w != NULL)
  {
    stand(&base, &s_ask);
    s_ask.stance[1] = 0;
    s_ask.swing[1] = 1;
    wbc_body_point(&s_body, wbc_sole[1], wbc_sole_at, s_ask.swing_at[1]);
    wbc_quat_of(s_body.t[wbc_sole[1]].r, s_ask.swing_quat[1]);
    s_ask.fold[1] = 1;
    s_ask.fold_knee[1] = WBC_SWUNG_KNEE;
    s_ask.strides = (double)strides / (double)STRIDES_WHOLE;
    stepped(out, w, ticks, &base, &s_ask);
  }
  else
  {
    /* Not lent, and why is told. */
  }
  return st;
}

cmd_status_t cmd_wbc_op(uint8_t op, rd_t *in, wr_t *out)
{
  cmd_status_t answer;

  switch (op)
  {
    case WBC_OP_TICK:  answer = h_wbc_tick(in, out);  break;
    case WBC_OP_STEP:  answer = h_wbc_step(in, out);  break;
    case WBC_OP_SWUNG: answer = h_wbc_swung(in, out); break;
    default:           answer = CMD_ERR_VALUE;        break;
  }
  return answer;
}
