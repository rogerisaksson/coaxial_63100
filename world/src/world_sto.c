/** world_sto.c - The STO chain: its circuit (world_sto_circuit.c) run a step at a time, and held where its regime's
    outputs stand still. */
#include "world_sto_circuit.h"
#include "world_sto_parts.h"

#include <math.h>
#include <string.h>

/* The hold: a regime's outputs averaged over HOLD_WINDOW s agreeing with the last window's to
   HOLD_V (Cinj, Clevel: the keepalive's ripple sampled at the steps' ends parts two windows by
   1.3 mV) and HOLD_GATE (+15V7), the keepalive's every gap within HOLD_GAP s (5 to 25 us moves
   Clevel 2.86 to 2.72 V) - or the chain tripped, which a pump slower still keeps down. The pump
   off a held regime's - a gap in a pumped one (the thermal observer's slice holds main() 129
   us at 10 Hz, 190 under the drive's interrupts), a wake in an idle one (a frame's reception
   holds main() out of WFI 0.5 to 2.3 ms, PA10 at its pace) - is run from the state, held or
   settling, and the hold resumes once the pump is back HOLD_RECOVER s (Clevel's dip decays at
   R98 C106, 185 us; a wake's 2.7 V on it too) and a HOLD_CHECK s window of the steps begun
   after that agrees with the means on Clevel to HOLD_CHECK_V (the pilot's 5 kHz ripple on
   Clevel is 40 mV, and the window holds a part of a period) and on +15V7 to HOLD_GATE, the
   settling goes on with the gap left out; off past HOLD_AWAY s, a window's worth, it is a
   change of regime. Taken as one from the first, the slices kept the emulated chain from ever
   holding, and each frame heard cost a native board 12 ms of substeps. */
#define HOLD_WINDOW 5e-3
#define HOLD_V      5e-3
#define HOLD_GATE   10e-3
#define HOLD_GAP    25e-6
#define HOLD_RECOVER 1e-3
#define HOLD_CHECK  1e-3
#define HOLD_CHECK_V 25e-3
#define HOLD_AWAY   HOLD_WINDOW

/* The places of a window's means (world_sto.h), and of the check's integrals and its seconds. */
#define MEAN_CINJ    0
#define MEAN_CLEVEL  1
#define MEAN_GATE    2
#define CHECK_CLEVEL 0
#define CHECK_GATE   1
#define CHECK_S      2

void world_sto_init(world_sto_t *s)
{
  (void)memset(s, 0, sizeof(*s));
  s->loop = PILOT_BIAS;
  s->pc = 1.0;
  s->drain = VCC;
  s->gate_at = -1.0;
  s->c_high = true;
  s->cmp1 = -CMP_RAIL;
  s->cmp2 = -CMP_RAIL;
  s->disturbed = -1.0;
}

/** Whether the keepalive's every gap in the step, from the last edge before it, is within
    HOLD_GAP: PA10 moved between two steps is an edge at this one's start. */
static bool pumping(world_sto_t *s, const world_sto_in_t *in, double dt)
{
  double last = (in->keepalive != s->pin) ? 0.0 : -s->since;
  double worst = 0.0;

  for (uint32_t k = 0U; k < in->edges; k++)
  {
    const double at = (in->at != NULL) ? (double)in->at[k]
                                       : (((double)k + 0.5) * dt / (double)in->edges);

    worst = upper(worst, at - last);
    last = at;
  }
  worst = upper(worst, dt - last);
  s->since = dt - last;
  return worst <= HOLD_GAP;
}

/** Whether the chain may hold in `now`: pumped, or down - FAULTOUT low. */
static bool holdable(const world_sto_t *s, const world_sto_regime_t *now)
{
  return now->pumping || (s->fault <= 0.0);
}

/** The same regime but for the pump. */
static bool alike(const world_sto_regime_t *a, const world_sto_regime_t *b)
{
  return (a->pilot_volts == b->pilot_volts) && (a->pilot_hz == b->pilot_hz)
         && (a->noise_volts == b->noise_volts) && (a->rail5 == b->rail5)
         && (a->pgood == b->pgood);
}

static bool same(const world_sto_regime_t *a, const world_sto_regime_t *b)
{
  return alike(a, b) && (a->pumping == b->pumping);
}

/** The regime taken up: its windows from here. */
static void adopt(world_sto_t *s, const world_sto_regime_t *now)
{
  (void)memset(s->sums, 0, sizeof(s->sums));
  s->window = 0.0;
  s->settled = false;
  s->held = false;
  s->disturbed = -1.0;
  s->regime = *now;
}

/** A disturbance that goes on: no settling, no check, and past HOLD_AWAY a change of regime. */
static void sto_away(world_sto_t *s, float dt, const world_sto_regime_t *now)
{
  s->away += dt;
  s->disturbed = 0.0;
  (void)memset(s->check, 0, sizeof(s->check));
  if (s->away > HOLD_AWAY)
  {
    adopt(s, now);
  }
}

/** The settled regime's means over HOLD_CHECK held against those before the disturbance: held on, or adopted anew. */
static void sto_checked(world_sto_t *s, float dt, const world_sto_regime_t *now)
{
  s->check[CHECK_CLEVEL] += s->clevel * dt;
  s->check[CHECK_GATE] += s->gate * dt;
  s->check[CHECK_S] += dt;
  if (!(s->check[CHECK_S] >= HOLD_CHECK))
  {
    /* Not a whole check yet. */
  }
  else if ((fabs((s->check[CHECK_CLEVEL] / s->check[CHECK_S]) - s->means[MEAN_CLEVEL]) < HOLD_CHECK_V) &&
           (fabs((s->check[CHECK_GATE] / s->check[CHECK_S]) - s->means[MEAN_GATE]) < HOLD_GATE))
  {
    s->held = true;
    s->disturbed = -1.0;
  }
  else
  {
    adopt(s, now);
  }
}

static void sto_disturbed(world_sto_t *s, const world_sto_in_t *in, float dt,
                          const world_sto_regime_t *now, bool away)
{
  world_sto_run(s, in, dt);
  if (away)
  {
    sto_away(s, dt, now);
  }
  else if (s->disturbed < HOLD_RECOVER)
  {
    s->disturbed += dt;                     /* the pump back, Clevel's excursion decaying */
  }
  else if (!s->settled)
  {
    s->disturbed = -1.0;                    /* the settling goes on, the gap left out */
  }
  else
  {
    sto_checked(s, dt, now);
  }
}

static void sto_window(world_sto_t *s, const world_sto_in_t *in, float dt,
                       const world_sto_regime_t *now, bool kept)
{
  world_sto_run(s, in, dt);

  /* The windows: a regime's outputs averaged over HOLD_WINDOW; two in a row agreeing, held. */
  if (!kept)
  {
    adopt(s, now);
  }
  s->sums[0] += s->cinj * dt;
  s->sums[1] += s->clevel * dt;
  s->sums[2] += s->gate * dt;
  s->window += dt;
  if (s->window >= HOLD_WINDOW)
  {
    const double cinj = s->sums[0] / s->window;
    const double clevel = s->sums[1] / s->window;
    const double gate = s->sums[2] / s->window;

    s->held = s->settled && holdable(s, now) && (fabs(cinj - s->means[MEAN_CINJ]) < HOLD_V)
              && (fabs(clevel - s->means[MEAN_CLEVEL]) < HOLD_V) && (fabs(gate - s->means[MEAN_GATE]) < HOLD_GATE);
    s->means[MEAN_CINJ] = cinj;
    s->means[MEAN_CLEVEL] = clevel;
    s->means[MEAN_GATE] = gate;
    s->settled = true;
    (void)memset(s->sums, 0, sizeof(s->sums));
    s->window = 0.0;
  }
}

static void sto_step_positive(world_sto_t *s, const world_sto_in_t *in, float dt)
{
  const world_sto_regime_t now =
  {
    in->pilot_volts, in->pilot_hz, in->noise_volts, pumping(s, in, dt), in->rail5,
    s->pgood ? ((in->link_volts > UV_OFF) && (in->link_volts < OV_OFF))
             : ((in->link_volts > UV_ON) && (in->link_volts < OV_ON))
  };
  const bool kept = same(&now, &s->regime);
  const bool away = !kept && alike(&now, &s->regime);

  /* The pump off the regime's, held or settling: run from the state, the windows kept. */
  if (away && (s->disturbed < 0.0))
  {
    s->disturbed = 0.0;
    s->away = 0.0;
    (void)memset(s->check, 0, sizeof(s->check));
  }
  if ((s->disturbed >= 0.0) && !alike(&now, &s->regime))
  {
    adopt(s, &now);
  }
  s->held = s->held && kept && holdable(s, &now);
  if (s->held)
  {
    s->pin = ((in->edges & 1U) != 0U) ? !in->keepalive : in->keepalive;
  }
  else if (s->disturbed >= 0.0)
  {
    sto_disturbed(s, in, dt, &now, away);
  }
  else
  {
    sto_window(s, in, dt, &now, kept);
  }
}

void world_sto_step(world_sto_t *s, const world_sto_in_t *in, float dt, world_sto_out_t *out)
{
  if ((isfinite(dt) != 0) && (dt > 0.0f))
  {
    sto_step_positive(s, in, dt);
  }
  /* Held, the windows' means: the state stands at one instant of the ripple. */
  out->cinj = (float)(s->held ? s->means[MEAN_CINJ] : s->cinj);
  out->clevel = (float)(s->held ? s->means[MEAN_CLEVEL] : s->clevel);
  out->reset = (float)s->n_reset;
  out->faultout = (float)s->fault;
  out->vgate = (float)(s->held ? s->means[MEAN_GATE] : s->gate);
}
