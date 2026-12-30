/** thermal_run.c - The board's thermal observer a slice at a time, its envelope held. */
#include "thermal_run.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void thermal_run_init(thermal_run_t *r, const thermal_cfg_t *base, const thermal_loss_t *loss,
                      float start_c)
{
  thermal_cfg_t cfg;

  r->base = *base;
  r->loss = *loss;
  /* Fresh every boot: scales at one, the room at the start, doubted whole. */
  thermal_ident_init(&r->ident, start_c, THERMAL_IDENT_NOISE_K);
  thermal_ident_apply(&r->ident, &r->base, &cfg);
  thermal_init(&r->th, &cfg, start_c);
  (void)memset(&r->power, 0, sizeof(r->power));
  (void)memset(&r->budget, 0, sizeof(r->budget));
  r->margin = 1.0f;
  r->trip_cap = 1.0f;
  r->trip_ms = 0U;
  r->winding_derate = 1.0f;
  r->slewed = 1.0f;
  r->hold_amps = 0.0f;
  r->derate = 1.0f;
  r->trips = 0U;
}

void thermal_run_identify(thermal_run_t *r)
{
  thermal_ident_init(&r->ident, r->th.ambient, THERMAL_IDENT_NOISE_K);
  thermal_ident_apply(&r->ident, &r->base, &r->th.cfg);
}

void thermal_run_refresh(thermal_run_t *r)
{
  thermal_ident_apply(&r->ident, &r->base, &r->th.cfg);
}

void thermal_run_winding(thermal_cfg_t *cfg, float k_per_w, float j_per_k)
{
  const int into_iron = thermal_sink_edge(THERMAL_WINDING);

  cfg->capacity[THERMAL_WINDING] = j_per_k;
  if ((k_per_w > 0.0f) && (into_iron >= 0))
  {
    cfg->r_edge[into_iron] = THERMAL_WINDING_INTO_IRON * k_per_w;
    cfg->to_ambient[THERMAL_STATOR] = (1.0f - THERMAL_WINDING_INTO_IRON) * k_per_w;
  }
}

float thermal_run_trip_cap(const thermal_run_t *r, uint32_t clock_ms)
{
  float cap = 1.0f;

  if (!(r->trip_cap >= 1.0f))
  {
    const uint32_t since_ms = clock_ms - r->trip_ms;
    const float back = (float)since_ms / 1000.0f * THERMAL_TRIP_RECOVER_PER_S;
    const float held = r->trip_cap + back;

    cap = (held < 1.0f) ? held : 1.0f;
  }
  return cap;
}

/** The margin at `clock_ms`: the identification's for its doubt, or the trip cap, whichever
    keeps more in hand. */
static float margin_at(const thermal_run_t *r, uint32_t clock_ms)
{
  const float earned = thermal_ident_margin(&r->ident, r->margin_floor);
  const float cap = thermal_run_trip_cap(r, clock_ms);

  return (cap < earned) ? cap : earned;
}

void thermal_run_envelope(thermal_run_t *r, uint32_t clock_ms)
{
  const float margin = margin_at(r, clock_ms);

  r->soa = r->record;
  for (int i = 0; i < (int)THERMAL_NODES; i++)
  {
    /* The trip keeps the record's ceiling; the trim below is the throttle's. */
    r->soa.trip_c[i] = r->soa.limit_c[i];
    if (r->soa.limit_c[i] > THERMAL_MARGIN_REF_C)
    {
      r->soa.limit_c[i] = THERMAL_MARGIN_REF_C
                          + (margin * (r->soa.limit_c[i] - THERMAL_MARGIN_REF_C));
    }
  }
  r->margin = margin;
}

void thermal_run_follow(thermal_run_t *r, uint32_t clock_ms)
{
  if (fabsf(margin_at(r, clock_ms) - r->margin) >= THERMAL_MARGIN_STEP)
  {
    thermal_run_envelope(r, clock_ms);
  }
}

/** The losses with every phase at `amps` of amplitude and the rest as `load` has it: the hot
    swap's from the run's own, the link's current following the phases'. */
static void power_at(const thermal_run_t *r, const thermal_load_t *load, const float *phase_c,
                     float amps, thermal_power_t *out)
{
  thermal_load_t at = *load;
  float squares = 0.0f;

  for (int leg = 0; leg < 3; leg++)
  {
    const float a = load->phase_amps[leg];

    squares += (load->phase_sq[leg] > 0.0f) ? load->phase_sq[leg] : (a * a);
    at.phase_amps[leg] = (leg == 0) ? amps : (-0.5f * amps);
    at.phase_sq[leg] = 0.5f * amps * amps;
  }
  at.link_amps = 0.0f;
  thermal_power_estimate(out, &at, &r->loss, phase_c);
  /* Three phases' mean squares are 1.5 of an amplitude's square. */
  if (squares > 1.0e-3f)
  {
    out->watt[THERMAL_HOTSWAP] += r->power.watt[THERMAL_HOTSWAP] * 1.5f * amps * amps / squares;
  }
}

/** Whether every node the clamp reaches keeps `seconds` to its throttle point with `p` in it
    for what the run has, `net` its flows now: none warming there or past it. */
static bool holds(const thermal_run_t *r, const thermal_power_t *p, const float *net,
                  float seconds)
{
  const thermal_t *th = &r->th;
  bool kept = true;

  for (int i = 0; (i < (int)THERMAL_NODES) && kept; i++)
  {
    const bool driven = !r->soa.undriven[i];
    const bool blind = driven && (r->soa.limit_c[i] > 0.0f)
                       && (!isfinite(th->ambient) || !isfinite(p->watt[i]) || !isfinite(r->power.watt[i])
                           || !isfinite(net[i]) || !isfinite(th->t[i]));
    const float span = r->soa.limit_c[i] - th->ambient;
    const float gain = net[i] + p->watt[i] - r->power.watt[i];
    const float capacity = th->cfg.capacity[i];
    const bool warms = !blind && driven && (span > 0.0f) && (gain > 0.0f) && (capacity > 0.0f);

    kept = !blind;
    if (warms)
    {
      const float at = (th->cfg.rth_die[i] > 0.0f)
                       ? thermal_junction(th, p, (thermal_node_t)i) : th->t[i];
      const float togo = th->ambient + (r->soa.throttle_at * span) - at;

      kept = !((togo * capacity) < (gain * seconds));
    }
  }
  return kept;
}

float thermal_run_hold_amps(const thermal_run_t *r, const thermal_load_t *load, float most)
{
  const float phase_c[3] = { r->th.t[THERMAL_DRIVER_U], r->th.t[THERMAL_DRIVER_V],
                             r->th.t[THERMAL_DRIVER_W] };
  float net[THERMAL_NODES];
  thermal_power_t p;
  float low = 0.0f;
  float high = most;

  thermal_net_flows(&r->th, &r->power, r->th.speed_rpm, net);
  power_at(r, load, phase_c, most, &p);

  const bool all = holds(r, &p, net, THERMAL_HOLD_S);
  const int halvings = all ? 0 : THERMAL_HOLD_HALVINGS;

  for (int k = 0; k < halvings; k++)
  {
    const float mid = 0.5f * (low + high);

    power_at(r, load, phase_c, mid, &p);

    const bool kept = holds(r, &p, net, THERMAL_HOLD_S);

    low = kept ? mid : low;
    high = kept ? high : mid;
  }
  return all ? most : low;
}

/** The throttle's factor as applied: down at once, up at THERMAL_DERATE_RECOVER_PER_S. */
static float ramp(thermal_run_t *r, float want, uint32_t since_ms)
{
  const float target = isfinite(want) ? want : 0.0f;
  float       held = isfinite(r->slewed) ? r->slewed : 0.0f;

  if (target <= held)
  {
    held = target;
  }
  else
  {
    held += THERMAL_DERATE_RECOVER_PER_S * ((float)since_ms / 1000.0f);
    held = (held > target) ? target : held;
  }
  held = !(held >= 0.0f) ? 0.0f : ((held > 1.0f) ? 1.0f : held);
  r->slewed = held;
  return held;
}

static void pump(void (*between)(void))
{
  if (between != NULL)
  {
    between();
  }
}

void thermal_run_slice(thermal_run_t *r, const thermal_run_in_t *in, thermal_run_out_t *out,
                       void (*between)(void))
{
  const float dt = (float)in->slice_ms / 1000.0f;
  /* The FET tempco feeds on the observer's own last estimate: the driver node a leg heats is
     the junction its on-resistance follows. */
  const float phase_c[3] = { r->th.t[THERMAL_DRIVER_U], r->th.t[THERMAL_DRIVER_V],
                             r->th.t[THERMAL_DRIVER_W] };

  thermal_power_estimate(&r->power, &in->load, &r->loss, phase_c);
  thermal_step(&r->th, &r->power, &in->seen, &in->load, dt);
  pump(between);
  /* The identification beside it, on the same power and slice; a sample that moves the
     scales re-applies them at once. */
  if (thermal_ident_step(&r->ident, &r->th, &r->base, &r->power, &in->load, &in->seen, dt))
  {
    thermal_ident_apply(&r->ident, &r->base, &r->th.cfg);
  }
  pump(between);
  /* The room is the identification's: no sensor reads it. */
  r->th.ambient = thermal_ident_ambient(&r->ident);
  thermal_budget(&r->th, &r->power, &r->soa, &r->budget);
  pump(between);
  /* The winding's own factor, so a host can say which envelope holds the stage back; the
     whole's already includes it. */
  r->winding_derate = thermal_node_derate(&r->th, &r->power, &r->soa, THERMAL_WINDING);

  pump(between);
  /* What the stage may carry, and of the clamp: asked no more, no node comes to throttle. */
  r->hold_amps = thermal_run_hold_amps(
    r, &in->load, (in->clamp_amps > 0.0f) ? in->clamp_amps : THERMAL_HOLD_MOST_A);
  {
    const float throttle = ramp(r, r->budget.derate, in->slice_ms);
    const float held = (in->clamp_amps > 0.0f) ? (r->hold_amps / in->clamp_amps) : 1.0f;

    r->derate = in->wep ? 1.0f : ((held < throttle) ? held : throttle);
    /* A clamp held under its record's is throttled: the word a host reads. */
    r->budget.throttling = r->derate < 1.0f;
  }
  out->derate = r->derate;
  out->drop = r->budget.tripped && in->switching;
  if (out->drop)
  {
    /* The envelope shrinks to the trip cap, recovering from now. */
    r->trips++;
    r->trip_cap = THERMAL_TRIP_MARGIN;
    r->trip_ms = in->clock_ms;
    thermal_run_envelope(r, in->clock_ms);
  }
}
