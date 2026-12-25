/** wbc_world.c - the robot's world's steps on the host (wbc_world.h): World.advance's arithmetic between MuJoCo's steps,
    its gearboxes' with it, numpy's operation for operation and its own tanh. The host's alone. */
#include "wbc_world.h"
#include "wbc_np.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include <mujoco/mujoco.h>

_Static_assert(sizeof(mjtNum) == sizeof(double), "MuJoCo mjtNum must be IEEE-754 float64");

/** Stack workspace for `stepped` gearbox integration, each array 64-byte aligned for SIMD. */
typedef struct
{
  _Alignas(64) double qd[WBC_PASS_MAX];
  _Alignas(64) double ctrl[WBC_PASS_MAX];
  _Alignas(64) double brake[WBC_PASS_MAX];
  _Alignas(64) double j[WBC_PASS_MAX];
  _Alignas(64) double k[WBC_PASS_MAX];
  _Alignas(64) double top[WBC_PASS_MAX];
  _Alignas(64) double feed[WBC_PASS_MAX];
  _Alignas(64) double trk[WBC_PASS_MAX];
  _Alignas(64) double cd[WBC_PASS_MAX];
  _Alignas(64) double lim[WBC_PASS_MAX];
  _Alignas(64) double mean[WBC_PASS_MAX];
  _Alignas(64) double mdrv[WBC_PASS_MAX];
  _Alignas(64) double rel[WBC_PASS_MAX];
  _Alignas(64) double abw[WBC_PASS_MAX];
  _Alignas(64) double avm[WBC_PASS_MAX];
  _Alignas(64) double adelta[WBC_PASS_MAX];
  _Alignas(64) double agap[WBC_PASS_MAX];
  _Alignas(64) double abk[WBC_PASS_MAX];
  _Alignas(64) double abc[WBC_PASS_MAX];
  _Alignas(64) double amesh[WBC_PASS_MAX];
  _Alignas(64) double ashock[WBC_PASS_MAX];
  _Alignas(64) double apint[WBC_PASS_MAX];
  _Alignas(64) double adrive[WBC_PASS_MAX];
  _Alignas(64) double ahat[WBC_PASS_MAX];
  _Alignas(64) double aobs[WBC_PASS_MAX];
  _Alignas(64) double arate[WBC_PASS_MAX];
  _Alignas(64) double x[WBC_PASS_MAX];
  _Alignas(64) double th[WBC_PASS_MAX];
  _Alignas(64) double th0[WBC_PASS_MAX];
  int                 act[WBC_PASS_MAX];
} wbc_step_buf_t;

void wbc_world_rated(wbc_steps_t *s, double span)
{
  const int              n = s->pass->n;
  double *restrict       rate = s->rate;
  double *restrict       was = s->was;
  const double *restrict target = s->target;

  if (span > 1e-9)
  {
    for (int i = 0; i < n; i++)
    {
      rate[i] = (target[i] - was[i]) / span;
    }
  }
  for (int i = 0; i < n; i++)
  {
    was[i] = target[i];
  }
}

/* np.tanh of `n` doubles `x` into `y` through numpy's own loop: its bits */
static void nptanh(const wbc_boxes_t *b, double *x, double *y, int n)
{
  char           *args[2] = {(char *)x, (char *)y};
  const ptrdiff_t dims[1] = {(ptrdiff_t)n};
  const ptrdiff_t steps[2] = {(ptrdiff_t)sizeof(double), (ptrdiff_t)sizeof(double)};

  b->tanh(args, dims, steps, b->tanh_data);
}

/* World.advance's `WOUND * boxes.ahead(motor)` and `WOUND * (boxes.w - qvel) * sprung`: each stepped box's rotor asked
   past its setpoint by its wind-up and the play its last torque takes up, its rotor's speed past its link's */
static void ahead(const wbc_steps_t *s, double *restrict at, double *restrict wrate, int n)
{
  const wbc_boxes_t             *b = s->boxes;
  const wbc_world_t             *p = s->pass;
  const double *restrict         bw = b->w;
  const unsigned char *restrict  on_arr = b->on;
  const double                   play_nm = b->play_nm;
  const double                   aw = b->ahead_wind;
  const double                   ap = b->ahead_play;
  const double                   wound = p->wound;
  _Alignas(64) double            x[WBC_PASS_MAX];
  _Alignas(64) double            th[WBC_PASS_MAX];
  _Alignas(64) double            qv[WBC_PASS_MAX];
  _Alignas(64) double            am[WBC_PASS_MAX];
  _Alignas(64) double            ak[WBC_PASS_MAX];
  _Alignas(64) double            ag[WBC_PASS_MAX];
  _Alignas(64) double            aat[WBC_PASS_MAX];
  int                            act[WBC_PASS_MAX];
  int                            na = 0;

  (void)memset(x, 0, sizeof(x));
  (void)memset(th, 0, sizeof(th));
  (void)memset(qv, 0, sizeof(qv));
  (void)memset(am, 0, sizeof(am));
  (void)memset(ak, 0, sizeof(ak));
  (void)memset(ag, 0, sizeof(ag));
  (void)memset(aat, 0, sizeof(aat));
  for (int i = 0; i < n; i++)
  {
    qv[i] = p->qvel[p->vadr[i]];
    if (on_arr[i] != 0U)
    {
      act[na] = i;
      am[na] = p->motor[i];
      ak[na] = b->k[i];
      ag[na] = b->gap[i];
      na++;
    }
  }
  for (int i = 0; i < n; i++)
  {
    at[i] = 0.0;
    wrate[i] = (wound * (bw[i] - qv[i])) * (double)on_arr[i];
  }
  if (na > 0)
  {
    for (int m = 0; m < na; m++)
    {
      x[m] = am[m] / play_nm;
    }
    nptanh(b, x, th, na);
    for (int m = 0; m < na; m++)
    {
      aat[m] = wound * (((aw * am[m]) / ak[m]) + ((ap * ag[m]) * th[m]));
    }
    for (int m = 0; m < na; m++)
    {
      at[act[m]] = aat[m];
    }
  }
}

/** Evaluate initial mesh hyperbolic tangents for unhinged joints into `st->th0`. */
static void step_mesh_tanh(const wbc_boxes_t *restrict b, const wbc_world_t *restrict p, wbc_step_buf_t *restrict st,
                           int n)
{
  int mid_idx[WBC_PASS_MAX];
  int nm = 0;

  for (int i = 0; i < n; i++)
  {
    st->th0[i] = 0.0;
    if ((b->inv_m[i] > 0.0) && (b->mesh[i] != 0.0))
    {
      st->x[nm] = (b->w[i] - p->qvel[p->vadr[i]]) / b->v_mesh[i];
      mid_idx[nm] = i;
      nm++;
    }
  }
  if (nm > 0)
  {
    nptanh(b, st->x, st->th, nm);
    for (int m = 0; m < nm; m++)
    {
      st->th0[mid_idx[m]] = st->th[m];
    }
  }
}

/** Pack active gearbox row `i` into compact index `m` of `st`. */
static void step_pack(const wbc_boxes_t *restrict b, const wbc_world_t *restrict p, wbc_step_buf_t *restrict st, int i,
                      int m, double ti, double fi, double ki, double qi, double ri, double trki)
{
  const double ji = b->j[i];

  st->act[m] = i;
  st->top[m] = ti;
  st->feed[m] = fi;
  st->qd[m] = qi;
  st->ctrl[m] = p->ctrl[i];
  st->brake[m] = (p->shorted[i] != 0U) ? b->damping[i] : 0.0;
  st->j[m] = ji;
  st->k[m] = ki;
  st->mean[m] = 0.0;
  st->mdrv[m] = 0.0;
  st->lim[m] = b->gap[i] + (b->shock[i] / ki);
  st->trk[m] = trki;
  st->cd[m] = (trki > 0.0)
                  ? npmaximum(trki * b->c[i], (2.0 * sqrt((b->k[i] * (1.0 + trki)) * ji)) - ((1.0 + trki) * b->c[i]))
                  : 0.0;
  st->abw[m] = b->w[i];
  st->avm[m] = b->v_mesh[i];
  st->adelta[m] = b->delta[i];
  st->agap[m] = b->gap[i];
  st->abk[m] = b->k[i];
  st->abc[m] = b->c[i];
  st->amesh[m] = b->mesh[i];
  st->ashock[m] = b->shock[i];
  st->apint[m] = b->p_int[i];
  st->adrive[m] = b->drive[i];
  st->ahat[m] = b->hat[i];
  st->aobs[m] = b->observe[i];
  st->arate[m] = ri;
}

/** Advance drive rates, update unstepped boxes, and pack `na` active boxes into `st`. */
static int step_gather(const wbc_steps_t *restrict s, wbc_step_buf_t *restrict st, int n)
{
  const wbc_boxes_t *restrict b = s->boxes;
  const wbc_world_t *restrict p = s->pass;
  const int                   subs = b->substeps;
  const double                dt = s->step_s;
  const double                ease = dt / b->rate_s;
  const double                half = 0.5 * dt;
  const double                third = dt / 3.0;
  int                         na = 0;

  for (int i = 0; i < n; i++)
  {
    const int    vi = p->vadr[i];
    const double im = b->inv_m[i];
    const double b0 = (im > 0.0) ? (b->c[i] + ((b->mesh[i] / b->v_mesh[i]) * (1.0 - (st->th0[i] * st->th0[i])))) : 0.0;
    const double h_mid = (im > 0.0) ? (half / (1.0 + ((third * b0) * im))) : half;
    const double lim_live = ((p->shorted[i] | p->cut[i]) != 0U) ? 0.0 : p->limit[i];
    const int    pd_on = (p->gains[2 * i] > 0.0) ? 1 : 0;
    const double ti = npminimum(b->shock[i], lim_live);
    const double fi = npclip(p->feed[i], -ti, ti);
    const double ki = npmaximum(b->k[i], 1.0);
    const double qi = p->qvel[vi] + (h_mid * p->qacc[vi]);
    const double ri = b->rate[i] + (ease * (((fi - b->asked[i]) / dt) - b->rate[i]));
    const int    act_on = ((ti > 0.0) && (pd_on == 0) && ((fi != 0.0) || (ri != 0.0))) ? 1 : 0;
    const double trki = (act_on != 0) ? b->track[i] : 0.0;

    b->q_step[i] = p->qpos[p->qadr[i]];
    b->went[i] = dt * qi;
    b->rate[i] = ri;
    b->asked[i] = fi;
    if (b->on[i] != 0U)
    {
      step_pack(b, p, st, i, na, ti, fi, ki, qi, ri, trki);
      na++;
    }
    else
    {
      if (subs > 0)
      {
        const double bw_last = (subs > 1) ? qi : b->w[i];

        b->p_int[i] = 0.0;
        b->hat[i] = b->observe[i] * (0.0 - (1.0 * bw_last));
        b->drive[i] = p->ctrl[i];
        b->w[i] = qi;
      }
    }
  }
  return na;
}

/** Scatter updated box state, mean torque `ctrl`, and motor torque back to host arrays. */
static void step_scatter(const wbc_steps_t *restrict s, const wbc_step_buf_t *restrict st, int na)
{
  wbc_boxes_t *restrict b = s->boxes;
  wbc_world_t *restrict p = s->pass;

  for (int m = 0; m < na; m++)
  {
    const int i = st->act[m];

    b->p_int[i] = st->apint[m];
    b->hat[i] = st->ahat[m];
    b->drive[i] = st->adrive[m];
    b->w[i] = st->abw[m];
    b->delta[i] = st->adelta[m];
    p->ctrl[i] = st->mean[m];
    if (st->trk[m] != 0.0)
    {
      p->motor[i] = st->mdrv[m];
    }
  }
}

/** Integrate `subs` gearbox rotor substeps and scatter updated state and mean torques back. */
static void step_substeps(const wbc_steps_t *restrict s, wbc_step_buf_t *restrict st, int na)
{
  const wbc_boxes_t *restrict b = s->boxes;
  const int                   subs = b->substeps;
  const double                h = s->step_s / (double)subs;
  const double                play_nm = b->play_nm;
  const double                inv_subs = (double)subs;

  for (int sub = 0; sub < subs; sub++)
  {
    for (int m = 0; m < na; m++)
    {
      st->rel[m] = st->abw[m] - st->qd[m];
      st->x[m] = st->rel[m] / st->avm[m];
    }
    nptanh(b, st->x, st->th, na);
    for (int m = 0; m < na; m++)
    {
      const double d0 = st->adelta[m];
      const double past = npsign(d0) * npmaximum(fabs(d0) - st->agap[m], 0.0);
      double       passed = (past != 0.0)
                                ? (((st->abk[m] * past) + (st->abc[m] * st->rel[m])) + (st->amesh[m] * st->th[m]))
                                : 0.0;
      double       pi;
      double       ht;
      double       cap;
      double       drive;
      double       wi;

      passed = npclip(passed, -st->ashock[m], st->ashock[m]);
      pi = st->apint[m] + (h * ((st->adrive[m] - (st->brake[m] * st->abw[m])) - st->ahat[m]));
      ht = st->aobs[m] * (pi - (st->j[m] * st->abw[m]));
      cap = npminimum(st->top[m], npmaximum(fabs(ht), fabs(st->feed[m])) + play_nm);
      drive = (st->ctrl[m] + (st->trk[m] * npclip(st->feed[m] - ht, -cap, cap)))
              + (st->cd[m] * ((st->arate[m] / st->k[m]) - st->rel[m]));
      drive = npclip(drive, -st->top[m], st->top[m]);
      wi = (st->abw[m] + ((h * (drive - passed)) / st->j[m])) / (1.0 + ((h * st->brake[m]) / st->j[m]));
      st->apint[m] = pi;
      st->ahat[m] = ht;
      st->adrive[m] = drive;
      st->abw[m] = wi;
      st->adelta[m] = npclip(d0 + (h * (wi - st->qd[m])), -st->lim[m], st->lim[m]);
      st->mean[m] = st->mean[m] + (passed / inv_subs);
      st->mdrv[m] = st->mdrv[m] + (drive / inv_subs);
    }
  }
  step_scatter(s, st, na);
}

/* Boxes.step on ctrl at the step's middle (the start's speed and half a step of the last acceleration): what each
   stepped box passes on to its link - its wind-up past the play, its damping, its mesh's friction -, its rotor
   stepped `substeps` times on its board's drive - the command, its torque loop on its observer's estimate against
   the feed, within its peak -, braked where its drive is shorted; ctrl the mean each stepped box passed on */
static void stepped(const wbc_steps_t *s, int n)
{
  wbc_step_buf_t st;
  int            na;

  step_mesh_tanh(s->boxes, s->pass, &st, n);
  na = step_gather(s, &st, n);
  if (na > 0)
  {
    step_substeps(s, &st, na);
  }
}

/* Boxes.moved: each stepped rotor's angle past its link, its rotor's turn less where its link landed */
static void moved(const wbc_steps_t *s, int n)
{
  const wbc_boxes_t             *b = s->boxes;
  const wbc_world_t             *p = s->pass;
  double *restrict               delta = b->delta;
  const double *restrict         went = b->went;
  const double *restrict         q_step = b->q_step;
  const double *restrict         qpos = p->qpos;
  const int *restrict            qadr = p->qadr;
  const unsigned char *restrict  on = b->on;
  _Alignas(64) double            qp[WBC_PASS_MAX];

  for (int i = 0; i < n; i++)
  {
    qp[i] = qpos[qadr[i]];
  }
  for (int i = 0; i < n; i++)
  {
    delta[i] = delta[i] + ((went[i] - (qp[i] - q_step[i])) * (double)on[i]);
  }
}

void wbc_world_drives(wbc_steps_t *s, double since)
{
  const int           n = (s->pass->n < WBC_PASS_MAX) ? s->pass->n : WBC_PASS_MAX;
  _Alignas(64) double at[WBC_PASS_MAX];
  _Alignas(64) double wrate[WBC_PASS_MAX];

  (void)memset(at, 0, sizeof(at));
  (void)memset(wrate, 0, sizeof(wrate));
  if (s->boxes != NULL)
  {
    ahead(s, at, wrate, n);
  }
  wbc_pass_ctrl(s->pass, since, (s->boxes != NULL) ? at : NULL, (s->boxes != NULL) ? wrate : NULL);
  wbc_pass_motor(s->pass, s->step_s);
  if (s->boxes != NULL)
  {
    stepped(s, n);
  }
}

void wbc_world_stuck_step(wbc_steps_t *s)
{
  if (s->stuck != NULL)
  {
    wbc_world_stuck(s->d, s->stuck);
  }
}

void wbc_world_before(wbc_steps_t *s, double since)
{
  s->pass->pelvis_saved = 0;
  wbc_world_drives(s, since);
  wbc_world_stuck_step(s);
}

/** An inverter's DC current at all its modulation, of its phase current's peak (dclink.MODULATED): sqrt(3) / 2. */
#define MODULATED 0.8660254037844386
/** The least ohms a joint's drive is divided by: one with no drive has none (dclink.OHM_LEAST). */
#define OHM_LEAST 1e-6

/** Gather motor currents and shunt sink capacities across `n` drives, each one's phase current `q_abs` and what its board
    takes besides, `rest`. */
static void link_currents(const wbc_steps_t *s, const double *restrict speed, double *restrict spare,
                          double *restrict i_mot, double *restrict i_sink, double *restrict q_abs, double *restrict rest,
                          int n)
{
  const double *restrict motor = s->pass->motor;
  const double *restrict kt = s->link_kt;
  const double *restrict amps = s->link_amps;
  const double *restrict ohm = s->link_ohm;
  const double *restrict house_j = s->link_house_j;
  const double *restrict eta = s->link_eta;
  const double *restrict inv_eta = s->link_inv_eta;
  const double *restrict sw_a = s->link_sw_a;
  const double *restrict sw_i = s->link_sw_i;
  const double *restrict aux_w = s->link_aux_w;
  const double *restrict v_board_prev = s->link_v_board;

  for (int i = 0; i < n; i++)
  {
    const double mi = motor[i];
    const double pm = mi * speed[i];
    const double qb = mi / kt[i];
    const double q = (pm >= 0.0) ? qb : (qb * (eta[i] * eta[i]));
    const double sp = sqrt(npmaximum((amps[i] * amps[i]) - (q * q), 0.0));
    const double pair = (pm >= 0.0) ? (pm * inv_eta[i]) : (pm * eta[i]);
    const double pcond = ohm[i] * (q * q);
    const double vb = v_board_prev[i];
    const double psw = (sw_a[i] + (sw_i[i] * fabs(q))) * vb;
    const double pn = ((pair + pcond) + (house_j[i] + psw)) + aux_w[i];

    spare[i] = sp;
    q_abs[i] = fabs(q);
    rest[i] = ((house_j[i] + psw) + aux_w[i]) / vb;
    i_mot[i] = pn / vb;
    i_sink[i] = (ohm[i] * (sp * sp)) / vb;
  }
}

/** Each motor current of `n` no more than its bridge passes at all its modulation: of its phase current, and drawn of what
    its board's volts hold against its back-EMF where that is less. */
static void link_held(const wbc_steps_t *s, const double *restrict speed, const double *restrict q_abs,
                      const double *restrict rest, double *restrict i_mot, int n)
{
  const double *restrict kt = s->link_kt;
  const double *restrict ohm = s->link_ohm;
  const double *restrict v_board_prev = s->link_v_board;

  for (int i = 0; i < n; i++)
  {
    const double left = (MODULATED * v_board_prev[i]) - (kt[i] * fabs(speed[i]));
    const double held = npmaximum(left / npmaximum(ohm[i], OHM_LEAST), 0.0);
    const double most = MODULATED * npminimum(q_abs[i], held);

    i_mot[i] = npmaximum(npminimum(i_mot[i], most + rest[i]), -(MODULATED * q_abs[i]));
  }
}

/* dclink.step: vectorized per-joint prep/output around wbc_link.c battery & daisy-chain helpers */
static void linked(wbc_steps_t *s)
{
  const wbc_world_t     *p = s->pass;
  const int              n = (p->n < WBC_PASS_MAX) ? p->n : WBC_PASS_MAX;
  const int              m = (s->knots < WBC_LINK_KNOTS) ? s->knots : WBC_LINK_KNOTS;
  const double           left = s->link_left[0];
  const double           dt = s->step_s;
  double *restrict       link_id = s->link_id;
  const double *restrict qvel = p->qvel;
  const int *restrict    vadr = p->vadr;
  _Alignas(64) double    speed[WBC_PASS_MAX];
  _Alignas(64) double    spare[WBC_PASS_MAX];
  _Alignas(64) double    bled[WBC_PASS_MAX];
  _Alignas(64) double    i_mot[WBC_PASS_MAX];
  _Alignas(64) double    i_sink[WBC_PASS_MAX];
  _Alignas(64) double    q_abs[WBC_PASS_MAX];
  _Alignas(64) double    besides[WBC_PASS_MAX];
  _Alignas(64) double    into[WBC_LINK_KNOTS];
  double                 rest;
  double                 v_new;
  double                 share;
  double                 bleed;

  (void)memset(speed, 0, sizeof(speed));
  (void)memset(spare, 0, sizeof(spare));
  (void)memset(bled, 0, sizeof(bled));
  (void)memset(i_mot, 0, sizeof(i_mot));
  (void)memset(i_sink, 0, sizeof(i_sink));
  (void)memset(q_abs, 0, sizeof(q_abs));
  (void)memset(besides, 0, sizeof(besides));
  (void)memset(into, 0, sizeof(into));
  for (int i = 0; i < n; i++)
  {
    speed[i] = ((s->boxes != NULL) && (s->boxes->on[i] != 0U)) ? s->boxes->w[i] : qvel[vadr[i]];
  }
  link_currents(s, speed, spare, i_mot, i_sink, q_abs, besides, n);
  link_held(s, speed, q_abs, besides, i_mot, n);
  for (int k = 0; k < m; k++)
  {
    into[k] = npminimum(npmaximum(left - s->link_knot[k], 0.0), s->link_span[k]);
  }
  rest = s->pack_v + wbc_dot(s->blas, s->link_slope, 1, into, 1, m);
  wbc_world_link_step(s, n, i_mot, i_sink, rest, &v_new, &share);
  for (int i = 0; i < n; i++)
  {
    const double id = spare[i] * share;

    link_id[i] = id;
    bled[i] = id * id;
  }
  bleed = wbc_dot(s->blas, s->link_ohm, 1, bled, 1, n);
  s->link_peak[0] = npmaximum(s->link_peak[0], v_new);
  s->link_bled[0] += bleed * dt;
}

/* room.touched: the lamp toggled where a hand touches its switch, not twice within its dead time */
static void switched(wbc_steps_t *s)
{
  double since = s->switched + s->step_s;

  if ((since >= s->switch_s) && (s->d->ncon > 0))
  {
    if (wbc_world_paired(s, s->switch_geom, s->hands, INFINITY) != 0)
    {
      s->lamp = (s->lamp != 0) ? 0 : 1;
      since = 0.0;
    }
  }
  s->switched = since;
}

void wbc_world_contacts_after(wbc_steps_t *s)
{
  if (s->stuck != NULL)
  {
    wbc_world_slipped(s->d, s->stuck);
  }
  if (s->switch_geom != NULL)
  {
    switched(s);
  }
}

void wbc_world_rest_after(wbc_steps_t *s)
{
  if (s->boxes != NULL)
  {
    moved(s, (s->pass->n < WBC_PASS_MAX) ? s->pass->n : WBC_PASS_MAX);
  }
  wbc_pass_metered(s->pass, (s->boxes != NULL) ? s->boxes->w : NULL, s->step_s);
  linked(s);
}

void wbc_world_after(wbc_steps_t *s)
{
  wbc_world_contacts_after(s);
  wbc_world_rest_after(s);
}

double wbc_world_time(const wbc_steps_t *s)
{
  return s->d->time;
}
