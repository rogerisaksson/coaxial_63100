/** wbc_wait.c - the rows of the robot's table that wait, and those that wake it (wbc_imp.h):
    machine.law.waits.held_rows, risen_rows, borne_rows, played_rows, latched_rows and woken_rows on its law's arrays, numpy's
    and Python's
    arithmetic operation for operation (wbc_np.h, wbc_blas.h). Portable C11, the host's alone. */
#include "wbc_imp.h"
#include "wbc_np.h"

#include <math.h>
#include <stdbool.h>

/** The rows due this pass of those `halts` marks: whether any, the earliest's `at`. */
static int due_rows(const wbc_wait_t *w, const double *tab, int n, const unsigned char *halts, double t, double dt,
                    double *first)
{
  int any = 0;

  *first = INFINITY;
  for (int r = 0; r < n; r++)
  {
    const double at = tab[(r * w->table) + w->at];

    if (halts[r] && (at <= (t + w->edge_s)) && (at > (t - dt) + w->edge_s))
    {
      any = 1;
      *first = npminimum(*first, at);
    }
  }
  return any;
}

/** The rows from `first` on shifted `shift`. */
static void shifted(const wbc_wait_t *w, double *tab, int n, double shift, double first)
{
  for (int r = 0; r < n; r++)
  {
    double *at = &tab[(r * w->table) + w->at];

    *at = *at + (shift * ((*at >= first) ? 1.0 : 0.0));
  }
}

void wbc_wait_held(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *a, const double *out,
                   double t, double dt, double held_s, double got[3])
{
  unsigned char halts[WBC_WAIT_ROWS] = {0};
  const bool    swung = npmaximum(a[k->a_swings], a[k->a_swings + 1]) > 0.0;
  const double  stepping = ((a[k->a_need] > 0.0) || swung) ? 1.0 : 0.0;
  const int     rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  double        first;

  for (int r = 0; r < rows; r++)
  {
    const double *row = &tab[r * w->table];

    halts[r] = ((row[w->said_gain] > 0.5) && (row[w->vals_gain] < w->halt_gain)) ? 1U : 0U;
  }
  const double active = stepping * (double)due_rows(w, tab, rows, halts, t, dt, &first);
  const double held = active * held_s;
  const double turns = out[k->o_turns];
  const bool   few = held <= ((w->held_turns * w->phi_w) / npmax(turns, w->tiny));
  const double within = ((turns > w->tiny) && few) ? 1.0 : 0.0;
  const double shift = (dt * active) * within;

  first = first - w->edge_s;
  shifted(w, tab, rows, shift, first);
  got[0] = shift;
  got[1] = first;
  got[2] = held + (active * dt);
}

/** Whether the robot's capture point `xi` stands outside the soles that stand, 1 or 0: a sole being placed, in the
    air, holds it up nowhere; along their way over their middle (their boxes meaned by how each stands), across
    over either. */
static double outside_of(const wbc_imp_t *k, const double *a, const double lo[2][2], const double hi[2][2],
                         const double xi[2])
{
  const double off[2] = {k->big * (1.0 - a[k->a_stance]), k->big * (1.0 - a[k->a_stance + 1])};
  const double total = npmax(a[k->a_stance] + a[k->a_stance + 1], k->tiny);
  const double w0 = a[k->a_stance] / total;
  const double w1 = a[k->a_stance + 1] / total;
  const double lmin[2] = {(w0 * lo[0][0]) + (w1 * lo[1][0]), npminimum(lo[0][1] + off[0], lo[1][1] + off[1])};
  const double hmax[2] = {(w0 * hi[0][0]) + (w1 * hi[1][0]), npmaximum(hi[0][1] - off[0], hi[1][1] - off[1])};

  return ((xi[0] < lmin[0]) || (xi[1] < lmin[1]) || (xi[0] > hmax[0]) || (xi[1] > hmax[1])) ? 1.0 : 0.0;
}

void wbc_wait_risen(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                    const double *a, const double *st, double t, double dt, double prop_until, double got[3])
{
  unsigned char rises[WBC_WAIT_ROWS] = {0};
  const double *rot = &fr[k->f_rot];
  const int     rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  /* what bears the robot off its soles, its hands' share with it (wbc_imp.c's latch) */
  const double  bears = y[k->y_prop] + (y[k->y_palms] + y[k->y_palms + 1]);
  const double  has_prop = (bears >= k->prop_release) ? 1.0 : 0.0;
  const double  until = has_prop * (t + w->prop_linger_s) + (1.0 - has_prop) * prop_until;
  const double  propped = ((bears >= k->prop_release) || (t <= until)) ? 1.0 : 0.0;
  const double  to_ax = st[w->st_to_z + k->axial];
  const double  to_sag = st[w->st_to_z + k->sagittal];
  const double  to_zmp = st[w->st_to_z + w->zmp];
  double        c[3];
  double        v[3];
  double        xi[2];
  double        sr[2][3];
  double        flat[2][2];
  double        edge[2];
  double        tilt[2];
  double        lo[2][2];
  double        hi[2][2];
  double        first;

  wbc_mv(&k->blas, rot, 3, 3, &y[k->y_com], c);
  wbc_mv(&k->blas, rot, 3, 3, &y[k->y_vcom], v);
  const double om = sqrt(k->g / npmax(c[2] - fr[k->f_floor], k->low_m));

  wbc_mm3(&k->blas, &y[k->y_sole], 2, rot, 1, &sr[0][0]);
  for (int b = 0; b < 2; b++)
  {
    xi[b] = c[b] + (v[b] / om);
    flat[b][0] = sr[b][0];
    flat[b][1] = sr[b][1];
    edge[b] = a[k->a_edge + b];
    tilt[b] = y[k->y_tilt + b];
  }
  wbc_imp_boxes(k, flat, edge, tilt, lo, hi);
  const double outside = outside_of(k, a, lo, hi, xi);

  /* a row raises the robot onto its soles (ZMP in its support) with its centre of mass from the robot's heels' edge
   * on */
  for (int r = 0; r < rows; r++)
  {
    const double *row = &tab[r * w->table];
    const double  sag = (row[w->said_z + k->sagittal] > 0.5) ? row[w->vals_z + k->sagittal] : to_sag;
    const double  zmp = (row[w->said_z + w->zmp] > 0.5) ? row[w->vals_z + w->zmp] : to_zmp;
    const bool    low = row[w->vals_z + k->axial] < (npmin(to_ax, w->rise_axial_cap) - 1e-6);

    rises[r] = ((row[w->said_z + k->axial] > 0.5) && low && (sag >= -1.0) && (zmp > 0.5)) ? 1U : 0U;
  }
  const double shift = ((dt * propped) * outside) * (double)due_rows(w, tab, rows, rises, t, dt, &first);

  first = first - w->edge_s;
  shifted(w, tab, rows, shift, first);
  got[0] = shift;
  got[1] = first;
  got[2] = until;
}

void wbc_wait_landed(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *st,
                     double t, double dt, double got[3])
{
  unsigned char lowers[WBC_WAIT_ROWS] = {0};
  const int     rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  const bool    unloaded = npmaximum(y[k->y_load], y[k->y_load + 1]) < k->touch_n;
  const double  airborne = (unloaded && (y[k->y_prop] <= 0.0)) ? 1.0 : 0.0;
  const double  to_ax = st[w->st_to_z + k->axial];
  double        first;

  for (int r = 0; r < rows; r++)
  {
    const double *row = &tab[r * w->table];

    lowers[r] = ((row[w->said_z + k->axial] > 0.5) && (row[w->vals_z + k->axial] > (to_ax + 1e-6))) ? 1U : 0U;
  }
  const double shift = (dt * airborne) * (double)due_rows(w, tab, rows, lowers, t, dt, &first);

  first = first - w->edge_s;
  shifted(w, tab, rows, shift, first);
  got[0] = shift;
  got[1] = first;
}

void wbc_wait_sunk(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                   double t, double dt, double got[3])
{
  unsigned char rises[WBC_WAIT_ROWS] = {0};
  const double *rot = &fr[k->f_rot];
  const int     rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  const double  vz = ((rot[6] * y[k->y_vcom]) + (rot[7] * y[k->y_vcom + 1])) + (rot[8] * y[k->y_vcom + 2]);
  double        first;

  for (int r = 0; r < rows; r++)
  {
    rises[r] = (tab[(r * w->table) + w->rise] > 0.5) ? 1U : 0U;
  }
  const double shift = (dt * ((vz < 0.0) ? 1.0 : 0.0)) * (double)due_rows(w, tab, rows, rises, t, dt, &first);

  first = first - w->edge_s;
  shifted(w, tab, rows, shift, first);
  got[0] = shift;
  got[1] = first;
}

/** machine.law.waits.over: the lesser of how far the robot's centre of mass and its capture point stand ahead of its
    soles' back edge along its way, m - the hindmost sole's middle less its ZMP's reach behind it -, behind it
    negative. */
static double over(const wbc_imp_t *k, const double *y, const double *fr)
{
  const double *r = &fr[k->f_rot];
  const double *c = &y[k->y_com];
  const double *v = &y[k->y_vcom];
  const double *s = &y[k->y_sole];
  const double  om = fr[k->f_omega];
  const double  back = npminimum((r[0] * s[0]) + (r[1] * s[1]) + (r[2] * s[2]), (r[0] * s[3]) + (r[1] * s[4]) + (r[2] * s[5]))
                     - k->extent[0];
  const double  com = (r[0] * c[0]) + (r[1] * c[1]) + (r[2] * c[2]);

  return npminimum(com, com + (r[0] * (v[0] / om) + (r[1] * (v[1] / om)) + (r[2] * (v[2] / om)))) - back;
}

/** Whether a row of contact column `contact` waits on what bears the robot now, `held` its seat's share, both
    palms', its left's, its right's and its soles': a seat short of the robot's support, no palm bearing, one side's
    limb at its share or under it, the soles short of theirs or the robot not over them (`under`). */
static bool borne_short(const wbc_imp_t *k, const wbc_wait_t *w, double contact, const double held[5], bool under)
{
  const bool seat = ((contact > 0.5) && (contact < 1.5)) && (held[0] < k->prop_on);
  const bool any = ((contact > 1.5) && (contact < (w->palm_left - 0.5))) && (held[1] <= 0.0);
  const bool left = ((contact > (w->palm_left - 0.5)) && (contact < (w->palm_right - 0.5)))
                    && (held[2] <= (contact - w->palm_left));
  const bool right = (contact > (w->palm_right - 0.5)) && (held[3] <= (contact - w->palm_right));
  const bool soles = (contact < 0.0) && ((held[4] < -contact) || under);

  return seat || any || left || right || soles;
}

void wbc_wait_borne(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *y, const double *fr,
                    double t, double dt, double got[3])
{
  unsigned char released[WBC_WAIT_ROWS] = {0};
  unsigned char short_[WBC_WAIT_ROWS] = {0};
  const int     rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  const double  held[5] = {y[k->y_prop], y[k->y_palms] + y[k->y_palms + 1], y[k->y_palms], y[k->y_palms + 1],
                           (y[k->y_load] + y[k->y_load + 1] + k->touch_n) / fr[k->f_weight]};
  const bool    under = over(k, y, fr) < 0.0;
  double        first;
  double        first_short;

  for (int r = 0; r < rows; r++)
  {
    const double contact = tab[(r * w->table) + w->contact];

    released[r] = (contact != 0.0) ? 1U : 0U;
    short_[r] = borne_short(k, w, contact, held, under) ? 1U : 0U;
  }
  const double shift = dt * (double)due_rows(w, tab, rows, short_, t, dt, &first_short);

  (void)due_rows(w, tab, rows, released, t, dt, &first);
  first = first - w->edge_s;
  shifted(w, tab, rows, shift, first);
  got[0] = shift;
  got[1] = first;
}

void wbc_wait_backs(const wbc_imp_t *k, const wbc_wait_t *w, double *tab, int n, const double *a, const double *out,
                    const double *y, const double *fr, double *st, double t, double dt, double state[2],
                    double got[10])
{
  double one[3] = {0.0, 0.0, 0.0};

  wbc_wait_held(k, w, tab, n, a, out, t, dt, state[0], one);
  got[0] = one[0];
  got[1] = one[1];
  state[0] = one[2];
  wbc_wait_risen(k, w, tab, n, y, fr, a, st, t, dt, state[1], one);
  got[2] = one[0];
  got[3] = one[1];
  state[1] = one[2];
  wbc_wait_landed(k, w, tab, n, y, st, t, dt, one);
  got[4] = one[0];
  got[5] = one[1];
  wbc_wait_sunk(k, w, tab, n, y, fr, t, dt, one);
  got[6] = one[0];
  got[7] = one[1];
  wbc_wait_borne(k, w, tab, n, y, fr, t, dt, one);
  got[8] = one[0];
  got[9] = one[1];
  wbc_wait_latched(k, w, tab, n, y, fr, a, st, t, dt);
}

void wbc_wait_played(const wbc_wait_t *w, double *tab, int n, double t, double dt, double got[3])
{
  const double first = t + w->edge_s;

  for (int r = 0; r < n; r++)
  {
    double *at = &tab[(r * w->table) + w->at];

    *at = *at + (dt * ((*at > first) ? 1.0 : 0.0));
  }
  got[0] = dt;
  got[1] = first;
}

void wbc_wait_latched(const wbc_imp_t *k, const wbc_wait_t *w, const double *tab, int n, const double *y,
                      const double *fr, const double *a, double *st, double t, double dt)
{
  unsigned char latches[WBC_WAIT_ROWS] = {0};
  const int     rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  const double  stance[2] = {a[k->a_stance], a[k->a_stance + 1]};
  double        z[WBC_IMP_N];
  double        zd[WBC_IMP_N];
  double        leg[2][3];
  double        len[2];
  double        lrate[2];
  double        turn[3][2];
  double        spun[3][2];
  double        first;

  for (int r = 0; r < rows; r++)
  {
    latches[r] = (tab[(r * w->table) + w->latch] > 0.5) ? 1U : 0U;
  }
  const double latch = (double)due_rows(w, tab, rows, latches, t, dt, &first);

  wbc_imp_reading(k, y, fr, stance, z, zd, leg, len, lrate, turn, spun);
  {
    const double free = 1.0 - a[k->a_borne];

    z[k->lateral] *= free;
    z[k->drive] *= free;
    z[k->lift] *= free;
    z[k->width] *= free;
    z[k->reach] *= free;
    z[k->elbows] *= free;
  }
  double *now = &st[w->st_now_z];
  double *from = &st[w->st_from_z];
  double *to = &st[w->st_to_z];

  for (int m = 0; m < k->n; m++)
  {
    now[m] = now[m] + (latch * (z[m] - now[m]));
    from[m] = from[m] + (latch * (z[m] - from[m]));
    to[m] = to[m] + (latch * (z[m] - to[m]));
    st[w->st_v0_z + m] = st[w->st_v0_z + m] * (1.0 - latch);
    st[w->st_v1_z + m] = st[w->st_v1_z + m] * (1.0 - latch);
  }
}

void wbc_wait_woken(const wbc_imp_t *k, const wbc_wait_t *w, const double *tab, int n, double *st, double t, double dt)
{
  const int        rows = (n < WBC_WAIT_ROWS) ? n : WBC_WAIT_ROWS;
  const int        modes = k->n;
  const wbc_view_t said = {&tab[w->said_phase], w->table, 1};
  const wbc_view_t vals = {&tab[w->vals_phase], w->table, 1};
  double           hit[WBC_WAIT_ROWS] = {0};
  double           w_row[WBC_WAIT_ROWS] = {0};
  double           said_ph[WBC_IMP_N] = {0};
  double           vals_ph[WBC_IMP_N] = {0};
  double           came = 0.0;
  const wbc_view_t h = {hit, 0, 1};

  for (int r = 0; r < rows; r++)
  {
    const double *row = &tab[r * w->table];
    double        most = row[w->vals_amp];

    for (int m = 1; m < modes; m++)
    {
      most = npmaximum(most, row[w->vals_amp + m]);
    }
    hit[r] = ((row[w->at] <= (t + w->edge_s)) && (row[w->at] > (t - dt) + w->edge_s)) ? 1.0 : 0.0;
    w_row[r] = ((row[w->vals_gain] * most) > w->wake_amp_gain) ? 1.0 : 0.0;
    came += hit[r];
  }
  const double wake = npmin(1.0, npmax(0.0, (w->wake_gain_hi - st[w->st_now_gain]) / w->wake_gain_band))
                      * npmin(1.0, wbc_dot(&w->blas, hit, 1, w_row, 1, rows));

  /* the angle let go to the one laid for it (machine.law.latent.THETA0), kept till a row comes */
  st[w->st_theta] = st[w->st_theta] * (1.0 - wake) + (wake * st[w->st_theta0]);
  st[w->st_theta0] *= 1.0 - npmin(1.0, came);
  wbc_matmul(&w->blas, h, said, said_ph, 0, 1, 1, rows, modes);
  wbc_matmul(&w->blas, h, vals, vals_ph, 0, 1, 1, rows, modes);
  for (int m = 0; m < modes; m++)
  {
    double *ph = &st[w->st_now_phase + m];

    *ph += (wake * npminimum(said_ph[m], 1.0)) * (vals_ph[m] - *ph);
  }
}
