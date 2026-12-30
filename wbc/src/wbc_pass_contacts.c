/** wbc_pass_contacts.c - contact pairing, contact bins, tapped rows, and sensing output (wbc_pass.h).
    Portable C11. */
#include "wbc_pass.h"
#include "wbc_np.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/** Read one int field at byte offset `off` from a MuJoCo contact row. */
static int rd_int(const char *row, int off)
{
  int v = 0;

  (void)memcpy((char *)&v, &row[off], sizeof(v));
  return v;
}

/** Read `count` ints at byte offset `off` from a MuJoCo contact row. */
static void rd_ints(const char *row, int off, int *dst, size_t count)
{
  (void)memcpy((char *)dst, &row[off], count * sizeof(int));
}

/** Read `count` doubles at byte offset `off` from a MuJoCo contact row. */
static void rd_doubles(const char *row, int off, double *dst, size_t count)
{
  (void)memcpy((char *)dst, &row[off], count * sizeof(double));
}

/** Write `count` doubles from a MuJoCo contact row byte pointer `src` into `dst`. */
static void wr_doubles(double *dst, const char *src, size_t count)
{
  (void)memcpy((char *)dst, src, count * sizeof(double));
}

int wbc_pass_paired(const unsigned char *geom, const unsigned char *pos, ptrdiff_t stride, int ncon,
                    const unsigned char *a, const unsigned char *b, double below)
{
  int paired = 0;

  for (int i = 0; i < ncon; i++)
  {
    const size_t off = (size_t)i * (size_t)stride;
    int          g[2];
    double       p[3];
    unsigned int hit;

    (void)memcpy((unsigned char *)g, &geom[off], sizeof(g));
    (void)memcpy((unsigned char *)p, &pos[off], sizeof(p));
    hit = (((unsigned int)a[g[0]] & (unsigned int)b[g[1]])
           | ((unsigned int)a[g[1]] & (unsigned int)b[g[0]]))
          & ((p[1] < below) ? 1U : 0U);
    if (hit != 0U)
    {
      paired |= 1;
    }
  }
  return paired;
}

/** Clear all per-step contact accumulator bins before accumulating contacts. */
static void contacts_zero(wbc_contacts_t *c)
{
  const int        ns3 = 3 * c->nskin;
  const int        ns = c->nskin;
  const int        ni3 = 3 * c->ninsoles;
  const int        ni = c->ninsoles;
  const int        nf2 = 2 * c->nfeet;
  double *restrict touch = c->touch;
  double *restrict felt_at = c->felt_at;
  double *restrict felt_nrm = c->felt_nrm;
  double *restrict felt_n = c->felt_n;
  double *restrict felt_give = c->felt_give;
  double *restrict at = c->at;
  double *restrict pressed = c->pressed;
  double *restrict cells = c->cells;

  c->loads[0] = 0.0;
  c->loads[1] = 0.0;
  for (int k = 0; k < ns3; k++)
  {
    touch[k] = 0.0;
    felt_at[k] = 0.0;
    felt_nrm[k] = 0.0;
  }
  for (int k = 0; k < ns; k++)
  {
    felt_n[k] = 0.0;
    felt_give[k] = 0.0;
  }
  for (int k = 0; k < ni3; k++)
  {
    at[k] = 0.0;
  }
  for (int k = 0; k < ni; k++)
  {
    pressed[k] = 0.0;
  }
  for (int k = 0; k < nf2; k++)
  {
    cells[k] = 0.0;
  }
}

/** Accumulate normal load, center of pressure moment, and foot cells for one insole contact. */
static void contacts_insole(wbc_contacts_t *c, int mine, const double *r, const double *rel, double f0)
{
  const int k = c->insole[mine];
  const int f_id = c->foot[mine];

  if (k >= 0)
  {
    c->pressed[k] += f0;
    for (int j = 0; j < 3; j++)
    {
      c->at[(3 * k) + j] += (((f0 * r[j]) * rel[0]) + ((f0 * r[3 + j]) * rel[1])) + ((f0 * r[6 + j]) * rel[2]);
    }
  }
  if ((k >= 0) && (f_id >= 0))
  {
    const double along = ((r[2] * rel[0]) + (r[5] * rel[1])) + (r[8] * rel[2]);
    const int    cell = (2 * f_id) + ((along >= c->middle_m) ? 1 : 0);

    c->cells[cell] += f0;
  }
}

/** Accumulate wrench, contact location, normal direction, and support give for one skin segment. */
static void contacts_skin(wbc_contacts_t *c, int mine, const double *r, const double *rel, const double *frame,
                          const double *force, double sign, int adr, const double *efc_R)
{
  const int k = c->skin[mine];

  if (k >= 0)
  {
    const double af0 = fabs(force[0]);
    double       push[3];

    for (int j = 0; j < 3; j++)
    {
      push[j] = (((frame[j] * force[0]) + (frame[3 + j] * force[1])) + (frame[6 + j] * force[2])) * sign;
    }
    for (int j = 0; j < 3; j++)
    {
      const double nrm_local = (((r[j] * frame[0]) + (r[3 + j] * frame[1])) + (r[6 + j] * frame[2])) * sign;

      c->touch[(3 * k) + j] += ((r[j] * push[0]) + (r[3 + j] * push[1])) + (r[6 + j] * push[2]);
      c->felt_at[(3 * k) + j] += (((af0 * r[j]) * rel[0]) + ((af0 * r[3 + j]) * rel[1])) + ((af0 * r[6 + j]) * rel[2]);
      c->felt_nrm[(3 * k) + j] += af0 * nrm_local;
    }
    c->felt_n[k] += af0;
    c->felt_give[k] += af0 * ((adr >= 0) ? efc_R[adr] : 0.0);
  }
}

void wbc_pass_contacts(wbc_contacts_t *c, int ncon, const char *pos, const double *efc_force, const double *efc_R)
{
  contacts_zero(c);
  for (int i = 0; i < ncon; i++)
  {
    const char *row = &pos[(size_t)i * (size_t)c->stride];
    int         geom[2];
    int         dim;
    int         adr;
    int         b0;
    int         b1;
    int         h0;
    int         h1;

    rd_ints(row, c->off_geom, geom, 2U);
    dim = rd_int(row, c->off_dim);
    adr = rd_int(row, c->off_efc);
    b0 = c->gb[geom[0]];
    b1 = c->gb[geom[1]];
    h0 = c->robot_own[b0];
    h1 = c->robot_own[b1];
    if (h0 == h1)
    {
      continue; /* the robot on itself, or two things: none of its own */
    }
    const int     mine = (h0 != 0) ? b0 : b1;
    const double  sign = (h0 != 0) ? -1.0 : 1.0;
    const double *r = &c->xmat[9 * mine];
    const double *xp = &c->xpos[3 * mine];
    double        cpos[3];
    double        frame[9];
    double        force[3];
    double        rel[3];

    rd_doubles(row, 0, cpos, 3U);
    rd_doubles(row, c->off_frame, frame, 9U);
    for (int k = 0; k < 3; k++)
    {
      force[k] = ((adr >= 0) && (dim > k)) ? efc_force[adr + k] : 0.0;
      rel[k] = cpos[k] - xp[k];
    }
    if (c->sole_side[mine] >= 0)
    {
      c->loads[c->sole_side[mine]] += force[0];
    }
    contacts_insole(c, mine, r, rel, force[0]);
    contacts_skin(c, mine, r, rel, frame, force, sign, adr, efc_R);
  }
}

int wbc_pass_tapped(const wbc_contacts_t *c, int ncon, const char *pos, const double *efc_force,
                    const double *efc_vel, const int *at, int width, int cap, double *out)
{
  int n = 0;

  for (int i = 0; i < ncon; i++)
  {
    const char *row = &pos[(size_t)i * (size_t)c->stride];
    int         geom[2];
    int         dim;
    int         adr;
    int         h0;
    int         h1;

    rd_ints(row, c->off_geom, geom, 2U);
    dim = rd_int(row, c->off_dim);
    adr = rd_int(row, c->off_efc);
    h0 = c->robot_own[c->gb[geom[0]]];
    h1 = c->robot_own[c->gb[geom[1]]];
    if ((h0 == h1) || (adr < 0))
    {
      continue; /* none of the robot's own, or none the solver holds */
    }
    if (n < cap)
    {
      /* a row's place formed only within `out`: past its last row a pointer is undefined, even unread */
      double *x = &out[(size_t)n * (size_t)width];
      double  fric = 0.0;

      x[at[0]] = (h0 != 0) ? 1.0 : 0.0;
      wr_doubles(&x[at[1]], row, 3U);
      wr_doubles(&x[at[2]], &row[c->off_frame], 9U);
      for (int k = 0; k < 3; k++)
      {
        x[at[3] + k] = (dim > k) ? efc_force[adr + k] : 0.0;
      }
      rd_doubles(row, c->off_friction, &fric, 1U);
      x[at[4]] = fric;
      for (int k = 0; k < 2; k++)
      {
        x[at[5] + k] = (dim > (k + 1)) ? efc_vel[(adr + 1) + k] : 0.0;
      }
    }
    n++;
  }
  return n;
}

void wbc_pass_sensed(const wbc_contacts_t *c, double *y, int load_at, int touch_at, int press_at, int cop_at,
                     int cells_at, int at_at, int give_at, int nrm_at)
{
  const int              ns = c->nskin;
  const int              ni = c->ninsoles;
  const int              nf2 = 2 * c->nfeet;
  const double *restrict touch = c->touch;
  const double *restrict felt_at = c->felt_at;
  const double *restrict felt_nrm = c->felt_nrm;
  const double *restrict felt_n = c->felt_n;
  const double *restrict felt_give = c->felt_give;
  const double *restrict at = c->at;
  const double *restrict pressed = c->pressed;
  const double *restrict cells = c->cells;
  double *restrict       y_touch = &y[touch_at];
  double *restrict       y_at = &y[at_at];
  double *restrict       y_nrm = &y[nrm_at];
  double *restrict       y_give = &y[give_at];
  double *restrict       y_press = &y[press_at];
  double *restrict       y_cop = &y[cop_at];
  double *restrict       y_cells = &y[cells_at];

  y[load_at] = c->loads[0];
  y[load_at + 1] = c->loads[1];
  for (int k = 0; k < ns; k++)
  {
    const double den = npmax(felt_n[k], 1e-9);

    for (int j = 0; j < 3; j++)
    {
      y_touch[(3 * k) + j] = touch[(3 * k) + j];
      y_at[(3 * k) + j] = felt_at[(3 * k) + j] / den;
      y_nrm[(3 * k) + j] = felt_nrm[(3 * k) + j] / den;
    }
    y_give[k] = felt_give[k] / den;
  }
  for (int k = 0; k < ni; k++)
  {
    const double pr = pressed[k];
    const double den = npmax(pr, 1e-9);

    y_press[k] = pr;
    for (int j = 0; j < 3; j++)
    {
      y_cop[(3 * k) + j] = at[(3 * k) + j] / den;
    }
  }
  for (int k = 0; k < nf2; k++)
  {
    y_cells[k] = cells[k];
  }
}
