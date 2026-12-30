/** wbc_world_stuck.c - MuJoCo contact stiction, contact gather, asleep holds, and batched posing. */
#include "wbc_world.h"
#include "wbc_np.h"
#include "se3.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include <mujoco/mujoco.h>

/* whether MuJoCo's constraints hold contact `c`'s friction rows, an elliptic cone's between two geoms */
static int gripped(const mjData *d, const mjContact *c)
{
  return ((c->efc_address >= 0) && (c->dim >= 3) && (c->geom[0] >= 0) && (c->geom[1] >= 0)
          && (d->efc_type[c->efc_address] == (int)mjCNSTR_CONTACT_ELLIPTIC))
             ? 1
             : 0;
}

/* friction row `e`'s spring on its slip: the stiffest its own damper holds without ringing ((B / 2)^2), at its
   impedance - as MuJoCo lays a row's reference on its violation (K I) */
static double sprung(const mjData *d, int e)
{
  const double half = 0.5 * d->efc_KBIP[(4 * e) + 1];

  return (half * half) * d->efc_KBIP[(4 * e) + 2];
}

/** Find nearest prior-step contact matching `c`'s geom pair, recovering its prior load and slip. */
static double stuck_prior(const mjContact *c, const wbc_stuck_t *k, int *from_io, double was[6])
{
  double least = INFINITY;
  double bore = 0.0;   /* the nearest's normal force the last step: a contact new to the step lands unstrained */
  int    j = *from_io;
  int    seen = 0;

  /* the last step's contacts of its two geoms, sought on from where the contact before found its own: they lie
     together, in MuJoCo's order; the nearest's slip its own */
  while ((seen < k->n) && ((k->pair[2 * j] != c->geom[0]) || (k->pair[(2 * j) + 1] != c->geom[1])))
  {
    j = ((j + 1) < k->n) ? (j + 1) : 0;
    seen++;
  }
  *from_io = (seen < k->n) ? j : *from_io;
  while ((seen < k->n) && (j < k->n) && (k->pair[2 * j] == c->geom[0]) && (k->pair[(2 * j) + 1] == c->geom[1]))
  {
    const double x = c->pos[0] - k->at[3 * j];
    const double y = c->pos[1] - k->at[(3 * j) + 1];
    const double z = c->pos[2] - k->at[(3 * j) + 2];
    const double far = ((x * x) + (y * y)) + (z * z);

    if (far < least)
    {
      least = far;
      bore = k->borne[j];
      for (int v = 0; v < 6; v++)
      {
        was[v] = k->slip[(6 * j) + v];
      }
    }
    j++;
  }
  return bore;
}

/** Apply velocity-dependent sliding friction and radial-return spring pull to contact `c`. */
static void stuck_contact(mjData *d, mjContact *c, const wbc_stuck_t *k, double *row, const double was[6], double bore)
{
  /* which of a contact's two slips each of its friction rows reads - along its plane (0) or about (3) - and on which
     of its frame's rows: its two tangents, its normal, its two tangents */
  static const int slip_of[5] = {0, 0, 3, 3, 3};
  static const int slip_on[5] = {3, 6, 0, 3, 6};
  /* the friction its geoms state at rest, falling to its sliding share - the share of the geom whose friction
     MuJoCo took - by its slip's speed along its plane, the SE(3) core's law (se3_rubs): its cone's every row
     and its regularized cone's by it, their R as laid (a row's R times its friction squared the same for all) */
  const int        g = (k->grip[3 * c->geom[1]] == c->friction[0]) ? c->geom[1] : c->geom[0];
  const int        a = c->efc_address;
  const double     u2 = (d->efc_vel[a + 1] * d->efc_vel[a + 1]) + (d->efc_vel[a + 2] * d->efc_vel[a + 2]);
  const double     share = se3_rubs(1.0, k->share[g], k->fade, u2);
  double           pulls = 0.0;
  double           kept;
  double           sp[5];

  for (int v = 0; v < 5; v++)
  {
    c->friction[v] = c->friction[v] * share;
  }
  c->mu = c->mu * share;
  for (int r = 0; r < (c->dim - 1); r++)
  {
    const double *s = &was[slip_of[r]];
    const double *t = &c->frame[slip_on[r]];
    const int     e = (a + 1) + r;
    const double  sr = sprung(d, e);
    double        pull;

    sp[r] = sr;
    row[r] = (((s[0] * t[0]) + (s[1] * t[1])) + (s[2] * t[2])) + (d->efc_vel[e] * k->step_s);
    pull = (sr * row[r]) / (d->efc_R[e] * c->friction[r]);
    pulls = pulls + (pull * pull);
  }
  /* the strain its rows pull on kept to the reach its load bore the last step: the SE(3) core's radial return
     before the pull (se3_kept), as its friction pass takes it - a row's reference past its cone pressed the
     contact's normal and a block sliding a slope flew 354 of its 1000 steps */
  kept = se3_kept(npmax(bore, 0.0), 0.0, pulls, 1.0, 0.0, 0.0, 1.0);
  for (int r = 0; r < (c->dim - 1); r++)
  {
    const int e = (a + 1) + r;

    d->efc_aref[e] -= sp[r] * (kept * row[r]);
  }
}

void wbc_world_stuck(mjData *d, wbc_stuck_t *k)
{
  const int n = (d->ncon < k->cap) ? d->ncon : k->cap;
  int       from = 0;

  for (int i = 0; i < n; i++)
  {
    mjContact *c = &d->contact[i];
    double    *row = &k->row[5 * i];
    double     was[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double bore = stuck_prior(c, k, &from, was);

    for (int r = 0; r < 5; r++)
    {
      row[r] = 0.0;
    }
    if (gripped(d, c) != 0)
    {
      stuck_contact(d, c, k, row, was, bore);
    }
  }
}

void wbc_world_slipped(const mjData *d, wbc_stuck_t *k)
{
  const mjContact *con = d->contact;
  const int        n = (d->ncon < k->cap) ? d->ncon : k->cap;

  for (int i = 0; i < n; i++)
  {
    const mjContact *c = &con[i];
    const double    *f = c->frame;
    const double    *row = &k->row[5 * i];
    double          *slip = &k->slip[6 * i];
    double           held = 1.0;

    k->borne[i] = 0.0;
    if (gripped(d, c) != 0)
    {
      const int a = c->efc_address;
      double    pulls = 0.0;

      k->borne[i] = d->efc_force[a];
      /* its rows' pulls over their friction's, against its normal force: the SE(3) core's radial return
         (se3_kept), the friction at its speed already in the cone they were solved on */
      for (int r = 0; r < (c->dim - 1); r++)
      {
        const int    e = (a + 1) + r;
        const double pull = (sprung(d, e) * row[r]) / (d->efc_R[e] * c->friction[r]);

        pulls = pulls + (pull * pull);
      }
      held = se3_kept(npmax(d->efc_force[a], 0.0), 0.0, pulls, 1.0, 0.0, 0.0, 1.0);
    }
    for (int x = 0; x < 3; x++)
    {
      slip[x] = held * ((row[0] * f[3 + x]) + (row[1] * f[6 + x]));
      slip[3 + x] = held * (((row[2] * f[x]) + (row[3] * f[3 + x])) + (row[4] * f[6 + x]));
      k->at[(3 * i) + x] = c->pos[x];
    }
    k->pair[2 * i] = c->geom[0];
    k->pair[(2 * i) + 1] = c->geom[1];
    k->held[i] = held;
  }
  k->n = n;
}

int wbc_world_paired(const wbc_steps_t *s, const unsigned char *a, const unsigned char *b, double below)
{ /* measured(FN_AOS): MuJoCo's own contact rows, read where the engine lays them */
  const mjData    *d = s->d;
  const mjContact *con = d->contact;
  const int        n = d->ncon;
  int              found = 0;

  for (int i = 0; i < n; i++)
  {
    const int g0 = con[i].geom[0];
    const int g1 = con[i].geom[1];

    if ((g0 >= 0) && (g1 >= 0) && (((a[g0] & b[g1]) | (a[g1] & b[g0])) != 0U) && (con[i].pos[1] < below))
    {
      found = 1;
      break;
    }
  }
  return found;
}

/** Where MuJoCo's contact holds what the robot's reads, off its place, once: wbc_pass_contacts knows no mjContact. */
static void contact_offsets(wbc_contacts_t *c)
{
  const int pos_off = (int)offsetof(mjContact, pos);

  if (c->stride == 0)
  {
    c->stride = (int)sizeof(mjContact);
    c->off_geom = (int)offsetof(mjContact, geom) - pos_off;
    c->off_frame = (int)offsetof(mjContact, frame) - pos_off;
    c->off_dim = (int)offsetof(mjContact, dim) - pos_off;
    c->off_efc = (int)offsetof(mjContact, efc_address) - pos_off;
    c->off_friction = (int)offsetof(mjContact, friction) - pos_off;
  }
}

int wbc_world_contacted(const mjData *d, wbc_contacts_t *c)
{
  const mjContact *con = d->contact;
  const double    *applied = d->xfrc_applied;
  int              shoved = 0;

  if (d->ncon > 0)
  {
    const char *pos = (const char *)con[0].pos;

    contact_offsets(c);
    wbc_pass_contacts(c, d->ncon, pos, d->efc_force, d->efc_R);
  }
  else
  {
    wbc_pass_contacts(c, 0, NULL, NULL, NULL);
  }
  for (int i = 0; i < (6 * c->nbody); i++)
  {
    shoved = (applied[i] != 0.0) ? 1 : shoved;
  }
  return shoved;
}

int wbc_world_held(mjData *d, const wbc_held_t *h)
{ /* measured(FN_AOS): MuJoCo's own contact rows, read where the engine lays them */
  const mjContact *con = d->contact;
  int              woke = 0;

  for (int k = 0; k < h->nthing; k++)
  {
    h->woken[k] = 0U;
  }
  for (int i = 0; i < d->ncon; i++)
  {
    const int  g0 = con[i].geom[0];
    const int  g1 = con[i].geom[1];
    const bool there = (g0 >= 0) && (g1 >= 0);     /* a geom of the model's on both sides */
    const int  k0 = there ? h->by_geom[g0] : -1;
    const int  k1 = there ? h->by_geom[g1] : -1;

    if ((k0 >= 0) && (k1 < 0) && (h->live[g1] != 0U))
    {
      h->woken[k0] = 1U;
    }
    if ((k1 >= 0) && (k0 < 0) && (h->live[g0] != 0U))
    {
      h->woken[k1] = 1U;
    }
  }
  for (int i = 0; i < h->nvel; i++)
  {
    if (fabs(d->qvel[h->vel[i]]) > h->low)
    {
      h->woken[h->of[i / 3]] = 1U;
    }
  }
  for (int k = 0; k < h->nthing; k++)
  {
    woke += (int)h->woken[k];
  }
  if (woke == 0)
  {
    for (int i = 0; i < h->nat; i++)
    {
      d->qpos[h->at[i]] = h->lie[i];
    }
    for (int i = 0; i < h->nstill; i++)
    {
      d->qvel[h->still[i]] = 0.0;
    }
  }
  return woke;
}

/** Gather body and joint kinematics frames for pose batch index `k`. */
static void posed_gather(const struct mjModel_ *m, const struct mjData_ *d, int k, int nb, const int *bodies, int nj,
                         const int *jnt, double *xpos, double *xmat, double *axis, double *anchor)
{
  for (int b = 0; b < nb; b++)
  {
    if ((bodies[b] >= 0) && (bodies[b] < m->nbody))
    {
      const size_t  bid = (size_t)bodies[b];
      const size_t  off = ((size_t)k * (size_t)nb) + (size_t)b;
      const double *src_p = &d->xpos[3U * bid];
      const double *src_m = &d->xmat[9U * bid];
      double       *dst_p = &xpos[3U * off];
      double       *dst_m = &xmat[9U * off];

      dst_p[0] = src_p[0];
      dst_p[1] = src_p[1];
      dst_p[2] = src_p[2];
      (void)memcpy(dst_m, src_m, 9U * sizeof(double));
    }
  }
  for (int j = 0; j < nj; j++)
  {
    if ((jnt[j] >= 0) && (jnt[j] < m->njnt))
    {
      const size_t  jid = (size_t)jnt[j];
      const size_t  off = ((size_t)k * (size_t)nj) + (size_t)j;
      const double *src_ax = &d->xaxis[3U * jid];
      const double *src_an = &d->xanchor[3U * jid];
      double       *dst_ax = &axis[3U * off];
      double       *dst_an = &anchor[3U * off];

      dst_ax[0] = src_ax[0];
      dst_ax[1] = src_ax[1];
      dst_ax[2] = src_ax[2];
      dst_an[0] = src_an[0];
      dst_an[1] = src_an[1];
      dst_an[2] = src_an[2];
    }
  }
}

void wbc_world_posed(wbc_kinematics_t kin, const struct mjModel_ *m, struct mjData_ *d, int n, int nq,
                     const double *qpos, int nb, const int *bodies, int nj, const int *jnt,
                     double *xpos, double *xmat, double *axis, double *anchor)
{
  if ((n > 0) && (nq > 0) && (nq <= m->nq))
  {
    const size_t qbytes = (size_t)nq * sizeof(double);

    for (int k = 0; k < n; k++)
    {
      (void)memcpy(d->qpos, &qpos[(size_t)k * (size_t)nq], qbytes);
      kin(m, d);
      posed_gather(m, d, k, nb, bodies, nj, jnt, xpos, xmat, axis, anchor);
    }
  }
}
