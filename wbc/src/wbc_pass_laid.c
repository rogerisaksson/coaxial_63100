/** wbc_pass_laid.c - the layouts a pass of the robot's world reads (wbc_pass.h) held once as Python lays them - the
    contacts' maps, the drives' and the tick's indices, a tapped row's fields -, never a pass. Portable C11. */
#include "wbc_pass.h"

#include <stddef.h>

/* 1 where `v` lies outside [lo, hi). */
static int outside(int v, int lo, int hi)
{
  return (v < lo) || (v >= hi);
}

/* 1 + the first of `n` fields `bad` names, 0 none. */
static int first(const int *bad, int n)
{
  for (int k = 0; k < n; k++)
  {
    if (bad[k] != 0)
    {
      return k + 1;
    }
  }
  return 0;
}

int wbc_pass_contacts_laid(const wbc_contacts_t *c)
{
  int bad[4] = {0, 0, 0, 0};

  /* the maps' none is any number under 0 (`>= 0` where they are read): their tops alone can read past a bin */
  for (int b = 0; b < c->nbody; b++)
  {
    bad[0] |= c->sole_side[b] >= 2;
    bad[1] |= c->insole[b] >= c->ninsoles;
    bad[2] |= c->foot[b] >= c->nfeet;
    bad[3] |= c->skin[b] >= c->nskin;
  }
  return first(bad, 4);
}

int wbc_pass_drives_laid(const wbc_drives_t *p, int nq, int nv, int ny)
{
  int bad[6] = {0, 0, 0, 0, 0, 0};

  for (int k = 0; k < 2; k++)
  {
    bad[0] |= outside(p->knee[k], 0, p->n);
    bad[1] |= outside(p->cervical[k], -1, p->n);
  }
  for (int i = 0; i < p->n; i++)
  {
    bad[2] |= outside(p->joints[i], 0, nq);
    bad[3] |= outside(p->act[i], 0, nv);
  }
  bad[4] = outside(p->q_at, 0, ny - nq + 1) | outside(p->qd_at, 0, ny - nq + 1) | outside(p->qm_at, 0, ny - nq + 1);
  bad[5] = (p->bus == NULL) || outside(p->n, 0, p->bus->n + 1);
  return first(bad, 6);
}

int wbc_pass_tick_laid(const wbc_tick_t *t, int nst, int nout, int na)
{
  const wbc_surety_t *f = t->field;
  const int bad[3] = {outside(f->k_to, 0, nst) | outside(f->k_from, 0, nst), outside(f->held_out, 0, nout),
                      outside(t->imp->a_stance, 0, na - 1) | outside(t->imp->a_strides, 0, na)};

  return first(bad, 3);
}

int wbc_pass_tapped_laid(const int *at, int width)
{
  /* each field's doubles: whether its own is the first geom, its place, frame, force, friction and two slips */
  static const int span[6] = {1, 3, 9, 3, 1, 2};
  int              bad[6];

  for (int k = 0; k < 6; k++)
  {
    bad[k] = outside(at[k], 0, width - span[k] + 1);
  }
  return first(bad, 6);
}
