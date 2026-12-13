/** wbc_gmo_laid.c - the robot's momentum observer's layout held (wbc_gmo.h): its struct's lines as compiled, the
    indices Python lays in it (machine.senses.momentum) once as laid, never a pass. Portable C11. */
#include "wbc_gmo.h"

#include <stddef.h>

/* The robot's observer's hot block first and on whole 64-byte lines, each of its rows too
 * (wbc_gmo.h). */
_Static_assert(offsetof(wbc_gmo_t, a) == 0U, "the split's matrices first");
_Static_assert(((WBC_GMO_LD * (int)sizeof(double)) % 64) == 0, "a row of them whole 64-byte lines");
_Static_assert(((offsetof(wbc_gmo_t, h) % 64U) == 0U) && ((offsetof(wbc_gmo_t, k) % 64U) == 0U), "h and k on lines");
_Static_assert(((offsetof(wbc_gmo_t, ag) % 64U) == 0U) && ((offsetof(wbc_gmo_t, w) % 64U) == 0U), "ag and w on lines");

/* The struct's alignment told by where it lies after a char: no keyword C11 adds for it. */
struct gmo_aligned
{
  char      lead;
  wbc_gmo_t gmo;
};
_Static_assert(offsetof(struct gmo_aligned, gmo) == 64U, "the struct on a line");

/* 1 where `v` lies outside [lo, hi). */
static int outside(int v, int lo, int hi)
{
  return (v < lo) || (v >= hi);
}

/* 1 + the first of `n` fields `bad` names, 0 none. */
static int first(const int *bad, int n)
{
  int k = 0;

  while ((k < n) && (bad[k] == 0))
  {
    k++;
  }
  return (k < n) ? (k + 1) : 0;
}

int wbc_gmo_laid(const wbc_gmo_t *o)
{
  int bad[WBC_GMO_LAID] = {0};

  for (int i = 0; i < WBC_DRIVEN; i++)
  {
    bad[0] |= outside(o->driven_at[i], 0, WBC_N);
    bad[1] |= outside(o->driven_joint[i], 0, WBC_N - 6);
  }
  for (int p = 0; p < WBC_GMO_POINTS; p++)
  {
    bad[2] |= outside(o->link[p], 0, WBC_LINKS);
    bad[3] |= outside(o->edges[p], 0, WBC_GMO_EDGES + 1);
    bad[4] |= (o->col[p] < 0) || ((o->col[p] + o->edges[p]) > o->pushes);
  }
  bad[5] = outside(o->pushes, 0, WBC_GMO_PUSHES + 1);
  for (int s = 0; s < WBC_GMO_SHARES; s++)
  {
    bad[6] |= outside(o->share_point[s], 0, WBC_GMO_POINTS);
    bad[7] |= outside(o->share_manifold[s], 0, WBC_GMO_MANIFOLDS);
    bad[8] |= outside(o->share_link[s], 0, WBC_LINKS);
  }
  bad[9] = outside(o->capsules, 0, WBC_GMO_CAPSULES + 1);
  for (int c = 0; (c < o->capsules) && (c < WBC_GMO_CAPSULES); c++)
  {
    bad[10] |= outside(o->capsule_link[c], 0, WBC_LINKS);
  }
  bad[11] = outside(o->pairs, 0, WBC_GMO_PAIRS + 1);
  for (int k = 0; (k < o->pairs) && (k < WBC_GMO_PAIRS); k++)
  {
    bad[12] |= outside(o->pair[k][0], 0, o->capsules) | outside(o->pair[k][1], 0, o->capsules);
  }
  return first(bad, WBC_GMO_LAID);
}
