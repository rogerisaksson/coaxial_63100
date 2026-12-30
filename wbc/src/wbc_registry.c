/** wbc_registry.c - the robot's map's look (wbc_registry.h): machine.eyes.registry's passed and seen past its things'
    classes over its slots' fields, numpy's arithmetic operation for operation (wbc_np.h), the robot's own for each
    product (wbc_fixed.h). Portable C11, the host's alone. */
#include "wbc_registry.h"
#include "wbc_np.h"

#include <stdbool.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/** registry._eye: the robot's eye's place `eye` and its head's rotation `turn` of its head at `pos` turned by
 * `quat`. */
static void eye_of(const wbc_registry_t *r, const double *pos, const double *quat, double eye[3], double turn[9])
{
  const double     w = quat[0];
  const double     x = quat[1];
  const double     y = quat[2];
  const double     z = quat[3];
  const wbc_view_t vt = {turn, 3, 1};
  const wbc_view_t ve = {r->eyes, 1, 1};
  double           o[3];

  turn[0] = 1.0 - (2.0 * ((y * y) + (z * z)));
  turn[1] = 2.0 * ((x * y) - (w * z));
  turn[2] = 2.0 * ((x * z) + (w * y));
  turn[3] = 2.0 * ((x * y) + (w * z));
  turn[4] = 1.0 - (2.0 * ((x * x) + (z * z)));
  turn[5] = 2.0 * ((y * z) - (w * x));
  turn[6] = 2.0 * ((x * z) - (w * y));
  turn[7] = 2.0 * ((y * z) + (w * x));
  turn[8] = 1.0 - (2.0 * ((x * x) + (y * y)));
  wbc_matmul(r->blas, vt, ve, o, 1, 1, 3, 3, 1);
  for (int i = 0; i < 3; i++)
  {
    eye[i] = pos[i] + o[i];
  }
}

/** Populate the 10 world-frame probe points (8 corners, centre, nearest to `eye`) per box in `r->points`. */
static void seen_points(wbc_registry_t *r, int n, const double *c, const double *h, const double *R,
                        const double eye[3])
{
  for (int a = 0; a < n; a++)
  {
    const double *ca = &c[3 * a];
    const double *ha = &h[3 * a];
    const double *Ra = &R[9 * a];
    double      (*pa)[3] = &r->points[10 * a];
    double        e[3];
    double        local[3];

    for (int k = 0; k < 8; k++)
    {
      double x[3];

      for (int j = 0; j < 3; j++)
      {
        x[j] = r->corners[k][j] * ha[j];
      }
      for (int i = 0; i < 3; i++)
      {
        pa[k][i] = ca[i] + npsumof(&Ra[3 * i], 1, x, 1, 3, r->lanes[0]);
      }
    }
    for (int j = 0; j < 3; j++)
    {
      pa[8][j] = ca[j];
      e[j] = eye[j] - ca[j];
    }
    for (int i = 0; i < 3; i++)
    {
      local[i] = npclip(npsumof(&Ra[i], 3, e, 1, 3, r->lanes[1]), -ha[i], ha[i]);
    }
    for (int i = 0; i < 3; i++)
    {
      pa[9][i] = ca[i] + npsumof(&Ra[3 * i], 1, local, 1, 3, r->lanes[2]);
    }
  }
}

/** registry.seen_of: whether each of `n` boxes (c, h (n, 3), R (n, 3, 3)) shows in the robot's eyes' frustum - any of
    its corners, its centre or its point nearest the robot's `eye` (`nearest`), its head turned `turn`
    (`shown`) -, into `got`. */
static void seen_of(wbc_registry_t *r, int n, const double *c, const double *h, const double *R, const double eye[3],
                    const double turn[9], int *got)
{
  const int        m = 10 * n;
  const wbc_view_t vp = {r->points[0], 3, 1};
  const wbc_view_t vt = {turn, 3, 1};
  const wbc_view_t vv = {r->v[0], 3, 1};
  const wbc_view_t va = {r->axis, 1, 1};
  const wbc_view_t vu = {r->up, 1, 1};

  seen_points(r, n, c, h, R, eye);
  for (int p = 0; p < m; p++)
  {
    for (int j = 0; j < 3; j++)
    {
      r->points[p][j] = r->points[p][j] - eye[j];
    }
  }
  wbc_matmul(r->blas, vp, vt, r->v[0], 3, 1, m, 3, 3);
  wbc_matmul(r->blas, vv, va, r->depth, 1, 1, m, 3, 1);
  wbc_matmul(r->blas, vv, vu, r->upv, 1, 1, m, 3, 1);
  for (int a = 0; a < n; a++)
  {
    unsigned int any = 0U;

    for (int k = 10 * a; k < ((10 * a) + 10); k++)
    {
      const double       d = r->depth[k];
      const unsigned int ok0 = (d >= r->near_m) ? 1U : 0U;
      const unsigned int ok1 = (d <= r->far_m) ? 1U : 0U;
      const unsigned int ok2 = (fabs(r->upv[k]) <= (d * r->tan_up)) ? 1U : 0U;
      const unsigned int ok3 = (fabs(r->v[k][0]) <= (d * r->tan_across)) ? 1U : 0U;

      any |= ((ok0 & ok1) & ok2) & ok3;
    }
    got[a] = (any != 0U) ? 1 : 0;
  }
}

/** The slots `at` (n) of the registry's boxes into its gathered scratch (`gc`, `gh`, `gR`), numpy's fancy index. */
static void gathered(wbc_registry_t *r, const int64_t *at, int n)
{
  for (int k = 0; k < n; k++)
  {
    (void)memcpy(r->gc[k], &r->centre[3 * at[k]], sizeof(r->gc[k]));
    (void)memcpy(r->gh[k], &r->half[3 * at[k]], sizeof(r->gh[k]));
    (void)memcpy(r->gR[k], &r->R[9 * at[k]], sizeof(r->gR[k]));
  }
}

/** registry._w2 of a thing (c, h) to a slot (at, halves) over its variance `scale`. */
static double w2(const double c[3], const double h[3], const double at[3], const double halves[3], double scale)
{
  double d[3];
  double e[3];

  for (int i = 0; i < 3; i++)
  {
    const double dx = at[i] - c[i];
    const double dh = halves[i] - h[i];

    d[i] = dx * dx;
    e[i] = dh * dh;
  }
  return (((d[0] + d[1]) + d[2]) + ((e[0] + e[1]) + e[2])) / scale;
}

/** numpy's argmin of `n` doubles: the first least, or the first nan. */
static int argmin(const double *a, int n)
{
  int at = 0;
  int nan_at = -1;

  for (int j = 0; (j < n) && (nan_at < 0); j++)
  {
    if (isnan(a[j]) != 0)
    {
      nan_at = j;
    }
    else if (a[j] < a[at])
    {
      at = j;
    }
    else
    {
      /* keep current minimum */
    }
  }
  return (nan_at >= 0) ? nan_at : at;
}

/** Thing `k` into live slot `j` (slot `i`): its drift, whether it moves, its velocity, the filter's gain and the
    slot's box, variance and salience - `_matched`'s arithmetic, or the loop's (`one`: its move @ move numpy's dot,
    Python's max). */
static void took(wbc_registry_t *r, int k, int j, int64_t i, double t, int one)
{
  const double since = t - r->seen_at[i];
  const double dt = (one != 0) ? ((1e-9 > since) ? 1e-9 : since) : npmaximum(since, 1e-9);
  const double gained = ((r->fid[k] > 0) && (r->fid[k] == r->lid[j])) ? 1.0 : 0.0;
  double       move[3];
  double       move2;
  double       moving;
  double       kept;
  double       gain;

  for (int x = 0; x < 3; x++)
  {
    move[x] = r->fc[k][x] - r->centre[(3 * i) + x];
  }
  move2 = (one != 0) ? wbc_dot(r->blas, move, 1, move, 1, 3)
                     : (((move[0] * move[0]) + (move[1] * move[1])) + (move[2] * move[2]));
  r->drift[i] = r->drift[i] + (move2 / (r->var[i] + r->cell2));
  moving = (r->drift[i] > r->moving_chi2) ? 1.0 : 0.0;
  kept = moving + (((1.0 - moving) * r->var[i]) / (r->var[i] + r->cell2));
  gain = (one != 0) ? ((gained > kept) ? gained : kept) : npmaximum(kept, gained);
  r->moving[i] = moving;
  for (int x = 0; x < 3; x++)
  {
    r->vel[(3 * i) + x] = (moving * (r->fc[k][x] - r->last[(3 * i) + x])) / dt;
    r->centre[(3 * i) + x] = r->centre[(3 * i) + x] + (gain * move[x]);
    r->half[(3 * i) + x] = r->half[(3 * i) + x] + (gain * (r->fh[k][x] - r->half[(3 * i) + x]));
  }
  (void)memcpy(&r->R[9 * i], r->fR[k], sizeof(r->fR[k]));
  r->var[i] = ((1.0 - gain) * r->var[i]) + (moving * r->cell2);
  r->clear[i] = r->fclear[k];
  r->salience[i] = r->salience[i] + r->hit;
  (void)memcpy(&r->last[3 * i], r->fc[k], sizeof(r->fc[k]));
  r->seen_at[i] = t;
  r->swell[i] = 0.0;
  r->shown[i] = 1.0;
}

/** Thing `k` laid into slot `i` anew: on, its box, a look's variance, one match's salience, still. */
static void laid(wbc_registry_t *r, int k, int64_t i, double t)
{
  r->on[i] = 1.0;
  r->kind[i] = 0;
  (void)memcpy(&r->centre[3 * i], r->fc[k], sizeof(r->fc[k]));
  (void)memcpy(&r->half[3 * i], r->fh[k], sizeof(r->fh[k]));
  (void)memcpy(&r->R[9 * i], r->fR[k], sizeof(r->fR[k]));
  r->var[i] = r->cell2;
  r->salience[i] = r->hit;
  (void)memset(&r->vel[3 * i], 0, 3U * sizeof(double));
  (void)memcpy(&r->last[3 * i], r->fc[k], sizeof(r->fc[k]));
  r->seen_at[i] = t;
  r->swell[i] = 0.0;
  r->drift[i] = 0.0;
  r->moving[i] = 0.0;
  r->shown[i] = 1.0;
  r->id[i] = r->fid[k];
  r->clear[i] = r->fclear[k];
}

/** Slot `b` takes the look of slot `a` - its box, filter and id - and the higher salience of the two; `a` is let go. */
static void absorbed(wbc_registry_t *r, int64_t b, int64_t a)
{
  (void)memcpy(&r->centre[3 * b], &r->centre[3 * a], 3U * sizeof(double));
  (void)memcpy(&r->half[3 * b], &r->half[3 * a], 3U * sizeof(double));
  (void)memcpy(&r->R[9 * b], &r->R[9 * a], 9U * sizeof(double));
  (void)memcpy(&r->vel[3 * b], &r->vel[3 * a], 3U * sizeof(double));
  (void)memcpy(&r->last[3 * b], &r->last[3 * a], 3U * sizeof(double));
  r->var[b] = r->var[a];
  r->seen_at[b] = r->seen_at[a];
  r->swell[b] = r->swell[a];
  r->drift[b] = r->drift[a];
  r->moving[b] = r->moving[a];
  r->shown[b] = r->shown[a];
  r->id[b] = r->id[a];
  r->clear[b] = r->clear[a];
  r->salience[b] = (r->salience[a] > r->salience[b]) ? r->salience[a] : r->salience[b];
  r->on[a] = 0.0;
}

/** registry._merged's distances of the `nf` things' slots to the live slot `b` of class `code`: inf for another class. */
static void merged_row(const wbc_registry_t *r, int nf, int64_t b, int64_t code, double *d)
{
  for (int k = 0; k < nf; k++)
  {
    const int64_t a = (int64_t)r->slot_of[k];
    const double  w = w2(&r->centre[3 * a], &r->half[3 * a], &r->centre[3 * b], &r->half[3 * b], r->var[b] + r->cell2);

    d[k] = (r->fcode[k] == code) ? w : INFINITY;
  }
}

/** registry._merged: a live slot no thing took, of a thing's class and within the gate of that thing's slot, is the
    same thing: the elder keeps its place and takes the look, the thing's slot is let go; the first such slot
    nearest a thing's takes it. */
static void merged(wbc_registry_t *r, int nf, const int64_t *live, int nl, const int64_t *slot_codes)
{
  double d[WBC_REGISTRY_BOXES];
  int    gone[WBC_REGISTRY_BOXES];

  (void)memset(gone, 0, sizeof(gone));
  for (int j = 0; (j < nl) && (nf > 0); j++)
  {
    int best;

    merged_row(r, nf, live[j], slot_codes[j], d);
    best = argmin(d, nf);
    if ((r->matched[j] == 0) && (d[best] <= r->gate) && (gone[best] == 0))
    {
      absorbed(r, live[j], (int64_t)r->slot_of[best]);
      gone[best] = 1;
      r->matched[j] = 1;
      r->slot_of[best] = (int)live[j];
    }
  }
}

/** registry._missed: the live slots no thing took shown as the robot's frustum holds them, their salience
    moved; the pruned let go. */
static void missed(wbc_registry_t *r, const int64_t *live, int nl, double t, const double eye[3], const double turn[9])
{
  int m = 0;

  for (int j = 0; j < nl; j++)
  {
    if (r->matched[j] == 0)
    {
      r->rest[m] = live[j];
      m++;
    }
  }
  if (m > 0)
  {
    gathered(r, r->rest, m);
    seen_of(r, m, r->gc[0], r->gh[0], r->gR[0], eye, turn, r->inside);
    for (int q = 0; q < m; q++)
    {
      const int64_t i = r->rest[q];
      const int     kept = ((t - r->seen_at[i]) <= r->kept_s) ? 1 : 0;
      const double  miss_w = ((r->inside[q] != 0) || (kept == 0)) ? 1.0 : 0.0;

      r->shown[i] = (double)r->inside[q];
      r->salience[i] = r->salience[i] + (r->miss * miss_w);
    }
  }
  for (int s = 0; s < r->slots; s++)
  {
    if ((r->on[s] > 0.0) && (r->salience[s] < r->prune))
    {
      r->on[s] = 0.0;
    }
  }
}

void wbc_registry_passed(wbc_registry_t *r, const int64_t *live, int nl, const double *movable, const double *pos,
                         const double *quat, double dt)
{
  if ((nl > 0) && (nl <= WBC_REGISTRY_BOXES))
  {
    double eye[3];
    double turn[9];

    for (int k = 0; k < nl; k++)
    {
      r->var[live[k]] = r->var[live[k]] + ((r->diffuse * dt) * movable[k]);
    }
    eye_of(r, pos, quat, eye, turn);
    gathered(r, live, nl);
    seen_of(r, nl, r->gc[0], r->gh[0], r->gR[0], eye, turn, r->inside);
    for (int k = 0; k < nl; k++)
    {
      const int64_t i = live[k];

      r->swell[i] = npminimum(r->swell_m, r->swell[i] + ((r->swell_mps * dt) * (1.0 - (double)r->inside[k])));
    }
  }
}

/** The look's things `seen` (n of them) looked at, laid into the scratch in their order: those laid. */
static int filtered(wbc_registry_t *r, int n, const double *centre, const double *half, const double *R,
                    const int64_t *ids, const double *clear, const int64_t *codes)
{
  int nf = 0;

  for (int k = 0; k < n; k++)
  {
    if (r->looked[k] != 0)
    {
      (void)memcpy(r->fc[nf], &centre[3 * k], sizeof(r->fc[nf]));
      (void)memcpy(r->fh[nf], &half[3 * k], sizeof(r->fh[nf]));
      (void)memcpy(r->fR[nf], &R[9 * k], sizeof(r->fR[nf]));
      r->fid[nf] = ids[k];
      r->fclear[nf] = clear[k];
      r->fcode[nf] = codes[k];
      nf++;
    }
  }
  return nf;
}

/** Each looked thing's distance to each live slot of its class (`_w2`, gated), 0 to its own id's slot and none to
    another where it has one: `seen`'s d2, row by row over `nl`. */
static void distances(wbc_registry_t *r, int nf, const int64_t *live, int nl, const int64_t *slot_codes)
{
  for (int k = 0; k < nf; k++)
  {
    double *row = &r->d2[(ptrdiff_t)k * nl];
    int     known = 0;

    for (int j = 0; j < nl; j++)
    {
      if ((r->fid[k] > 0) && (r->fid[k] == r->lid[j]))
      {
        known = 1;
      }
      row[j] = (r->fcode[k] == slot_codes[j])
                 ? w2(r->fc[k], r->fh[k], r->ahead[j], &r->half[3 * live[j]], r->scale[j])
                 : INFINITY;
    }
    for (int j = 0; (known != 0) && (j < nl); j++)
    {
      row[j] = ((r->fid[k] > 0) && (r->fid[k] == r->lid[j])) ? 0.0 : INFINITY;
    }
  }
}

/** Update distance rows `k + 1 .. nf - 1` after live slot `j` is replaced by thing `k`. */
static void evicted_rows(wbc_registry_t *r, int nf, int k, int j, const int64_t *live, int nl,
                         const int64_t *lcode, int64_t old_id)
{
  for (int q = k + 1; q < nf; q++)
  {
    double       *row = &r->d2[(ptrdiff_t)q * nl];
    const int64_t qid = r->fid[q];
    int           any_k = 0;

    for (int m = 0; m < nl; m++)
    {
      if ((qid > 0) && (qid == r->lid[m]))
      {
        any_k = 1;
      }
    }
    if ((qid > 0) && ((qid == old_id) || (qid == r->fid[k])))
    {
      for (int m = 0; m < nl; m++)
      {
        /* a slot taken is no way off; a thing known by its number is nowhere but there; else as far as it lies */
        const double named = (qid == r->lid[m]) ? 0.0 : INFINITY;
        const double lies = ((any_k == 0) && (r->fcode[q] == lcode[m]))
                              ? w2(r->fc[q], r->fh[q], r->ahead[m], &r->half[3 * live[m]], r->scale[m])
                              : INFINITY;

        row[m] = (r->matched[m] != 0) ? INFINITY : ((any_k != 0) ? named : lies);
      }
    }
    else
    {
      row[j] = ((any_k == 0) && (r->fcode[q] == lcode[j]))
                 ? w2(r->fc[q], r->fh[q], r->ahead[j], r->fh[k], r->scale[j])
                 : INFINITY;
    }
  }
}

/** `seen`'s loop where its things' nearest gated slots are not each their own: in turn, the nearest gated live slot
    taken, else a free slot, else the least salient's - later things in the look meeting it as its new thing (kind,
    place ahead, half sizes, variance and id). */
static void evicted_update(wbc_registry_t *r, int nf, int k, const int64_t *live, int nl, int64_t *lcode, int64_t i)
{
  int j = -1;

  for (int m = 0; (m < nl) && (j < 0); m++)
  {
    if (live[m] == i)
    {
      j = m;
    }
  }
  if (j >= 0)
  {
    const int64_t old_id = r->lid[j];

    r->matched[j] = 0;
    r->taken[j] = 1;
    lcode[j] = r->fcode[k];
    (void)memcpy(r->ahead[j], r->fc[k], sizeof(r->ahead[j]));
    r->scale[j] = r->cell2 + r->cell2;
    r->lid[j] = r->fid[k];
    evicted_rows(r, nf, k, j, live, nl, lcode, old_id);
  }
}

/** Pick the active slot with minimum salience to evict when no free slot remains. */
static int64_t looped_evict(const wbc_registry_t *r)
{
  int64_t i = 0;

  for (int s = 0; s < r->slots; s++)
  {
    const double here = (r->on[s] > 0.0) ? r->salience[s] : INFINITY;
    const double least = (r->on[i] > 0.0) ? r->salience[i] : INFINITY;

    if (here < least)
    {
      i = s;
    }
  }
  return i;
}

/** Mark live slot `b` matched for thing `k`, clear column `b`, and update slot `live[b]`. */
static void looped_take(wbc_registry_t *r, int nf, int k, int b, const int64_t *live, int nl, double t)
{
  const int64_t i = live[b];

  r->matched[b] = 1;
  r->taken[b] = 1;
  for (int q = 0; q < nf; q++)
  {
    r->d2[((ptrdiff_t)q * nl) + b] = INFINITY;
  }
  r->slot_of[k] = (int)i;
  took(r, k, b, i, t, 1);
}

/** Thing `k`, near none of the live, laid in the next free slot (`next` of `nfree`), else in one evicted for it. */
static void looped_new(wbc_registry_t *r, int nf, int k, const int64_t *live, int nl, int64_t *lcode, double t, int nfree,
                       int *next)
{
  const bool    evicts = *next >= nfree;
  const int64_t i = evicts ? looped_evict(r) : r->freed[*next];

  *next += evicts ? 0 : 1;
  laid(r, k, i, t);
  r->slot_of[k] = (int)i;
  if (evicts)
  {
    evicted_update(r, nf, k, live, nl, lcode, i);
  }
}

static void looped(wbc_registry_t *r, int nf, const int64_t *live, int nl, const int64_t *slot_codes, double t)
{
  int64_t lcode[WBC_REGISTRY_BOXES];
  int     nfree = 0;
  int     next = 0;

  for (int j = 0; j < nl; j++)
  {
    lcode[j] = slot_codes[j];
    r->taken[j] = 0;
  }
  for (int s = 0; (s < r->slots) && (nfree < nf) && (nfree < WBC_REGISTRY_BOXES); s++)
  {
    if (r->on[s] == 0.0)
    {
      r->freed[nfree] = s;
      nfree++;
    }
  }
  for (int k = 0; k < nf; k++)
  {
    const int b = (nl > 0) ? argmin(&r->d2[(ptrdiff_t)k * nl], nl) : -1;

    if ((b >= 0) && (r->d2[((ptrdiff_t)k * nl) + b] <= r->gate))
    {
      looped_take(r, nf, k, b, live, nl, t);
    }
    else
    {
      looped_new(r, nf, k, live, nl, lcode, t, nfree, &next);
    }
  }
  for (int j = 0; j < nl; j++)
  {
    r->matched[j] = r->taken[j];
  }
}

/** Try the uncontended one-shot match path when all `nf` things claim distinct gated slots. */
static int seen_fast(wbc_registry_t *r, int nf, const int64_t *live, int nl, double t)
{
  int fast = 1;

  for (int k = 0; k < nf; k++)
  {
    const int b = argmin(&r->d2[(ptrdiff_t)k * nl], nl);

    r->best[k] = b;
    if ((r->d2[((ptrdiff_t)k * nl) + b] > r->gate) || (r->taken[b] != 0))
    {
      fast = 0;
    }
    r->taken[b] = 1;
  }
  if (fast != 0)
  {
    for (int k = 0; k < nf; k++)
    {
      r->matched[r->best[k]] = 1;
      r->slot_of[k] = (int)live[r->best[k]];
      took(r, k, r->best[k], live[r->best[k]], t, 0);
    }
  }
  return fast;
}

/** Which of the `n` things the look took in, into r->looked: all of them `everywhere`, else those the eye sees. */
static void looked_at(wbc_registry_t *r, int n, const double *centre, const double *half, const double *R,
                      const double eye[3], const double turn[9], int everywhere)
{
  if (everywhere != 0)
  {
    for (int k = 0; k < n; k++)
    {
      r->looked[k] = 1;
    }
  }
  else if (n != 0)
  {
    seen_of(r, n, centre, half, R, eye, turn, r->looked);
  }
  else
  {
    /* empty look */
  }
}

/** The `nf` things found each given its slot: at once where each lies nearest one of its own, else in turn. */
static void slotted(wbc_registry_t *r, int nf, const int64_t *live, int nl, const int64_t *slot_codes, double t)
{
  if ((nl == 0) || (nf == 0) || (seen_fast(r, nf, live, nl, t) == 0))
  {
    looped(r, nf, live, nl, slot_codes, t);
  }
}

int wbc_registry_seen(wbc_registry_t *r, int n, const double *centre, const double *half, const double *R,
                      const int64_t *ids, const double *clear, const int64_t *codes, const int64_t *live, int nl,
                      const int64_t *slot_codes, double t, int everywhere, const double *pos, const double *quat)
{
  int rc = -1;

  if ((n >= 0) && (nl >= 0) && (n <= WBC_REGISTRY_BOXES) && (nl <= WBC_REGISTRY_BOXES))
  {
    double eye[3];
    double turn[9];
    int    nf;

    eye_of(r, pos, quat, eye, turn);
    looked_at(r, n, centre, half, R, eye, turn, everywhere);
    nf = filtered(r, n, centre, half, R, ids, clear, codes);
    for (int j = 0; j < nl; j++)
    {
      const int64_t i = live[j];

      for (int x = 0; x < 3; x++)
      {
        r->ahead[j][x] = r->centre[(3 * i) + x] + (r->vel[(3 * i) + x] * (t - r->seen_at[i]));
      }
      r->scale[j] = r->var[i] + r->cell2;
      r->lid[j] = r->id[i];
      r->matched[j] = 0;
      r->taken[j] = 0;
    }
    distances(r, nf, live, nl, slot_codes);
    slotted(r, nf, live, nl, slot_codes, t);
    merged(r, nf, live, nl, slot_codes);
    missed(r, live, nl, t, eye, turn);
    rc = nf;
  }
  return rc;
}
