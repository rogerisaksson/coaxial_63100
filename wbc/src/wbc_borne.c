/** wbc_borne.c - what bears the robot off its soles as its skin feels it (wbc_borne.h): machine.senses.borne.read on the robot's
    law's model, numpy's arithmetic and the robot's own products operation for operation (wbc_np.h, wbc_fixed.h), MuJoCo's own
    Jacobians by their pointers. Portable C11, the host's alone. */
#include "wbc_borne.h"
#include "wbc_np.h"

#include <stdbool.h>
#include <math.h>
#include <string.h>

/** A seat is felt at its four corners. */
#define SEAT_CORNERS 4

/** numpy's `a @ x` of a C-ordered (3, 3) and a (3,): into o. */
static void mv3(const wbc_blas_t *l, const double *a, const double *x, double o[3])
{
  const wbc_view_t va = {a, 3, 1};
  const wbc_view_t vx = {x, 1, 1};

  wbc_matmul(l, va, vx, o, 1, 1, 3, 3, 1);
}

/** numpy's linalg.norm of a (3,): the square root of its dot with itself. */
static double norm3(const wbc_blas_t *l, const double x[3])
{
  return sqrt(wbc_dot(l, x, 1, x, 1, 3));
}

/** borne.skin_room: segment `k`'s room round a point `local` of it along the floor - its nearest capsule's radius, at a
    tie the smaller (Python's min of (gap, radius)) -; 0 with none. */
static double room_of(const wbc_borne_t *b, int k, const double local[3])
{
  double gap = 0.0;
  double r = 0.0;

  for (int c = 0; c < b->caps[k]; c++)
  {
    const double *a = b->cap_a[k][c];
    const double *e = b->cap_b[k][c];
    double        ab[3];
    double        la[3];
    double        q[3];

    for (int i = 0; i < 3; i++)
    {
      ab[i] = e[i] - a[i];
      la[i] = local[i] - a[i];
    }
    const double t = npclip(wbc_dot(b->blas, la, 1, ab, 1, 3) / npmax(wbc_dot(b->blas, ab, 1, ab, 1, 3), 1e-12), 0.0,
                            1.0);

    for (int i = 0; i < 3; i++)
    {
      q[i] = local[i] - (a[i] + (t * ab[i]));
    }
    const double here = norm3(b->blas, q) - b->cap_r[k][c];

    if ((c == 0) || (here < gap) || ((here == gap) && (b->cap_r[k][c] < r)))
    {
      gap = here;
      r = b->cap_r[k][c];
    }
  }
  return r;
}

/** borne._normal: the normal of what bears segment `k` at its touch `local` (its frame), world, into the robot - the
    robot's capsule nearest the point (room_of's choice) outward there, turned by `R`, reversed -; up with none or the point
    on its axis. */
static void normal_of(const wbc_borne_t *b, int k, const double local[3], const double *R, double out[3])
{
  double gap = 0.0;
  double r = 0.0;
  double best[3] = {0.0, 0.0, 0.0};
  int    found = 0;

  for (int c = 0; c < b->caps[k]; c++)
  {
    const double *a = b->cap_a[k][c];
    const double *e = b->cap_b[k][c];
    double        ab[3];
    double        la[3];
    double        q[3];

    for (int i = 0; i < 3; i++)
    {
      ab[i] = e[i] - a[i];
      la[i] = local[i] - a[i];
    }
    const double t = npclip(wbc_dot(b->blas, la, 1, ab, 1, 3) / npmax(wbc_dot(b->blas, ab, 1, ab, 1, 3), 1e-12), 0.0,
                            1.0);

    for (int i = 0; i < 3; i++)
    {
      q[i] = local[i] - (a[i] + (t * ab[i]));
    }
    const double here = norm3(b->blas, q) - b->cap_r[k][c];

    if (!found || (here < gap) || ((here == gap) && (b->cap_r[k][c] < r)))
    {
      gap = here;
      r = b->cap_r[k][c];
      (void)memcpy(best, q, sizeof best);
      found = 1;
    }
  }
  const double size = found ? norm3(b->blas, best) : 0.0;

  if (size > 0.0)
  {
    double unit[3];

    for (int i = 0; i < 3; i++)
    {
      unit[i] = best[i] / size;
    }
    mv3(b->blas, R, unit, out);
    for (int i = 0; i < 3; i++)
    {
      out[i] = -out[i];
    }
  }
  else
  {
    out[0] = 0.0;
    out[1] = 1.0;
    out[2] = 0.0;
  }
}

/** numpy's argmax of |f|: the first largest, the first nan where one is. */
static int largest(const double f[3])
{
  int at = 0;

  for (int j = 1; (j < 3) && !(fabs(f[at]) != fabs(f[at])); j++)
  {
    const double fj = fabs(f[j]);
    const double fa = fabs(f[at]);

    at = ((fj != fj) || (fj > fa)) ? j : at;
  }
  return at;
}

/** The way what bears segment `k` pushes it, into `nrm`: its contacts' normals as the robot's edge has them (`nrms`,
    world, unit), the robot's skin's own estimate where it has none (normal_of), never against the push `f`
    (machine.senses.borne.read) - `R` its turn, `ak` its touch. */
static void bearing(const wbc_borne_t *b, const double *nrms, int k, const double *R, const double *ak,
                    const double f[3], double nrm[3])
{
  if ((nrms[3 * k] != 0.0) || (nrms[(3 * k) + 1] != 0.0) || (nrms[(3 * k) + 2] != 0.0))
  {
    mv3(b->blas, R, &nrms[3 * k], nrm);
  }
  else
  {
    normal_of(b, k, ak, R, nrm);
  }
  const double size = sqrt(((nrm[0] * nrm[0]) + (nrm[1] * nrm[1])) + (nrm[2] * nrm[2]));

  for (int j = 0; j < 3; j++)
  {
    nrm[j] = nrm[j] / size;
  }
  if ((((nrm[0] * f[0]) + (nrm[1] * f[1])) + (nrm[2] * f[2])) < 0.0)
  {
    for (int j = 0; j < 3; j++)
    {
      nrm[j] = -nrm[j];
    }
  }
}

/** Where segment `k` bears, its frame's, into `local`, each point's share of its push `pk` into `share`: its touch
    `ak`, or the pelvis's two seat bones sharing it as it leans toward each. How many points. */
static int points_of(const wbc_borne_t *b, int k, const double *pk, const double *ak, double local[2][3],
                     double share[2])
{
  int points = 1;

  if (k != b->pelvis)
  {
    share[0] = 1.0;
    local[0][0] = ak[0];
    local[0][1] = ak[1];
    local[0][2] = ak[2];
  }
  else
  {
    const double sat = npclip(pk[1] / npmax(norm3(b->blas, pk), 1e-9), 0.0, 1.0);
    const double left = npclip((ak[0] + b->seat_x) / (2.0 * b->seat_x), 0.0, 1.0);
    const double to[2] = {sat * (b->seat_x - ak[0]), sat * (-b->seat_x - ak[0])};

    for (int q = 0; q < 2; q++)
    {
      local[q][0] = ak[0] + to[q];
      local[q][1] = ak[1] + 0.0;
      local[q][2] = ak[2] + 0.0;
    }
    share[0] = left;
    share[1] = 1.0 - left;
    points = 2;
  }
  return points;
}

/** Order active skin and released sole segments, and reset contact accumulators. */
static int read_segments(wbc_borne_t *b, const double *let_go, int soled[2], int *ns_out,
                         int skin[WBC_BORNE_SKIN + 2])
{
  int ns = 0;
  int nk = 0;

  for (int k = 0; k < 2; k++)
  {
    soled[ns] = b->sole[k];
    ns += (let_go[k] > 0.5) ? 1 : 0;
  }
  for (int i = 0; i < b->above; i++)
  {
    skin[nk] = b->order[i];
    nk++;
  }
  for (int i = 0; i < ns; i++)
  {
    skin[nk] = soled[i];
    nk++;
  }
  b->up = 0.0;
  b->palms[1] = 0.0;
  b->palms[0] = 0.0;
  for (int i = 0; i < 3; i++)
  {
    b->low[i] = INFINITY;
    b->high[i] = -INFINITY;
  }
  b->nc = 0;
  *ns_out = ns;
  return nk;
}

/** Record one contact point and its Jacobian, drift, force, normal, and metadata. */
static int push_contact(wbc_borne_t *b, int k, int side, int patch, double carpal, double give, const double *p,
                        const double *f, const double *nrm, double share_q, double room0, const double *v)
{
  int full = 0;

  if (b->nc >= WBC_BORNE_CONTACTS)
  {
    full = 1;
  }
  else
  {
    const int        c = b->nc;
    const wbc_view_t rows = {b->jp, b->nv, 1};
    const wbc_view_t vel = {v, 1, 1};

    b->nc++;
    b->jac(b->m, b->d, b->jp, b->jr, p, b->ids[k]);
    for (int row = 0; row < 3; row++)
    {
      for (int j = 0; j < b->n; j++)
      {
        b->J[c][row][j] = b->jp[(row * b->nv) + j];
      }
    }
    b->jac_dot(b->m, b->d, b->jp, b->jr, p, b->ids[k]);
    wbc_matmul(b->blas, rows, vel, b->dJv[c], 1, 1, 3, b->n, 1);
    for (int j = 0; j < 3; j++)
    {
      b->p[c][j] = p[j];
      b->f[c][j] = share_q * f[j];
      b->nrm[c][j] = nrm[j];
    }
    b->carpal_of[c] = carpal;
    b->side[c] = side;
    b->patch[c] = patch;
    b->room[c] = room0;
    b->body[c] = b->ids[k];
    b->give[c] = give;
    b->corner[c] = -1;
  }
  return full;
}

/** Project bearing points of skin segment `k` to world space and update bounds and contacts. */
static int touch_points(wbc_borne_t *restrict b, const double *restrict R, const double *restrict pk,
                        const double *restrict ak, const double *restrict f, const double *restrict nrm,
                        double prop, double carpal, double give, int k, int side, int let, const double *restrict v)
{
  const int axis = largest(nrm);
  const int patch = (2 * axis) + ((nrm[axis] < 0.0) ? 1 : 0) + (b->carpal * (1 + side) * b->hand[k])
                    + (b->let * (1 + side) * let);
  double    local[2][3];
  double    share[2];
  const int points = points_of(b, k, pk, ak, local, share);
  int       full = 0;

  for (int q = 0; (q < points) && (full == 0); q++)
  {
    double       p[3];
    double       turned[3];
    const double r = room_of(b, k, local[q]);
    const double room[3] = {b->caps[k] ? (r * 1.0) : 0.0, b->caps[k] ? (r * 0.0) : 0.0,
                            b->caps[k] ? (r * 1.0) : 0.0};

    mv3(b->blas, R, local[q], turned);
    for (int j = 0; j < 3; j++)
    {
      p[j] = b->xpos[(3 * b->ids[k]) + j] + turned[j];
    }
    if (prop != 0.0)
    {
      for (int j = 0; j < 3; j++)
      {
        b->low[j] = npminimum(b->low[j], p[j] - room[j]);
        b->high[j] = npmaximum(b->high[j], p[j] + room[j]);
      }
    }
    full = push_contact(b, k, side, patch, carpal, give, p, f, nrm, share[q], room[0], v);
  }
  return full;
}

/** Expand a bearing skin segment into one or two world contacts and bounds. */
static int read_segment(wbc_borne_t *b, const double *pushes, const double *at, const double *gives,
                        const double *nrms, const int soled[2], int ns, int k, double hands, const double *v)
{
  const double     *pk = &pushes[3 * k];
  const double     *R = &b->xmat[9 * b->ids[k]];
  const double     *ak = &at[3 * k];
  const wbc_blas_t *l = b->blas;
  const int         let = (((ns > 0) && (soled[0] == k)) || ((ns > 1) && (soled[1] == k))) ? 1 : 0;
  const double      prop = (let != 0) ? 0.0 : 1.0;
  const double      carpal = (double)b->hand[k];
  const int         side = b->right[k] + (let * ((k == b->sole[1]) ? 1 : 0));
  double            f[3] = {0.0, 0.0, 0.0};
  double            nrm[3] = {0.0, 0.0, 0.0};
  int               full = 0;

  /* pressed at all; past what bears; a hand's only where hands are asked; on a floor, no wall */
  const bool pressed = (pk[0] != 0.0) || (pk[1] != 0.0) || (pk[2] != 0.0);

  if (pressed)
  {
    mv3(l, R, pk, f);
  }
  const bool bears = pressed && (f[1] > b->bears_n);

  if (bears)
  {
    b->palms[side] += f[1] * carpal;
  }
  const bool counts = bears && ((hands > 0.0) || (b->hand[k] == 0));

  if (counts)
  {
    bearing(b, nrms, k, R, ak, f, nrm);
  }
  if (counts && (nrm[1] > b->wall_y))
  {
    b->up += (f[1] * ((b->hand[k] == 0) ? 1.0 : 0.0)) * prop;
    full = touch_points(b, R, pk, ak, f, nrm, prop, carpal, gives[k], k, side, let, v);
  }
  return full;
}

int wbc_borne_read(wbc_borne_t *b, const double *y, const double *v, double hands, const double *let_go)
{
  const double *pushes = &y[b->touch_at];
  const double *at = &y[b->at_at];
  const double *gives = &y[b->give_at];
  const double *nrms = &y[b->nrm_at];
  int           skin[WBC_BORNE_SKIN + 2];
  int           soled[2];
  int           ns = 0;
  const int     nk = read_segments(b, let_go, soled, &ns, skin);
  int           full = 0;

  for (int i = 0; (i < nk) && (full == 0); i++)
  {
    full = read_segment(b, pushes, at, gives, nrms, soled, ns, skin[i], hands, v);
  }
  return (full != 0) ? -1 : 0;
}

/** Contact `from` laid at `to`: its point, push, drift, Jacobian and the rest. */
static void moved(wbc_borne_t *b, int from, int to)
{
  if (from != to)
  {
    (void)memmove(b->p[to], b->p[from], sizeof b->p[to]);
    (void)memmove(b->f[to], b->f[from], sizeof b->f[to]);
    (void)memmove(b->nrm[to], b->nrm[from], sizeof b->nrm[to]);
    (void)memmove(b->dJv[to], b->dJv[from], sizeof b->dJv[to]);
    (void)memmove(b->J[to], b->J[from], sizeof b->J[to]);
    b->carpal_of[to] = b->carpal_of[from];
    b->room[to]      = b->room[from];
    b->give[to]      = b->give[from];
    b->side[to]      = b->side[from];
    b->patch[to]     = b->patch[from];
    b->body[to]      = b->body[from];
    b->corner[to]    = b->corner[from];
  }
}

/** The seat's lowest end over the floor (its capsules' ends turned, less their radii, Python's min of them in their
    order), m. */
static double lowest(const wbc_borne_t *b, double floor)
{
  const int     k = b->seat_skin;
  const double *R = &b->xmat[9 * b->seat_body];
  const double *x = &b->xpos[3 * b->seat_body];
  double        low = 0.0;

  for (int c = 0; c < b->caps[k]; c++)
  {
    for (int e = 0; e < 2; e++)
    {
      double turned[3];

      mv3(b->blas, R, e ? b->cap_b[k][c] : b->cap_a[k][c], turned);
      const double y = (x[1] + turned[1]) - b->cap_r[k][c];

      low = (((c == 0) && (e == 0)) || (y < low)) ? y : low;
    }
  }
  return low - floor;
}

/** The seat's box's axes along the floor: the pelvis's way ahead, unit, into `ahead`, and across it into `across`. */
static void seat_axes(const wbc_borne_t *b, double ahead[3], double across[3])
{
  const double *P = &b->xmat[9 * b->pelvis_body];

  ahead[0] = P[2] * 1.0;
  ahead[1] = P[5] * 0.0;
  ahead[2] = P[8] * 1.0;
  const double norm = sqrt(wbc_dot(b->blas, ahead, 1, ahead, 1, 3));

  if (norm > 1e-9)
  {
    for (int i = 0; i < 3; i++)
    {
      ahead[i] = ahead[i] / norm;
    }
  }
  else
  {
    ahead[0] = 0.0;
    ahead[1] = 0.0;
    ahead[2] = 1.0;
  }
  across[0] = (1.0 * ahead[2]) - (0.0 * ahead[1]);
  across[1] = (0.0 * ahead[0]) - (0.0 * ahead[2]);
  across[2] = (0.0 * ahead[1]) - (1.0 * ahead[0]);
}

/** What a read's contacts on body `at` bear up, summed into `felt`; the most any of them gives, 0 at least. */
static double seat_give(const wbc_borne_t *b, int at, double *felt)
{
  double sum = 0.0;
  double give = 0.0;
  int    gave = 0;

  for (int c = 0; c < b->nc; c++)
  {
    if (b->body[c] != at)
    {
      continue;
    }
    sum = sum + b->f[c][1];
    give = ((gave == 0) || (b->give[c] > give)) ? b->give[c] : give;
    gave = 1;
  }
  *felt = sum;
  return ((gave == 0) || (0.0 > give)) ? 0.0 : give;
}

/** A read's contacts on body `at` taken out, the rest kept in their order. */
static void unseated(wbc_borne_t *b, int at)
{
  int kept = 0;

  for (int c = 0; c < b->nc; c++)
  {
    const bool stays = b->body[c] != at;

    if (stays && (kept != c))
    {
      moved(b, c, kept);
    }
    kept += stays ? 1 : 0;
  }
  b->nc = kept;
}

/** Compute seat surface midpoint `mid` from points matching `row`. */
static void seat_midpoint(const double *restrict points, const int64_t *restrict rows, int npoints, int row,
                          double floor, double *restrict mid)
{
  int count = 0;

  for (int i = 0; i < 3; i++)
  {
    mid[i] = 0.0;
  }
  for (int q = 0; q < npoints; q++)
  {
    if (rows[q] != row)
    {
      continue;
    }
    for (int i = 0; i < 3; i++)
    {
      mid[i] = (count != 0) ? (mid[i] + points[(3 * q) + i]) : points[(3 * q) + i];
    }
    count++;
  }
  for (int i = 0; i < 3; i++)
  {
    mid[i] = mid[i] / (double)count;
  }
  mid[1] = floor;
}

/** Set `b->seat_on` and `b->seat_near` from lowest contact height and seat contact presence. */
static void seat_presence(wbc_borne_t *b, int at, double told, double floor, double emancipated)
{
  double on = 0.0;
  double near = 0.0;

  if (told > 0.0)
  {
    const double low = lowest(b, floor);
    int          felt = 0;

    for (int c = 0; c < b->nc; c++)
    {
      felt |= (b->body[c] == at) ? 1 : 0;
    }
    const double touching = (low <= b->touch_m) ? 1.0 : 0.0;
    const double reached = (double)felt * ((low <= b->reach_m) ? 1.0 : 0.0);
    const double nearby = (low <= b->reach_m) ? 1.0 : 0.0;

    on = ((touching > on) ? touching : on);
    on = ((reached > on) ? reached : on) * ((emancipated <= b->shed0) ? 1.0 : 0.0);
    near = (nearby > near) ? nearby : near;
  }
  b->seat_on = on;
  b->seat_near = near;
}

/** Populate Jacobian, drift, normal, force, and metadata for seat corner `c`. */
static void seat_jac(wbc_borne_t *restrict b, int at, int c, int corner, double bears, double give,
                     const double *restrict p, const double *restrict v)
{
  const wbc_view_t jrows = {b->jp, b->nv, 1};
  const wbc_view_t vel = {v, 1, 1};

  b->jac(b->m, b->d, b->jp, b->jr, p, at);
  for (int r = 0; r < 3; r++)
  {
    for (int j = 0; j < b->n; j++)
    {
      b->J[c][r][j] = b->jp[(r * b->nv) + j];
    }
  }
  b->jac_dot(b->m, b->d, b->jp, b->jr, p, at);
  wbc_matmul(b->blas, jrows, vel, b->dJv[c], 1, 1, 3, b->n, 1);
  b->f[c][0] = 0.0;
  b->f[c][1] = bears;
  b->f[c][2] = 0.0;
  b->nrm[c][0] = 0.0;
  b->nrm[c][1] = 1.0;
  b->nrm[c][2] = 0.0;
  b->carpal_of[c] = 0.0;
  b->side[c] = 0;
  b->patch[c] = 2;
  b->room[c] = 0.0;
  b->body[c] = at;
  b->give[c] = give;
  b->corner[c] = corner;
}

/** The seat's corners, a contact each on body `at`, `mid` their middle, `ahead` and `across` its axes: 0, or -1 where the
    read holds no more. */
static int seat_corners(wbc_borne_t *b, int at, const double *seat_f, double felt, double give, const double mid[3],
                        const double ahead[3], const double across[3], const double *v)
{
  int out = 0;

  for (int corner = 0; (corner < SEAT_CORNERS) && (out == 0); corner++)
  {
    if (b->nc >= WBC_BORNE_CONTACTS)
    {
      out = -1;
    }
    else
    {
      const double dx = b->seat_dx[corner / 2];
      const double dz = b->seat_dz[corner % 2];
      const double quarter = 0.25 * felt;
      const double bears = (seat_f[corner] > quarter) ? seat_f[corner] : quarter;
      const int    c = b->nc;
      double       p[3];

      b->nc++;
      for (int i = 0; i < 3; i++)
      {
        p[i] = (mid[i] + (dx * ahead[i])) + (dz * across[i]);
      }
      for (int i = 0; i < 3; i++)
      {
        b->p[c][i] = p[i];
      }
      seat_jac(b, at, c, corner, bears, give, p, v);
    }
  }
  return out;
}

int wbc_borne_seated(wbc_borne_t *b, const double *points, const int64_t *rows, int npoints, int row, double told,
                     double floor, double emancipated, double sat, const double *seat_f, const double *v)
{
  const int at = b->seat_body;
  int       out = 0;

  seat_presence(b, at, told, floor, emancipated);
  if (!(sat <= 0.5) && (told > 0.0))
  {
    double       ahead[3];
    double       across[3];
    double       mid[3];
    double       felt = 0.0;
    const double give = seat_give(b, at, &felt);

    seat_axes(b, ahead, across);
    unseated(b, at);
    seat_midpoint(points, rows, npoints, row, floor, mid);
    out = seat_corners(b, at, seat_f, felt, give, mid, ahead, across, v);
  }
  return out;
}
