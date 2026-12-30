/** wbc_borne_lean.c - support-polygon assembly (wbc_borne_supports) and lever/propped shares
    (wbc_borne_leaned), split from wbc_borne.c. Portable C11, the host's alone. */
#include "wbc_borne.h"
#include "wbc_np.h"

#include <stdbool.h>
#include <math.h>

/** Append sole corners and populate sole support weights in `soles`; each leg's own the rows past the `n`. */
static void support_soles(const double *corners[2], const int ncs[2], const double *loads, const double *legs,
                          double touch_n, int n, int cap, int at, double *pts, double *room, double *soles)
{
  int pos = at;

  for (int k = 0; k < 2; k++)
  {
    for (int j = 0; j < ncs[k]; j++)
    {
      pts[2 * pos] = corners[k][3 * j];
      pts[(2 * pos) + 1] = corners[k][(3 * j) + 2];
      room[pos] = 0.0;
      pos++;
    }
  }
  for (int i = n; i < cap; i++)
  {
    pts[2 * i] = 0.0;
    pts[(2 * i) + 1] = 0.0;
    room[i] = 0.0;
  }
  for (int i = 0; i < cap; i++)
  {
    const double past = (i < n) ? 0.0 : 1.0;

    soles[i] = past;
    soles[cap + i] = past;
  }
  pos = at;
  for (int k = 0; k < 2; k++)
  {
    const double stood = ((loads[k] >= touch_n) && (legs[k] < 1.0)) ? 1.0 : 0.0;

    for (int j = 0; j < ncs[k]; j++)
    {
      soles[(k * cap) + pos + j] = 1.0;
      soles[((1 - k) * cap) + pos + j] = 1.0 - stood;
    }
    pos += ncs[k];
  }
}

int wbc_borne_supports(const wbc_borne_t *b, int np_, const unsigned char *said, const double *points,
                       const double *rooms, const double *corners0, int nc0, const double *corners1, int nc1,
                       const double *loads, const double *legs, double touch_n, int cap, double *pts, double *room,
                       double *soles)
{
  const double *corners[2] = {corners0, corners1};
  const int     ncs[2] = {nc0, nc1};
  int           felt = 0;
  int           kept = 0;
  int           at = 0;

  for (int c = 0; c < b->nc; c++)
  {
    felt += (b->patch[c] < b->let) ? 1 : 0;
  }
  for (int p = 0; p < np_; p++)
  {
    kept += (said[p] != 0U) ? 1 : 0;
  }
  const int  n = ((felt + kept) + nc0) + nc1;
  const bool fits = n <= cap;
  const int  contacts = fits ? b->nc : 0;
  const int  told = fits ? np_ : 0;

  /* the robot's skin's contacts, its observer's points told, its soles' corners: numpy's concatenation's
   * order */
  for (int c = 0; c < contacts; c++)
  {
    if (b->patch[c] < b->let)
    {
      pts[2 * at] = b->p[c][0];
      pts[(2 * at) + 1] = b->p[c][2];
      room[at] = b->room[c];
      at++;
    }
  }
  for (int p = 0; p < told; p++)
  {
    if (said[p] != 0U)
    {
      pts[2 * at] = points[3 * p];
      pts[(2 * at) + 1] = points[(3 * p) + 2];
      room[at] = rooms[p];
      at++;
    }
  }
  if (fits)
  {
    support_soles(corners, ncs, loads, legs, touch_n, n, cap, at, pts, room, soles);
  }
  return fits ? n : -1;
}

/* `p` (3) onto `sum`: numpy's add.reduce down its rows - from its identity, a row at a time. */
static void summed(double sum[3], const double p[3])
{
  for (int j = 0; j < 3; j++)
  {
    sum[j] += p[j];
  }
}

/** Accumulate bore, palm, seat contact sums and palmar upward load across active contacts. */
static void scan_borne(const wbc_borne_t *b, double bore[3], double palm[3], double seat[3], pysum_t *pressed,
                       int *nb_out, int *nh_out, int *ns_out)
{
  int nb = 0;
  int nh = 0;
  int ns = 0;

  /* a contact its hands' where its carpal share is anything but zero (Python's truth: nan too); their push
     Python's sum */
  for (int c = 0; c < b->nc; c++)
  {
    if (b->carpal_of[c] != 0.0)
    {
      pysum_add(pressed, npmax(b->f[c][1], 0.0));
      summed(palm, b->p[c]);
      nh++;
    }
    else
    {
      summed(bore, b->p[c]);
      nb++;
    }
    if (b->patch[c] < b->carpal)
    {
      summed(seat, b->p[c]);
      ns++;
    }
  }
  *nb_out = nb;
  *nh_out = nh;
  *ns_out = ns;
}

/** Compute lever share of non-palmar weight from contact centroid to sole rear edge. */
static double lever_share(const wbc_blas_t *restrict l, const double *restrict way,
                          const double *restrict sole0, const double *restrict sole1, const double *restrict com,
                          const double *restrict bore, double hands, double behind, double tiny, int nb)
{
  double mid[3];
  double soles[3] = {0.0, 0.0, 0.0};

  summed(soles, sole0);
  summed(soles, sole1);
  for (int j = 0; j < 3; j++)
  {
    mid[j] = bore[j] / (double)nb;
    soles[j] = soles[j] / 2.0;
  }
  const double at = wbc_dot(l, way, 1, mid, 1, 3);
  const double rear = wbc_dot(l, way, 1, soles, 1, 3) - behind;
  const double gap = rear - at;
  const double need = (gap > 0.0) ? npclip((rear - wbc_dot(l, way, 1, com, 1, 3)) / npmaximum(gap, tiny), 0.0, 1.0)
                                  : 0.0;

  return npmaximum(need - hands, 0.0);
}

int wbc_borne_leaned(const wbc_borne_t *b, const double way[3], const double sole0[3], const double sole1[3],
                     const double com[3], const double vcom[3], double weight, double behind, double tiny, double g,
                     double ankle_h, double out[2])
{
  const wbc_blas_t *l = b->blas;
  double            bore[3] = {0.0, 0.0, 0.0};
  double            palm[3] = {0.0, 0.0, 0.0};
  double            seat[3] = {0.0, 0.0, 0.0};
  pysum_t           pressed = {0.0, 0.0, 0};
  int               nb = 0;
  int               nh = 0;
  int               ns = 0;

  scan_borne(b, bore, palm, seat, &pressed, &nb, &nh, &ns);
  /* somatic.lever: what bears the robot but its hands, from its middle to its soles' rear edge */
  out[0] = (nb > 0) ? lever_share(l, way, sole0, sole1, com, bore, pysum_of(&pressed) / weight, behind, tiny, nb)
                    : 0.0;
  /* somatic.propped: the capture point behind what else bears the robot - its seat's contacts, else its soles'
     rear edge - toward the hands' middle */
  out[1] = 0.0;
  if (nh > 0)
  {
    double feet[3] = {0.0, 0.0, 0.0};
    double mid[3];
    double hand[3];
    double xi[3];

    summed(feet, sole0);
    summed(feet, sole1);
    for (int j = 0; j < 3; j++)
    {
      mid[j] = (ns > 0) ? (seat[j] / (double)ns) : (feet[j] / 2.0);
      hand[j] = palm[j] / (double)nh;
    }
    const double at = wbc_dot(l, way, 1, mid, 1, 3) - ((ns > 0) ? 0.0 : behind);
    const double toward = wbc_dot(l, way, 1, hand, 1, 3);
    const double root = sqrt(g / npmax(com[1] - mid[1], ankle_h));

    for (int j = 0; j < 3; j++)
    {
      xi[j] = com[j] + (vcom[j] / root);
    }
    out[1] = npclip((at - wbc_dot(l, way, 1, xi, 1, 3)) / npmaximum(at - toward, 1e-3), 0.0, 1.0);
  }
  return nb;
}
