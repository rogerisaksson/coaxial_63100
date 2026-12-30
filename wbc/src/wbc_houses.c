/** wbc_houses.c - the buildings a look's things make (wbc_classes.h): machine.eyes.classes.houses, its shells joined across
    gaps and along walls, each building's box; numpy's arithmetic operation for operation (wbc_np.h). Portable C11, the
    host's alone. */
#include "wbc_classes.h"
#include "wbc_np.h"

#include <math.h>
#include <stdbool.h>

/** A house has this many parts at least. */
#define HOUSE_PARTS 2

/** Whether shell thing `a` reaches `b` across a gap or within one wall plane. */
static unsigned char houses_edge(const wbc_classes_t *k, int a, int b, const double *mid, const double *hlf)
{
  unsigned char near_ = 1U;
  unsigned char plane = 0U;

  for (int j = 0; j < 3; j += 2)
  {
    const double ma = mid[(3 * a) + j];
    const double mb = mid[(3 * b) + j];
    const double ha = hlf[(3 * a) + j];
    const double hb = hlf[(3 * b) + j];

    if (!(((fabs(ma - mb) - ha) - hb) <= k->far_eps))
    {
      near_ = 0U;
    }
    if ((ha <= k->half_thin_eps) && (hb <= k->half_thin_eps) && (fabs(ma - mb) <= k->cell_eps))
    {
      plane = 1U;
    }
  }
  return ((near_ != 0U) || (plane != 0U)) ? 1U : 0U;
}

/** The least label of component `a`'s neighbours, by its row `link` of them, and its own. */
static inline int32_t houses_least(const unsigned char *link, const int32_t *label, int n, int a)
{
  int32_t least = label[a];

  for (int b = 0; b < n; b++)
  {
    if ((link[b] != 0U) && (label[b] < least))
    {
      least = label[b];
    }
  }
  return least;
}

/** Link shell components across small gaps or shared wall planes into connected labels. */
static void houses_link(const wbc_classes_t *k, int n, const double *mid, const double *hlf, const int32_t *part,
                        int32_t *label, int32_t *low, unsigned char *link)
{
  int changed = 1;

  for (int a = 0; a < n; a++)
  {
    label[a] = ((part[a] & WBC_CLASSES_SHELL) != 0) ? a : n;
    for (int b = 0; b < n; b++)
    {
      const unsigned char reach = houses_edge(k, a, b, mid, hlf);

      link[((size_t)a * (size_t)n) + (size_t)b] = ((reach != 0U) && ((part[b] & WBC_CLASSES_SHELL) != 0)) ? 1U : 0U;
    }
  }
  while (changed != 0)
  {
    changed = 0;
    for (int a = 0; a < n; a++)
    {
      low[a] = ((part[a] & WBC_CLASSES_SHELL) != 0) ? houses_least(&link[(size_t)a * (size_t)n], label, n, a) : n;
    }
    for (int a = 0; a < n; a++)
    {
      if (low[a] != label[a])
      {
        changed = 1;
      }
      label[a] = low[a];
    }
  }
}

/** A box (`bl` to `bh`) grown to hold another (`lo` to `hi`), or laid as it where it is the `first`. */
static inline void houses_grown(int first, const double *lo, const double *hi, double *bl, double *bh)
{
  for (int j = 0; j < 3; j++)
  {
    bl[j] = (first != 0) ? lo[j] : npminimum(bl[j], lo[j]);
    bh[j] = (first != 0) ? hi[j] : npmaximum(bh[j], hi[j]);
  }
}

/** The parts of house `g` taken into its box, `bl` to `bh`: whether it is one - a part of it open to a room, HOUSE_PARTS
    parts or more, wide both ways in the floor. */
static bool house_boxed(const wbc_classes_t *k, int n, int32_t g, const double *lo, const double *hi, const int32_t *part,
                        const int32_t *label, double *bl, double *bh)
{
  int opened = 0;
  int count = 0;

  for (int a = 0; (a < n) && (opened == 0); a++)
  {
    opened = ((label[a] == g) ? 1 : 0) * (((part[a] & WBC_CLASSES_OPEN) != 0) ? 1 : 0);
  }
  for (int a = 0; (a < n) && (opened != 0); a++)
  {
    if (label[a] == g)
    {
      houses_grown((count == 0) ? 1 : 0, &lo[3 * a], &hi[3 * a], bl, bh);
      count++;
    }
  }
  return (count >= HOUSE_PARTS) && ((bh[0] - bl[0]) > k->thin_eps) && ((bh[2] - bl[2]) > k->thin_eps);
}

int wbc_classes_houses(const wbc_classes_t *k, int n, const double *lo, const double *hi, const double *mid,
                       const double *hlf, const int32_t *part, int32_t *label, int32_t *low, unsigned char *link,
                       double *blo, double *bhi, int32_t *of)
{
  int nb = 0;

  houses_link(k, n, mid, hlf, part, label, low, link);
  for (int32_t g = 0; g < n; g++)
  {
    if (house_boxed(k, n, g, lo, hi, part, label, &blo[3 * nb], &bhi[3 * nb]))
    {
      of[nb] = g;
      nb++;
    }
  }
  return nb;
}
