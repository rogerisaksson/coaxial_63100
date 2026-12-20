/** wbc_classes.c - what the robot's eyes take a thing for (wbc_classes.h): machine.eyes.classes.of, its tables
    in their order and numpy's arithmetic operation for operation (wbc_np.h), over a look's boxes at once: the
    lodge's 70 things 1.1 ms of numpy a look. Portable C11, the host's alone. */
#include "wbc_classes.h"
#include "wbc_np.h"

#include <math.h>
#include <stdbool.h>

/** A look's scratch: each thing's numbers (classes.of) - its extents along the room's axes, its top and bottom, its
    long and short sides, its corners, its middle and half along each axis (houses, planar), the longest opaque piece
    under it -, the buildings' corners and labels, its words and its pairs. */
typedef struct
{
  double        *e;
  double        *top;
  double        *bottom;
  double        *lng;
  double        *shrt;
  double        *lo;
  double        *hi;
  double        *mid;
  double        *hlf;
  double        *longest;
  double        *blo;
  double        *bhi;
  int32_t       *kcode;
  int32_t       *kflags;
  int32_t       *tops;
  int32_t       *faces;
  int32_t       *name;
  int32_t       *label;
  int32_t       *low;
  int32_t       *part;
  int32_t       *of;
  unsigned char *raw;
  unsigned char *see;
  unsigned char *wood;
  unsigned char *top_;
  unsigned char *surface;
  unsigned char *wide;
  unsigned char *free_;
  unsigned char *steps;
  unsigned char *more;
  unsigned char *flight;
  unsigned char *solid;
  unsigned char *seat;
  unsigned char *framed;
  unsigned char *walled;
  unsigned char *backed;
  unsigned char *out;
  unsigned char *by;
  unsigned char *held_any;
  unsigned char *beside;
  unsigned char *within;
  unsigned char *held;
  unsigned char *rise;
  unsigned char *link;
} work_t;

/* What a box takes of the scratch: so many of each, and bytes a pair of boxes. */
#define WBC_CLASSES_DOUBLES 26U
#define WBC_CLASSES_INTS    9U
#define WBC_CLASSES_BYTES   19U
#define WBC_CLASSES_PAIRS   5U

size_t wbc_classes_scratch(int n)
{
  const size_t m = (n > 0) ? (size_t)n : 0U;

  return (m * ((WBC_CLASSES_DOUBLES * sizeof(double)) + (WBC_CLASSES_INTS * sizeof(int32_t)) + WBC_CLASSES_BYTES))
         + (WBC_CLASSES_PAIRS * m * m);
}

/** The next `count` bytes of the scratch `s`, taken. */
static unsigned char *taken_u8(unsigned char **s, size_t count)
{
  unsigned char *at = *s;

  *s = &at[count];
  return at;
}

/** The next `count` doubles of the scratch `s`, taken. */
static double *taken_f64(unsigned char **s, size_t count)
{
  unsigned char *at = *s;

  *s = &at[count * sizeof(double)];
  /* misra-deviation(11.3): byte scratch sized by wbc_classes_scratch is double-aligned before ints */
  return (double *)at;
}

/** The next `count` 32-bit ints of the scratch `s`, taken. */
static int32_t *taken_i32(unsigned char **s, size_t count)
{
  unsigned char *at = *s;

  *s = &at[count * sizeof(int32_t)];
  /* misra-deviation(11.3): byte scratch sized by wbc_classes_scratch places ints on a 4-byte boundary */
  return (int32_t *)at;
}

/** The scratch carved for `n` things: its doubles first, its ints, its bytes, its pairs. */
static void carve(work_t *w, int n, unsigned char *s)
{
  const size_t   m = (size_t)n;
  unsigned char *at = s;

  w->e = taken_f64(&at, 3U * m);
  w->top = taken_f64(&at, m);
  w->bottom = taken_f64(&at, m);
  w->lng = taken_f64(&at, m);
  w->shrt = taken_f64(&at, m);
  w->lo = taken_f64(&at, 3U * m);
  w->hi = taken_f64(&at, 3U * m);
  w->mid = taken_f64(&at, 3U * m);
  w->hlf = taken_f64(&at, 3U * m);
  w->longest = taken_f64(&at, m);
  w->blo = taken_f64(&at, 3U * m);
  w->bhi = taken_f64(&at, 3U * m);
  w->kcode = taken_i32(&at, m);
  w->kflags = taken_i32(&at, m);
  w->tops = taken_i32(&at, m);
  w->faces = taken_i32(&at, m);
  w->name = taken_i32(&at, m);
  w->label = taken_i32(&at, m);
  w->low = taken_i32(&at, m);
  w->part = taken_i32(&at, m);
  w->of = taken_i32(&at, m);
  w->raw = taken_u8(&at, m);
  w->see = taken_u8(&at, m);
  w->wood = taken_u8(&at, m);
  w->top_ = taken_u8(&at, m);
  w->surface = taken_u8(&at, m);
  w->wide = taken_u8(&at, m);
  w->free_ = taken_u8(&at, m);
  w->steps = taken_u8(&at, m);
  w->more = taken_u8(&at, m);
  w->flight = taken_u8(&at, m);
  w->solid = taken_u8(&at, m);
  w->seat = taken_u8(&at, m);
  w->framed = taken_u8(&at, m);
  w->walled = taken_u8(&at, m);
  w->backed = taken_u8(&at, m);
  w->out = taken_u8(&at, m);
  w->by = taken_u8(&at, m);
  w->held_any = taken_u8(&at, m);
  w->beside = taken_u8(&at, m * m);
  w->within = taken_u8(&at, m * m);
  w->held = taken_u8(&at, m * m);
  w->rise = taken_u8(&at, m * m);
  w->link = taken_u8(&at, m * m);
}

/** Thing `a`'s kind as its box bears it out: a door that spans no doorway is timber, a bed no bed's height
    glass. */
static void borne(const wbc_classes_t *k, const work_t *w, int a, int32_t *kc, int32_t *kf)
{
  if (((*kf & WBC_CLASSES_DOOR) != 0) && (!((w->bottom[a] <= k->over) && (w->top[a] > k->brace))))
  {
    *kc = k->timber;
    *kf = k->timber_flags;
  }
  if (((*kf & WBC_CLASSES_BED) != 0) && (!((k->bed0 <= w->top[a]) && (w->top[a] <= k->bed1))))
  {
    *kc = k->glass;
    *kf = k->glass_flags;
  }
}

/** Each thing's numbers and its kind as its box bears it out (classes.BORNE), its flags after. */
static void laid(const wbc_classes_t *k, int n, const double *c, const double *h, const double *R,
                 const double *clear, const int32_t *code, const int32_t *flags, work_t *w)
{
  for (int a = 0; a < n; a++)
  {
    const double *ca = &c[3 * a];
    const double *ha = &h[3 * a];
    const double *Ra = &R[9 * a];
    double        absR[9];
    int32_t       kc = code[a];
    int32_t       kf = flags[a];

    for (int j = 0; j < 9; j++)
    {
      absR[j] = fabs(Ra[j]);
    }
    for (int j = 0; j < 3; j++)
    {
      w->e[(3 * a) + j] = npsumof(&absR[3 * j], 1, ha, 1, 3, k->lane);
      w->lo[(3 * a) + j] = ca[j] - w->e[(3 * a) + j];
      w->hi[(3 * a) + j] = ca[j] + w->e[(3 * a) + j];
    }
    w->top[a] = ca[1] + w->e[(3 * a) + 1];
    w->bottom[a] = ca[1] - w->e[(3 * a) + 1];
    borne(k, w, a, &kc, &kf);
    w->kcode[a] = kc;
    w->kflags[a] = kf;
    w->raw[a] = ((kf & WBC_CLASSES_RAW) != 0) ? 1U : 0U;
    w->see[a] = ((kf & WBC_CLASSES_SEE) != 0) ? 1U : 0U;
    w->wood[a] = ((w->raw[a] != 0U) || ((kf & WBC_CLASSES_FURN) != 0)) ? 1U : 0U;
    w->lng[a] = 2.0 * npmaximum(ha[0], ha[2]);
    w->shrt[a] = 2.0 * npminimum(ha[0], ha[2]);
    w->surface[a] = ((w->raw[a] != 0U) && (clear[a] > 0.0)) ? 1U : 0U;
    w->wide[a] = (w->shrt[a] > k->thin_eps) ? 1U : 0U;
    w->top_[a] = ((w->wood[a] != 0U) && (clear[a] > 0.0) && (w->wide[a] != 0U) && (w->top[a] > k->flush)) ? 1U : 0U;
    for (int j = 0; j < 3; j++)
    {
      w->mid[(3 * a) + j] = 0.5 * (w->lo[(3 * a) + j] + w->hi[(3 * a) + j]);
      w->hlf[(3 * a) + j] = 0.5 * (w->hi[(3 * a) + j] - w->lo[(3 * a) + j]);
    }
    w->longest[a] = 0.0;
    w->backed[a] = 0U;
  }
}

/** Whether thing `a` may be a part of top `b`: opaque wood, no top itself, of the top's kind. */
static bool pair_of(const work_t *w, int a, int b)
{
  return (w->wood[a] != 0U) && (w->see[a] == 0U) && (w->top_[a] == 0U) && (w->top_[b] != 0U)
         && (w->kcode[a] == w->kcode[b]);
}

/** Whether thing `a`'s bottom stands at top `b`'s height: within a cell under it, no further over it than a
    step. */
static bool edge_of(const wbc_classes_t *k, const work_t *w, int a, int b)
{
  return (w->bottom[a] >= ((w->top[b] - k->cell) - k->eps)) && (w->bottom[a] <= (w->top[b] + k->over));
}

/** Whether thing `a` stands as a back at top `b`: from the top up past the lumbar, under half the brace, no
    longer than the top. */
static bool back_of(const wbc_classes_t *k, const work_t *w, int a, int b)
{
  return (w->bottom[a] <= ((w->top[b] + k->cell) + k->eps)) && (w->top[a] >= (w->top[b] + k->lumbar))
         && (w->top[a] <= k->brace_half) && (w->lng[a] <= (w->lng[b] + k->thin_eps));
}

/** Whether thing `a` is held by top `b`, their place in the pairs `ab`: on its edge, under it or a back at it;
    the top's backs told and the longest opaque piece under it kept. */
static void held_by(const wbc_classes_t *k, work_t *w, int a, int b, size_t ab, unsigned char within,
                    unsigned char beside)
{
  unsigned char pair;
  unsigned char on;
  unsigned char under;
  unsigned char backs;

  pair = pair_of(w, a, b) ? 1U : 0U;
  on = ((pair != 0U) && (beside != 0U) && edge_of(k, w, a, b)) ? 1U : 0U;
  under = ((pair != 0U) && (within != 0U) && (w->top[a] <= ((w->bottom[b] + k->cell) + k->eps))) ? 1U : 0U;
  backs = ((pair != 0U) && (beside != 0U) && back_of(k, w, a, b)) ? 1U : 0U;
  w->held[ab] = ((on != 0U) || (under != 0U) || (backs != 0U)) ? 1U : 0U;
  if (w->held[ab] != 0U)
  {
    w->held_any[a] = 1U;
  }
  if (backs != 0U)
  {
    w->backed[b] = 1U;
  }
  if ((under != 0U) && (w->surface[a] == 0U))
  {
    w->longest[b] = npmaximum(w->longest[b], w->lng[a]);
  }
}

/** The pairs: which meet a cell apart (`_beside`), which lie within another's footprint, which are held by a top -
    on its edge, under it, a back at it -, each top's backs and the longest opaque piece under it. */
static void paired(const wbc_classes_t *k, int n, const double *c, work_t *w)
{
  for (int a = 0; a < n; a++)
  {
    const double *ea = &w->e[3 * a];

    w->held_any[a] = 0U;
    for (int b = 0; b < n; b++)
    {
      const double *eb = &w->e[3 * b];
      const double  gx = fabs(c[3 * a] - c[3 * b]);
      const double  gz = fabs(c[(3 * a) + 2] - c[(3 * b) + 2]);
      const size_t  ab = ((size_t)a * (size_t)n) + (size_t)b;
      unsigned char within;
      unsigned char beside;

      within = ((a != b) && ((gx + ea[0]) <= ((eb[0] + k->cell) + k->eps))
                && ((gz + ea[2]) <= ((eb[2] + k->cell) + k->eps))) ? 1U : 0U;
      beside = ((a != b) && (gx <= (((ea[0] + eb[0]) + k->cell) + k->eps))
                && (gz <= (((ea[2] + eb[2]) + k->cell) + k->eps))) ? 1U : 0U;
      w->within[ab] = within;
      w->beside[ab] = beside;
      held_by(k, w, a, b, ab, within, beside);
    }
  }
}

/** What thing `b` beside thing `a` makes of it, their place in the pairs `ab`: a rise between two free tops a step
    apart, a frame of what is seen through, a wall of what stands opaque through the brace's height. */
static void linked(const wbc_classes_t *k, work_t *w, int a, int b, size_t ab)
{
  w->rise[ab] = ((w->beside[ab] != 0U) && (w->free_[a] != 0U) && (w->free_[b] != 0U)
                 && (fabs(w->top[a] - w->top[b]) <= k->step)) ? 1U : 0U;
  if ((w->beside[ab] != 0U) && (w->see[b] != 0U))
  {
    w->framed[a] = 1U;
  }
  if ((w->beside[ab] != 0U) && (w->see[b] == 0U) && (w->lng[b] > k->thin_eps) && (w->bottom[b] <= k->brace)
      && (w->top[b] > k->brace))
  {
    w->walled[a] = 1U;
  }
}

/** Seed per-thing surface/step flags and adjacency `rise`, `framed`, `walled`. */
static void featured_links(const wbc_classes_t *k, int n, work_t *w)
{
  for (int a = 0; a < n; a++)
  {
    w->free_[a] = ((w->surface[a] != 0U) && (w->held_any[a] == 0U)) ? 1U : 0U;
    w->solid[a] = ((w->bottom[a] <= k->flush) || (w->longest[a] >= (0.5 * w->lng[a]))) ? 1U : 0U;
    w->seat[a] = ((w->top[a] >= k->seat0) && (w->top[a] <= k->seat1)) ? 1U : 0U;
  }
  for (int a = 0; a < n; a++)
  {
    w->steps[a] = ((w->free_[a] != 0U) && (w->top[a] <= k->step)) ? 1U : 0U;
    w->framed[a] = 0U;
    w->walled[a] = 0U;
    for (int b = 0; b < n; b++)
    {
      const size_t ab = ((size_t)a * (size_t)n) + (size_t)b;

      linked(k, w, a, b, ab);
    }
  }
}

/** The tops the robot steps onto, from the lowest slab up each rise (`steps`), and what each thing's features say. */
static void featured(const wbc_classes_t *k, int n, work_t *w)
{
  int changed = 1;

  featured_links(k, n, w);
  while (changed != 0)
  {
    changed = 0;
    for (int a = 0; a < n; a++)
    {
      unsigned char more = w->steps[a];

      for (int b = 0; (b < n) && (more == 0U); b++)
      {
        const size_t ab = ((size_t)a * (size_t)n) + (size_t)b;

        more = ((w->rise[ab] != 0U) && (w->steps[b] != 0U)) ? 1U : 0U;
      }
      w->more[a] = more;
    }
    for (int a = 0; a < n; a++)
    {
      if (w->more[a] != w->steps[a])
      {
        changed = 1;
      }
      w->steps[a] = w->more[a];
    }
  }
  for (int a = 0; a < n; a++)
  {
    w->flight[a] = 0U;
    for (int b = 0; b < n; b++)
    {
      const size_t ab = ((size_t)a * (size_t)n) + (size_t)b;

      if ((w->rise[ab] != 0U) && (w->steps[b] != 0U) && (fabs(w->top[a] - w->top[b]) > k->flush))
      {
        w->flight[a] = 1U;
      }
    }
  }
}

/** classes.TOPS' first rows, what the robot stands or steps on: the first that holds, a thing where none. */
static int32_t ground_of(const wbc_classes_t *k, const work_t *w, int a)
{
  const int steps = (w->steps[a] != 0U) ? 1 : 0;
  const int solid = (w->solid[a] != 0U) ? 1 : 0;
  int32_t   out = WBC_CLASS_THING;

  if (fabs(w->top[a]) <= k->flush)
  {
    out = WBC_CLASS_FLOOR;
  }
  else if ((steps != 0) && (w->shrt[a] < k->stance) && (w->flight[a] != 0U))
  {
    out = WBC_CLASS_STAIRS;
  }
  else if ((steps != 0) && (w->shrt[a] < k->stance))
  {
    out = WBC_CLASS_STEP;
  }
  else if ((steps != 0) || ((solid != 0) && (w->shrt[a] >= k->stance) && (w->top[a] <= k->brace)))
  {
    out = WBC_CLASS_PLATFORM;
  }
  else
  {
    /* nothing to stand on: a thing */
  }
  return out;
}

/** classes.TOPS' rows after the ground's, the furniture a wide top is: the first that holds, a thing where none. */
static int32_t furniture_of(const wbc_classes_t *k, const work_t *w, int a)
{
  const double twice = 2.0 * npmaximum(w->shrt[a], k->stance);
  const int    seat = (w->seat[a] != 0U) ? 1 : 0;
  const int    backed = (w->backed[a] != 0U) ? 1 : 0;
  const int    solid = (w->solid[a] != 0U) ? 1 : 0;
  int32_t      out = WBC_CLASS_THING;

  if ((seat != 0) && (backed != 0) && (w->lng[a] >= twice))
  {
    out = WBC_CLASS_SOFA;
  }
  else if ((seat != 0) && (backed != 0))
  {
    out = WBC_CLASS_CHAIR;
  }
  else if (((w->top[a] > k->lap) && (w->top[a] <= k->brace)) || ((seat != 0) && (w->shrt[a] >= k->stance)))
  {
    out = WBC_CLASS_TABLE;
  }
  else if ((seat != 0) && (w->lng[a] >= twice))
  {
    out = WBC_CLASS_BENCH;
  }
  else if (seat != 0)
  {
    out = WBC_CLASS_STOOL;
  }
  else if ((solid != 0) && (w->top[a] > k->brace))
  {
    out = WBC_CLASS_CABINET;
  }
  else if (w->top[a] > k->brace)
  {
    out = WBC_CLASS_SHELF;
  }
  else
  {
    /* falls back to WBC_CLASS_THING */
  }
  return out;
}

/** classes.TOPS: a top's class, the first that holds. */
static int32_t top_of(const wbc_classes_t *k, const work_t *w, int a)
{
  int32_t out = ground_of(k, w, a);

  if ((out == WBC_CLASS_THING) && (w->wide[a] != 0U))
  {
    out = furniture_of(k, w, a);
  }
  return out;
}

/** classes.FACES: the class of a thing no top, the first that holds. */
static int32_t face_of(const wbc_classes_t *k, const work_t *w, int a)
{
  const int see = (w->see[a] != 0U) ? 1 : 0;
  int32_t   out = WBC_CLASS_THING;

  if (((see != 0) || ((w->framed[a] != 0U) && (w->lng[a] <= k->thin_eps))) && (w->top[a] > k->brace))
  {
    out = WBC_CLASS_WINDOW;
  }
  else if (see != 0)
  {
    out = WBC_CLASS_RAILING;
  }
  else if ((w->bottom[a] > k->overhead) && (w->shrt[a] > k->thin_eps))
  {
    out = WBC_CLASS_CEILING;
  }
  else if ((w->top[a] > k->brace) && ((w->lng[a] > k->thin_eps) || (w->walled[a] != 0U)))
  {
    out = WBC_CLASS_WALL;
  }
  else if (w->top[a] > k->brace)
  {
    out = WBC_CLASS_POST;
  }
  else
  {
    /* falls back to WBC_CLASS_THING */
  }
  return out;
}

/** A thing's part in a building (WBC_CLASSES_SHELL, WBC_CLASSES_OPEN) by its told class `cls` (one of the enum) or
    its kind's `flags`: a wall's and a window's, a door's as its look tells it. */
static int32_t housed(int32_t cls, int32_t flags)
{
  int32_t out;

  if (cls >= 0)
  {
    out = (((cls == WBC_CLASS_WALL) || (cls == WBC_CLASS_WINDOW)) ? WBC_CLASSES_SHELL : 0)
          | ((cls == WBC_CLASS_WINDOW) ? WBC_CLASSES_OPEN : 0);
  }
  else
  {
    out = flags & (WBC_CLASSES_SHELL | WBC_CLASSES_OPEN);
  }
  return out;
}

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

int wbc_classes_houses(const wbc_classes_t *k, int n, const double *lo, const double *hi, const double *mid,
                       const double *hlf, const int32_t *part, int32_t *label, int32_t *low, unsigned char *link,
                       double *blo, double *bhi, int32_t *of)
{
  int nb = 0;

  houses_link(k, n, mid, hlf, part, label, low, link);
  for (int32_t g = 0; g < n; g++)
  {
    int     opened = 0;
    int     count = 0;
    double *bl = &blo[3 * nb];
    double *bh = &bhi[3 * nb];

    for (int a = 0; (a < n) && (opened == 0); a++)
    {
      opened = ((label[a] == g) && ((part[a] & WBC_CLASSES_OPEN) != 0)) ? 1 : 0;
    }
    if (opened != 0)
    {
      for (int a = 0; a < n; a++)
      {
        if (label[a] == g)
        {
          houses_grown((count == 0) ? 1 : 0, &lo[3 * a], &hi[3 * a], bl, bh);
          count++;
        }
      }
      if ((count >= 2) && ((bh[0] - bl[0]) > k->thin_eps) && ((bh[2] - bl[2]) > k->thin_eps))
      {
        of[nb] = g;
        nb++;
      }
    }
  }
  return nb;
}

/** Whether a thing centred `ca` of half extents `ea` stands in one of the `nb` buildings' footprints, and whether
    it reaches within a cell of one. */
static void built_by(const wbc_classes_t *k, int nb, const work_t *w, const double *ca, const double *ea,
                     unsigned char *in, unsigned char *by)
{
  for (int b = 0; b < nb; b++)
  {
    const double *lo = &w->blo[3 * b];
    const double *hi = &w->bhi[3 * b];

    if ((ca[0] >= lo[0]) && (ca[0] <= hi[0]) && (ca[2] >= lo[2]) && (ca[2] <= hi[2]))
    {
      *in = 1U;
    }
    if (((ca[0] + ea[0]) >= ((lo[0] - k->cell) - k->eps)) && ((ca[0] - ea[0]) <= ((hi[0] + k->cell) + k->eps))
        && ((ca[2] + ea[2]) >= ((lo[2] - k->cell) - k->eps)) && ((ca[2] - ea[2]) <= ((hi[2] + k->cell) + k->eps)))
    {
      *by = 1U;
    }
  }
}

/** What lies by a building (classes.of's last word): outside every building, by one a floor its veranda, a platform
    its terrace, a floor apart or a platform sunk the ground. */
static void beside_built(const wbc_classes_t *k, int n, int nb, const double *c, const work_t *w, int32_t *cls)
{
  for (int a = 0; a < n; a++)
  {
    const int     is_floor = (cls[a] == WBC_CLASS_FLOOR) ? 1 : 0;
    const int     is_platform = (cls[a] == WBC_CLASS_PLATFORM) ? 1 : 0;
    unsigned char in = 0U;
    unsigned char by = 0U;

    built_by(k, nb, w, &c[3 * a], &w->e[3 * a], &in, &by);
    w->out[a] = (in == 0U) ? 1U : 0U;
    w->by[a] = ((w->out[a] != 0U) && (by != 0U)) ? 1U : 0U;
    if ((w->by[a] != 0U) && (is_floor != 0))
    {
      cls[a] = WBC_CLASS_VERANDA;
    }
    else if ((w->by[a] != 0U) && (is_platform != 0) && (w->top[a] >= (-k->flush)))
    {
      cls[a] = WBC_CLASS_TERRACE;
    }
    else if ((w->out[a] != 0U) && (((is_floor != 0) && (w->by[a] == 0U)) || ((is_platform != 0) && (w->top[a] < (-k->flush)))))
    {
      cls[a] = WBC_CLASS_GROUND;
    }
    else
    {
      /* leave existing class */
    }
  }
}

/** Assign each thing's own class, resolve whole-part hierarchy, and fill building part flags. */
static void classify_things(const wbc_classes_t *k, int n, work_t *w, int32_t *cls, int32_t *of, int32_t *whole)
{
  for (int a = 0; a < n; a++)
  {
    int32_t name = -1;
    int     found = 0;

    w->tops[a] = top_of(k, w, a);
    w->faces[a] = face_of(k, w, a);
    if (w->surface[a] != 0U)
    {
      name = w->tops[a];
    }
    if ((w->raw[a] != 0U) && (!((w->surface[a] != 0U) && (w->tops[a] != WBC_CLASS_THING))))
    {
      name = w->faces[a];
    }
    w->name[a] = name;
    whole[a] = a;
    for (int b = 0; (b < n) && (w->held_any[a] != 0U) && (found == 0); b++)
    {
      if (w->held[((size_t)a * (size_t)n) + (size_t)b] != 0U)
      {
        whole[a] = b;
        found = 1;
      }
    }
  }
  for (int a = 0; a < n; a++)
  {
    cls[a] = w->name[whole[a]];
    of[a] = w->kcode[whole[a]];
    w->part[a] = housed(cls[a], w->kflags[whole[a]]);
  }
}

int wbc_classes_of(const wbc_classes_t *k, int n, const double *c, const double *h, const double *R,
                   const double *clear, const int32_t *code, const int32_t *flags, int32_t *cls, int32_t *of,
                   int32_t *whole, unsigned char *w_)
{
  int rc = 0;

  if ((n <= 0) || (n > WBC_CLASSES_BOXES))
  {
    rc = (n == 0) ? 0 : -1;
  }
  else
  {
    work_t w;
    int    nb;

    carve(&w, n, w_);
    laid(k, n, c, h, R, clear, code, flags, &w);
    paired(k, n, c, &w);
    featured(k, n, &w);
    classify_things(k, n, &w, cls, of, whole);
    nb = wbc_classes_houses(k, n, w.lo, w.hi, w.mid, w.hlf, w.part, w.label, w.low, w.link, w.blo, w.bhi, w.of);
    if (nb > 0)
    {
      beside_built(k, n, nb, c, &w, cls);
    }
  }
  return rc;
}
