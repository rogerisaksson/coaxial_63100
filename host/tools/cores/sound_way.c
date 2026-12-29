/** sound_way.c - a craft's states kept, and the way each of its sounds takes to the ear: when it left, from where, how it goes. */
#include "sound.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* A way is sought from where the last one told goes on to, this often: the craft at a tenth of the sound's speed at the most, a step
   takes nine tenths of what is left, and there is a ten millionth of a second; from nothing as often as it takes. */
#define SD_STEPS 2U
#define SD_AFRESH 7U
/* A hub is told turning at the least this fast, rad/s; its edgewise air this share of its speed there at the most. */
#define SD_SLOWEST 5.0
#define SD_EDGE    0.35
/* A head's shadow's treble over its bass by the angle off the ear: 1.05 + 0.95 cos(1.2 angle), a tenth at 150 degrees and
   twice toward it. */
#define SD_SHADE_MIDDLE 1.05
#define SD_SHADE_SWING  0.95
#define SD_SHADE_TURN   1.2

/** Where a craft is at a time between two of its states: the first one's row, how far on, the s between them, its pose. */
typedef struct
{
  uint32_t row;
  uint32_t next;
  double   s;
  double   step;
  double   at[3];
  double   vel[3];
  double   turn[9];
} sd_pose_t;

/** A curve through `a` and `b` a step apart, `da` and `db` its slopes over that step, `s` of the way on. */
static double sd_curve(double a, double b, double da, double db, double s)
{
  const double s2 = s * s;
  const double s3 = s2 * s;
  return ((((a * (((2.0 * s3) - (3.0 * s2)) + 1.0)) + (da * ((s3 - (2.0 * s2)) + s))) + (b * ((3.0 * s2) - (2.0 * s3)))))
         + (db * (s3 - s2));
}

/** ... and its slope there, over the step. */
static double sd_curve_slope(double a, double b, double da, double db, double s)
{
  const double s2 = s * s;
  return (((b - a) * (6.0 * (s - s2))) + (da * (((3.0 * s2) - (4.0 * s)) + 1.0))) + (db * ((3.0 * s2) - (2.0 * s)));
}

static double sd_mixed(const double *a, const double *b, uint32_t k, double s)
{
  return a[k] + ((b[k] - a[k]) * s);
}

/** The slopes of every hub's loads from the state in row `from` to the one in row `to`, a second, into row `into`'s. */
static void sd_sloped(sd_engine_t *e, uint32_t from, uint32_t to, uint32_t into)
{
  const double *a = e->states[from];
  const double *b = e->states[to];
  for (uint32_t h = 0U; h < SD_HUBS; h++)
  {
    const uint32_t of = SD_HUB + (h * SD_OF_HUB) + SD_H_THRUST;
    e->slopes[into][h][0] = (b[of] - a[of]) / (b[0] - a[0]);
    e->slopes[into][h][1] = (b[of + 1U] - a[of + 1U]) / (b[0] - a[0]);
  }
}

/** Every hub's turn at the state in row `at`: on from the one in row `last` by both their speeds. */
static void sd_turned_on(sd_engine_t *e, uint32_t last, uint32_t at)
{
  const double *a = e->states[last];
  const double *b = e->states[at];
  for (uint32_t h = 0U; h < SD_HUBS; h++)
  {
    const uint32_t of = SD_HUB + (h * SD_OF_HUB) + SD_H_OMEGA;
    e->phases[at][h] = e->phases[last][h] + (0.5 * (b[0] - a[0]) * (a[of] + b[of]));
  }
}

/** A state kept after the last: its hubs' turns on by their speeds, the loads' slopes of the one before it by both its
    neighbours, its own by the last till the next comes. */
void sd_said(sd_engine_t *e, const double *state)
{
  const uint32_t at = e->said % SD_KEPT;
  const uint32_t last = (e->said + (SD_KEPT - 1U)) % SD_KEPT;
  const uint32_t before = (e->said + (SD_KEPT - 2U)) % SD_KEPT;
  (void)memcpy(e->states[at], state, SD_STATE * sizeof(double));
  (void)memset(e->slopes[at], 0, sizeof(e->slopes[at]));
  for (uint32_t h = 0U; h < SD_HUBS; h++)
  {
    e->phases[at][h] = e->laid[h][SD_L_FIRST];
  }
  if (e->said > 0U)
  {
    sd_turned_on(e, last, at);
    sd_sloped(e, last, at, at);
  }
  if (e->said > 1U)
  {
    sd_sloped(e, before, at, last);
  }
  e->said++;
}

/** The pose at `t`: on the curve its states' places and speeds give, past the newest on at its speed. */
static void sd_posed(const sd_engine_t *e, double t, sd_pose_t *p)
{
  const uint32_t most = (e->said < SD_KEPT) ? e->said : SD_KEPT;
  uint32_t       back = 1U;
  while (((back + 1U) < most) && (e->states[(e->said - back - 1U) % SD_KEPT][0] > t))
  {
    back++;
  }
  p->row = (e->said - back - 1U) % SD_KEPT;
  p->next = (e->said - back) % SD_KEPT;
  const double *a = e->states[p->row];
  const double *b = e->states[p->next];
  p->step = b[0] - a[0];
  const double whole = (t - a[0]) / p->step;
  const double past = fmax(0.0, whole - 1.0) * p->step;
  p->s = fmin(fmax(whole, 0.0), 1.0);
  for (uint32_t k = 0U; k < 3U; k++)
  {
    const double da = a[SD_VEL + k] * p->step;
    const double db = b[SD_VEL + k] * p->step;
    p->vel[k] = sd_curve_slope(a[SD_AT + k], b[SD_AT + k], da, db, p->s) / p->step;
    p->at[k] = sd_curve(a[SD_AT + k], b[SD_AT + k], da, db, p->s) + (p->vel[k] * past);
  }
  for (uint32_t k = 0U; k < 9U; k++)
  {
    p->turn[k] = sd_mixed(&a[SD_TURN], &b[SD_TURN], k, p->s);
  }
  p->s += past / p->step;
}

/** The way from a place `spot` of the craft to `ear`, heard at `t`: `lag` s of it, near where it stands, the pose it left at in `p`, the
    unit way in the world in `n`; its length, m. */
static double sd_left(const sd_engine_t *e, double t, const double *ear, const double *spot, double *lag, sd_pose_t *p, double *n)
{
  const uint32_t steps = (e->begun == 0U) ? SD_AFRESH : SD_STEPS;
  double         far = 0.0;
  for (uint32_t step = 0U; step < steps; step++)
  {
    double d2 = 0.0;
    sd_posed(e, t - *lag, p);
    for (uint32_t k = 0U; k < 3U; k++)
    {
      const double *axis = &p->turn[k * 3U];
      n[k] = ear[k] - (p->at[k] + (((axis[0] * spot[0]) + (axis[1] * spot[1])) + (axis[2] * spot[2])));
      d2 += n[k] * n[k];
    }
    far = sqrt(d2);
    *lag = far / e->air[SD_A_C];
  }
  for (uint32_t k = 0U; k < 3U; k++)
  {
    n[k] /= far;
  }
  return far;
}

static double sd_dot(const double *a, const double *b)
{
  return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]);
}

/** Hub `h` told along a way (SD_TOLD's places), the unit way to the ear `n` in the world, `heard` the s its sound leaves in
    in a second heard. */
static void sd_hub_told(const sd_engine_t *e, uint32_t h, const sd_pose_t *p, const double *n, double heard, double *out)
{
  const double  *laid = e->laid[h];
  const uint32_t of = SD_HUB + (h * SD_OF_HUB);
  const double  *a = e->states[p->row];
  const double  *b = e->states[p->next];
  const double   s = fmin(p->s, 1.0);
  const double   da = a[of + SD_H_OMEGA] * p->step;
  const double   db = b[of + SD_H_OMEGA] * p->step;
  const double   turned = sd_curve(e->phases[p->row][h], e->phases[p->next][h], da, db, s);
  const double   goes = sd_curve_slope(e->phases[p->row][h], e->phases[p->next][h], da, db, s) / p->step;
  const double   omega = fmax(goes, SD_SLOWEST);
  const double   around = omega * laid[SD_L_RADIUS];
  double         own[3];
  double         through[3];
  double         edge2 = 0.0;
  for (uint32_t k = 0U; k < 3U; k++)
  {
    own[k] = ((p->turn[k] * n[0]) + (p->turn[3U + k] * n[1])) + (p->turn[6U + k] * n[2]);
    through[k] = sd_mixed(&a[SD_THROUGH], &b[SD_THROUGH], k, s);
  }
  for (uint32_t k = 0U; k < 3U; k++)
  {
    out[SD_T_WAY + k] = sd_dot(&laid[SD_L_AXES + (k * 3U)], own);
  }
  for (uint32_t k = 0U; k < 2U; k++)
  {
    const uint32_t f = of + SD_H_THRUST + k;
    const double   edge = fmin(fmax(sd_dot(&laid[SD_L_AXES + (k * 3U)], through), -(SD_EDGE * around)), SD_EDGE * around);
    out[SD_T_EDGE + k] = edge;
    edge2 += edge * edge;
    out[SD_T_LOAD + k] =
        sd_curve(a[f], b[f], e->slopes[p->row][h][k] * p->step, e->slopes[p->next][h][k] * p->step, s) / fmax(laid[SD_L_BLADES], 1.0);
  }
  out[SD_T_TURN] = turned + (b[of + SD_H_OMEGA] * ((p->s - s) * p->step));
  out[SD_T_RATE] = goes * heard;
  out[SD_T_OMEGA] = omega;
  out[SD_T_EVENED] = (laid[SD_L_BEAT] > 0.0) ? 1.0 : (1.0 / (1.0 + ((0.5 * edge2) / (around * around))));
  out[SD_T_GUST] = sd_mixed(&a[of], &b[of], SD_H_GUST, s);
  out[SD_T_HISS] = sd_mixed(&a[of], &b[of], SD_H_HISS, s);
  out[SD_T_GAP2] = sd_mixed(&a[of], &b[of], SD_H_GAP, s) * sd_mixed(&a[of], &b[of], SD_H_GAP, s);
  out[SD_T_PULL] = sd_mixed(&a[of], &b[of], SD_H_PULL, s);
  for (uint32_t k = 0U; k < SD_TONES; k++)
  {
    out[SD_T_TONES + k] = sd_mixed(&a[of], &b[of], SD_H_TONES + k, s);
  }
}

/** Each ear's lag behind the head's middle and its shadow's treble, a sound going `n` past a head whose right hand is
    `right`: Woodworth's way round a ball, Brown and Duda's shelf. */
static void sd_headed(const sd_engine_t *e, const double *n, const double *right, double *out)
{
  const double toward = -sd_dot(n, right);
  const double round = (e->air[SD_A_HEAD] / e->air[SD_A_C]) * e->air[SD_A_RATE];
  for (uint32_t k = 0U; k < 2U; k++)
  {
    const double side = fmin(fmax((k == 0U) ? -toward : toward, -1.0), 1.0);
    const double angle = wbc_arccos(side);
    out[SD_F_LAG + k] = round * ((side > 0.0) ? -side : (angle - (0.25 * TWO_PI)));
    out[SD_F_SHADE + k] = SD_SHADE_MIDDLE + (SD_SHADE_SWING * lm_cos_near(SD_SHADE_TURN * angle));
  }
}

/** The craft told at time `t`, `on` s after the last, along both ways to an ear at `ear` (its place, its right hand's way, its speed), as
    end `end` of a block: each hub's and its airframe's. The floor's way is the straight one to the ear's image under it. */
void sd_ways(sd_engine_t *e, uint32_t end, double t, double on, const double *ear)
{
  static const double middle[3] = {0.0, 0.0, 0.0};
  for (uint32_t w = 0U; w < SD_WAYS; w++)
  {
    const double up = (w == 0U) ? 1.0 : -1.0;
    const double at[3] = {ear[0], up * ear[1], ear[2]};
    const double goes[3] = {ear[6], up * ear[7], ear[8]};
    sd_pose_t    pose;
    double       n[3];
    for (uint32_t h = 0U; h <= e->hubs; h++)
    {
      const bool    frame = h == e->hubs;
      const uint32_t of = frame ? SD_HUBS : h;
      double        *lag = &e->lags[w][of];
      const double *spot = frame ? middle : &e->laid[h][SD_L_AT];
      *lag = fmax(0.0, *lag + ((1.0 - e->heard[w][of]) * on));
      const double  far = sd_left(e, t, at, spot, lag, &pose, n);
      const double  toward = sd_dot(pose.vel, n) / e->air[SD_A_C];
      const double  heard = (1.0 - (sd_dot(goes, n) / e->air[SD_A_C])) / (1.0 - toward);
      e->heard[w][of] = heard;
      if (frame)
      {
        const double *a = &e->states[pose.row][SD_FRAME];
        const double *b = &e->states[pose.next][SD_FRAME];
        const double  come[3] = {n[0], up * n[1], n[2]};
        double       *out = e->frame[end][w];
        out[SD_F_FAR] = far;
        for (uint32_t k = 0U; k < SD_BODY; k++)
        {
          out[SD_F_NOISE + k] = sd_mixed(a, b, 2U * k, fmin(pose.s, 1.0));
        }
        sd_headed(e, come, &ear[3], out);
        e->heard_row = (w == 0U) ? pose.row : e->heard_row; /* the noise's colour is the straight way's then */
      }
      else
      {
        double *out = e->told[end][w][h];
        sd_hub_told(e, h, &pose, n, heard, out);
        out[SD_T_FAR] = far;
        out[SD_T_GOING] = e->air[SD_A_C] * (1.0 - heard);
        out[SD_T_TOWARD] = toward;
      }
    }
  }
}
