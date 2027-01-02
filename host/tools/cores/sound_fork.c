/** sound_fork.c - a blade as the fork it is. */
#include "sound.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define ONE_PI 3.141592653589793
#define TWO_PI 6.283185307179586
/* A blade's swings are two bends off the disc, one in it, and its twist. */
#define SD_TWIST 3U
/* An even beam's second and third bends over its first, clamped at one end; how much its turning stiffens either, by its square (Southwell's). */
static const double sd_bends[SD_FORKS] = {6.267, 17.55, 1.0, 1.0};
static const double sd_stiffens[SD_FORKS] = {6.5, 17.6, 0.19, 1.0};
/* How much of an even load along the blade each has: its shape's mean over its square's. */
static const double sd_shares[SD_FORKS] = {0.43, 0.25, 1.0, 1.0};
/* One over the Q of the swing in the plane, and of the twist; how much of that a stalled blade's lift gives back, till its load swings by this share. */
#define SD_IN_PLANE 0.03
/* No beat is laid over this share of the samples a second it is reckoned at. */
#define SD_FASTEST  0.4
#define SD_TWISTED  0.05
#define SD_FEEDS    0.25
#define SD_MOST     0.35
#define SD_GIVING   0.12
#define SD_STIFF    1e-3
/* How often a blade swings in its plane a turn at its work (forked.py's SWAYS): how fast that work goes is told by it. */
#define SD_A_TURN   1.5

/** Blade `b` of hub `hub`'s swings. */
static void sd_forked(sd_engine_t *e, uint32_t hub, uint32_t b, double stands, sd_fork_t *f)
{
  const double *laid = e->laid[hub];
  const double  rate = 0.5 * e->air[SD_A_RATE];
  const double  turns = (double)e->rows[SD_T_OMEGA][SD_HALF / 2U] / TWO_PI;
  const double  stalled = (double)e->rows[SD_T_STALL][SD_HALF / 2U];
  const double  still[SD_FORKS] = {laid[SD_L_FORK], laid[SD_L_FORK], laid[SD_L_SWAYS], laid[SD_L_TWISTS]};
  for (uint32_t n = 0U; n < SD_FORKS; n++)
  {
    const double own = (still[n] * sd_bends[n]) * (1.0 + (((b % 2U) == 0U) ? laid[SD_L_UNEVEN] : -laid[SD_L_UNEVEN]));
    const double hz = fmax(fmin(sqrt((own * own) + ((sd_stiffens[n] * turns) * turns)), SD_FASTEST * rate), 1.0);
    const double bend = (2.0 * laid[SD_L_GIVES] * turns) / hz;
    const double soft = laid[SD_L_YIELDS] / SD_GIVING;
    const double most = fmax(SD_MOST * soft, SD_STIFF);
    const double goes = (SD_A_TURN * turns) / fmax(laid[SD_L_SWAYS], SD_STIFF);
    const double feeds = (((SD_FEEDS * soft) * stalled) * (goes * goes)) * (1.0 - ((stands * stands) / (most * most)));
    const double damps[SD_FORKS] = {bend, bend, SD_IN_PLANE, SD_TWISTED - feeds};
    const double loads[SD_FORKS] = {-bend, -bend, laid[SD_L_MEETS], 1.0};
    const double turn = lm_tan_near((ONE_PI * hz) / rate);
    f->turn[n] = (float)turn;
    f->damp[n] = (float)damps[n];
    f->part[n] = (float)(1.0 / (1.0 + (turn * (turn + damps[n]))));
    f->takes[n] = (float)((n == SD_TWIST) ? laid[SD_L_YIELDS] : 1.0);
    f->loads[n] = (float)(sd_shares[n] * loads[n]);
  }
}

/** What the blade of `lane` adds to its load on the air along way `way` as it gives way to `struck`. */
void sd_rung_on(sd_engine_t *e, uint32_t hub, uint32_t way, uint32_t lane, const float *restrict struck, float *restrict out)
{
  sd_fork_t f;
  float    *restrict held1 = e->forks[way][lane][0];
  float    *restrict held2 = e->forks[way][lane][1];
  sd_forked(e, hub, lane - e->lane[hub], (double)sqrtf((held1[SD_TWIST] * held1[SD_TWIST]) + (held2[SD_TWIST] * held2[SD_TWIST])), &f);
  for (size_t j = 0U; j < SD_HALF; j++)
  {
    float sum = 0.0f;
    for (size_t n = 0U; n < SD_FORKS; n++)
    {
      const float over = (((f.takes[n] * struck[j]) - ((f.damp[n] + f.turn[n]) * held1[n])) - held2[n]) * f.part[n];
      const float band = held1[n] + (f.turn[n] * over);
      const float under = held2[n] + (f.turn[n] * band);
      held1[n] = band + (f.turn[n] * over);
      held2[n] = under + (f.turn[n] * band);
      sum += f.loads[n] * band;
    }
    out[j] = sum;
  }
}
