/** sound_score.c - what of a flight is played when. */
#include "sound_score.h"

#include <math.h>
#include <string.h>

/* The flight's time played: what it is off by made up in this long, s, its rate eased by this share a block, within these bounds. */
#define SD_CAUGHT_S   0.12
#define SD_RATE_EASED 0.2
#define SD_RATE_MOST  2.0
/* The craft and the ear led: an error made up in this long, s, no faster than this, m/s; a speed and a hand's way eased by this share a block; a leap that is another view, m. */
#define SD_LED_S      0.15
#define SD_HASTE_M_S  15.0
#define SD_EASED      0.2
/* A head follows what its eyes do this much later, s: they are there first, and what goes past fast is off to a side till it has come round. */
#define SD_HEAD_S     0.22
#define SD_LEAP_M     5.0
/* A block heard this far off when it was due, s: the card ran dry between; how much of a block's is the clocks' drift. */
#define SD_BROKE_S 0.03
#define SD_DRIFT   0.01
/* How many more blocks back the craft is told of as it begins than its sound takes; states no further apart than this are one flight's, s. */
#define SD_BACK   4U
#define SD_GONE_S 0.6

size_t sd_score_bytes(void)
{
  return sizeof(sd_score_t);
}

/** A score begun, silent till the page shows something of a flight it has the states of. */
void sd_score_begin(sd_score_t *s, sd_engine_t *engine, const double *laws, const double *law, const double *shed)
{
  (void)memset(s, 0, sizeof(*s));
  s->engine = engine;
  (void)memcpy(s->laws, laws, sizeof(s->laws));
  (void)memcpy(s->law, law, (size_t)engine->hubs * sizeof(s->law[0]));
  (void)memcpy(s->shed, shed, sizeof(s->shed));
  s->washed = -HUGE_VAL;
  s->shown.scene = -1.0;
  s->shown.pace = 1.0;
  s->shown.behind = SD_BEHIND_S;
  s->told[SD_TELLS_SCENE] = -1.0;
  s->rate = 1.0;
  s->right[0] = 1.0;
  for (uint32_t k = 0U; k < SD_SCENES; k++)
  {
    s->scene[k] = -HUGE_VAL;
  }
}

static double sd_block_s(const sd_score_t *s)
{
  return (double)SD_BLOCK / s->engine->air[SD_A_RATE];
}

/** Where the flight of `scene` is kept, SD_SCENES where there is none. */
static uint32_t sd_flight(const sd_score_t *s, double scene)
{
  uint32_t of = SD_SCENES;
  for (uint32_t k = 0U; k < SD_SCENES; k++)
  {
    of = (s->scene[k] == scene) ? k : of;
  }
  return of;
}

/** Where the flight begun longest ago is, one never begun before all. */
static uint32_t sd_oldest(const sd_score_t *s)
{
  uint32_t of = 0U;
  for (uint32_t k = 1U; k < SD_SCENES; k++)
  {
    of = (s->begun[k] < s->begun[of]) ? k : of;
  }
  return of;
}

/** The place of flight `of`'s state `back` of the last one's, 1 the last itself. */
static uint32_t sd_back(const sd_score_t *s, uint32_t of, uint32_t back)
{
  return (s->said[of] - back) % SD_STATES;
}

/** A state of `scene` kept with that one's as its craft sounds then. */
void sd_score_state(sd_score_t *s, double scene, const double *raw)
{
  uint32_t     of = sd_flight(s, scene);
  const double gone = (of < SD_SCENES) ? (raw[0] - s->rows[of][sd_back(s, of, 1U)][0]) : 0.0;
  if ((gone <= 0.0) || (gone >= SD_GONE_S))
  {
    of = (of < SD_SCENES) ? of : sd_oldest(s);
    s->scenes++;
    s->begun[of] = s->scenes;
    s->scene[of] = scene;
    s->said[of] = 0U;
    s->passed[of][0] = 0.0;
    s->passed[of][1] = 0.0;
  }
  sd_voiced(s, raw, s->rows[of][s->said[of] % SD_STATES]);
  s->said[of]++;
}

/** The passes of flight `of` nobody told of, after the last told on to `from`. */
static void sd_bridged(sd_score_t *s, uint32_t of, double from, const double *bears)
{
  const double   was = s->passed[of][1];
  const uint32_t gone = (uint32_t)fmin(from - was, (double)SD_PASSES - 1.0);
  const float   *a = s->bears[of][(uint64_t)was % SD_PASSES];
  float          last[SD_LIMBS];
  (void)memcpy(last, a, sizeof(last));
  for (uint32_t n = 1U; n <= gone; n++)
  {
    const uint32_t denom = gone + 1U;
    const float    part = (float)n / (float)denom;
    float      *row = s->bears[of][((uint64_t)from - gone + n) % SD_PASSES];
    for (uint32_t k = 0U; k < SD_LIMBS; k++)
    {
      row[k] = last[k] + (((float)bears[k] - last[k]) * part);
    }
  }
}

/** Flight `of` told on by passes from after `from`. */
static void sd_passed_on(sd_score_t *s, uint32_t of, double from, const double *bears)
{
  if (s->said[of] <= 1U)
  {
    s->passed[of][0] = from + 1.0;
  }
  else if (from > s->passed[of][1])
  {
    sd_bridged(s, of, from, bears);
  }
  else
  {
    /* told on from the last. */
  }
}

/** What the limbs bear in the flight of `scene`: `passes` rows, the last at its time `last`. */
void sd_score_bears(sd_score_t *s, double scene, double last, uint32_t passes, const double *bears)
{
  const uint32_t of = sd_flight(s, scene);
  if ((of < SD_SCENES) && (passes > 0U))
  {
    const double to = floor((last * SD_PASS_HZ) + 0.5);
    const double from = fmax(0.0, to - (double)passes);
    sd_passed_on(s, of, from, bears);
    s->passed[of][1] = to;
    for (uint32_t n = 0U; n < passes; n++)
    {
      float *row = s->bears[of][((uint64_t)from + n + 1U) % SD_PASSES];
      for (uint32_t k = 0U; k < SD_LIMBS; k++)
      {
        row[k] = (float)bears[(n * SD_LIMBS) + k];
      }
    }
  }
}

/** What the limbs bear at each sample of a block to its time `to`: a cubic spline by four passes. */
static void sd_borne(sd_score_t *s, uint32_t of, double to)
{
  const double from = s->borne;
  const double most = s->passed[of][1] - 2.0;
  const double least = fmin(fmax(s->passed[of][0], s->passed[of][1] - ((double)SD_PASSES - 1.0)) + 1.0, most);
  for (uint32_t i = 0U; i < SD_BLOCK; i++)
  {
    const double at = (from + ((to - from) * ((double)(i + 1U) / (double)SD_BLOCK))) * SD_PASS_HZ;
    const double pass = fmax(1.0, fmin(fmax(at, least), most));
    const double whole = floor(pass);
    const double frac = pass - whole;
    const float  x = (float)frac;
    const float  y = 1.0f - x;
    const float  part[4] = {((y * y) * y) / 6.0f, ((((3.0f * x) - 6.0f) * (x * x)) + 4.0f) / 6.0f,
                            ((((3.0f * y) - 6.0f) * (y * y)) + 4.0f) / 6.0f, ((x * x) * x) / 6.0f};
    float       *out = s->engine->borne[i];
    (void)memset(out, 0, SD_LIMBS * sizeof(float));
    for (uint32_t n = 0U; n < 4U; n++)
    {
      const float *row = s->bears[of][((uint64_t)whole + n - 1U) % SD_PASSES];
      for (uint32_t k = 0U; k < SD_LIMBS; k++)
      {
        out[k] += part[n] * row[k];
      }
    }
  }
  s->borne = to;
}

void sd_score_frame(sd_score_t *s, const double *frame)
{
  sd_showed(&s->shown, frame);
}

/** The state of flight `of` at its time `t` into `row`. */
static void sd_flown(const sd_score_t *s, uint32_t of, double t, double *row)
{
  const uint32_t most = (s->said[of] < SD_STATES) ? s->said[of] : SD_STATES;
  const double  *last = s->rows[of][sd_back(s, of, 1U)];
  const double   on = t - last[0];
  if ((on >= 0.0) || (most <= 1U))
  {
    (void)memcpy(row, last, SD_STATE * sizeof(double));
    row[0] = t;
    for (uint32_t k = 0U; k < 3U; k++)
    {
      row[SD_AT + k] += last[SD_VEL + k] * on;
    }
  }
  else
  {
    uint32_t back = 2U;
    while ((back < most) && (s->rows[of][sd_back(s, of, back)][0] > t))
    {
      back++;
    }
    const double *a = s->rows[of][sd_back(s, of, back)];
    const double *b = s->rows[of][sd_back(s, of, back - 1U)];
    const double  span = b[0] - a[0];
    const double  part = (span > 0.0) ? fmax(0.0, (t - a[0]) / span) : 0.0;
    for (uint32_t k = 0U; k < SD_STATE; k++)
    {
      row[k] = a[k] + ((b[k] - a[k]) * part);
    }
    row[SD_ABOUT + SD_B_SKIN] = (b[SD_ABOUT + SD_B_SCRUBS] > 0.0) ? b[SD_ABOUT + SD_B_SKIN] : a[SD_ABOUT + SD_B_SKIN]; /* what rubs, no mean of two */
  }
}

/** What befell flight `of` since it was last told that to its time `t`, whole and once, into the state `row`. */
static void sd_befell(sd_score_t *s, uint32_t of, double t, double *row)
{
  const uint32_t most = (s->said[of] < SD_STATES) ? s->said[of] : SD_STATES;
  double         falls = 0.0;
  double         loose = 0.0;
  for (uint32_t back = 1U; back <= most; back++)
  {
    const double *one = s->rows[of][sd_back(s, of, back)];
    const bool    since = (bool)((int)(one[0] > s->befell) & (int)(one[0] <= t));
    falls = fmax(falls, since ? one[SD_ABOUT + SD_B_FALLS] : 0.0);
    loose = fmax(loose, since ? one[SD_ABOUT + SD_B_LOOSE] : 0.0);
  }
  row[SD_ABOUT + SD_B_FALLS] = falls;
  row[SD_ABOUT + SD_B_LOOSE] = loose;
  s->befell = t;
}

/** A block of `seconds` on toward `place`, which goes at `speed`. */
static void sd_led(sd_led_t *led, const double *place, const double *speed, double seconds)
{
  double off[3];
  double far2 = 0.0;
  for (uint32_t k = 0U; k < 3U; k++)
  {
    off[k] = (place[k] - led->place[k]) / SD_LED_S;
    far2 += off[k] * off[k];
  }
  const double most = fmax(1.0, sqrt(far2) / SD_HASTE_M_S);
  for (uint32_t k = 0U; k < 3U; k++)
  {
    const double goes = led->speed[k] + (((speed[k] + (off[k] / most)) - led->speed[k]) * SD_EASED);
    led->place[k] += (0.5 * (led->speed[k] + goes)) * seconds;
    led->speed[k] = goes;
  }
}

/** The engine told the craft at `at`: the state `row`, where the craft is led to. */
static void sd_told(sd_score_t *s, double *row, double at)
{
  row[0] = at;
  (void)memcpy(&row[SD_AT], s->craft.place, sizeof(s->craft.place));
  (void)memcpy(&row[SD_VEL], s->craft.speed, sizeof(s->craft.speed));
  sd_said(s->engine, row);
}

/** The craft put where the state `row` has it, its speed by the page's `rate`. */
static void sd_put(sd_led_t *led, const double *row, double rate)
{
  for (uint32_t k = 0U; k < 3U; k++)
  {
    led->place[k] = row[SD_AT + k];
    led->speed[k] = row[SD_VEL + k] * rate;
  }
}

/** What is seen in `view` taken up from nothing at `wall`. */
static void sd_taken_up(sd_score_t *s, const sd_view_t *view, uint32_t of, double wall)
{
  const double block = sd_block_s(s);
  const double on = block / (double)SD_STRETCHES;
  double       row[SD_STATE];
  double       far2 = 0.0;
  s->told[SD_TELLS_SCENE] = view->scene;
  s->told[SD_TELLS_T] = view->t;
  s->rate = view->rate;
  s->base = wall;
  s->now = 0.0;
  (void)memcpy(s->ear.place, view->place, sizeof(s->ear.place));
  (void)memcpy(s->ear.speed, view->speed, sizeof(s->ear.speed));
  (void)memcpy(s->right, view->right, sizeof(s->right));
  s->borne = view->t - ((s->rate * block) / (double)SD_STRETCHES);
  s->befell = view->t; /* what befell it before is past */
  sd_cut(s->engine);
  sd_flown(s, of, view->t, row);
  for (uint32_t k = 0U; k < 3U; k++)
  {
    far2 += (row[SD_AT + k] - view->place[k]) * (row[SD_AT + k] - view->place[k]);
  }
  for (uint32_t back = (uint32_t)ceil((sqrt(far2) / s->engine->air[SD_A_C]) / block) + SD_BACK; back > 0U; back--)
  {
    sd_flown(s, of, view->t - ((s->rate * (double)back) * block), row);
    sd_befell(s, of, view->t, row);
    sd_put(&s->craft, row, s->rate);
    sd_told(s, row, on - (((double)back - 1.0) * block));
  }
}

/** The flight's time, the craft and the ear a block on, after what is seen in `view`. */
static void sd_goes_on(sd_score_t *s, const sd_view_t *view, uint32_t of)
{
  const double  block = sd_block_s(s);
  const double *place = (view != NULL) ? view->place : s->ear.place;
  const double *speed = (view != NULL) ? view->speed : s->ear.speed;
  const double *right = (view != NULL) ? view->right : s->right;
  const double  want = (view != NULL) ? (view->rate + (((view->t - s->told[SD_TELLS_T]) - (view->rate * block)) / SD_CAUGHT_S)) : s->rate;
  const double  was[3] = {s->ear.place[0], s->ear.place[1], s->ear.place[2]};
  const double  went[3] = {s->ear.speed[0], s->ear.speed[1], s->ear.speed[2]};
  double        row[SD_STATE];
  double        goes[3];
  double        whole = 0.0;
  s->rate += (fmin(SD_RATE_MOST, fmax(0.0, want)) - s->rate) * SD_RATE_EASED;
  s->told[SD_TELLS_T] += s->rate * block;
  sd_flown(s, of, s->told[SD_TELLS_T], row);
  sd_befell(s, of, s->told[SD_TELLS_T], row);
  for (uint32_t k = 0U; k < 3U; k++)
  {
    goes[k] = row[SD_VEL + k] * s->rate;
  }
  sd_led(&s->craft, &row[SD_AT], goes, block);
  sd_told(s, row, (s->now + block) + (block / (double)SD_STRETCHES));
  if (s->engine->ground.there)
  {
    sd_borne(s, of, s->told[SD_TELLS_T] - ((s->rate * block) / (double)SD_STRETCHES)); /* the state told is a stretch past the block */
  }
  sd_led(&s->ear, (view != NULL) ? place : was, (view != NULL) ? speed : went, block);
  for (uint32_t k = 0U; k < 3U; k++)
  {
    s->right[k] += (right[k] - s->right[k]) * fmin(1.0, block / SD_HEAD_S);
    whole += s->right[k] * s->right[k];
  }
  whole = (whole > 0.0) ? sqrt(whole) : 1.0;
  for (uint32_t k = 0U; k < 3U; k++)
  {
    s->right[k] /= whole;
  }
}

/** An ear as the engine takes it: its place, its right hand's way, its speed. */
static void sd_ear_told(const sd_score_t *s, double *ear)
{
  (void)memcpy(&ear[0], s->ear.place, sizeof(s->ear.place));
  (void)memcpy(&ear[3], s->right, sizeof(s->right));
  (void)memcpy(&ear[6], s->ear.speed, sizeof(s->ear.speed));
}

/** What is heard as it is gone on with, or faded: how loud, dB. */
static double sd_played(sd_score_t *s, const sd_view_t *view, bool goes_on, float *out)
{
  const double   block = sd_block_s(s);
  const uint32_t of = sd_flight(s, s->told[SD_TELLS_SCENE]);
  double         ears[18];
  sd_ear_told(s, &ears[0]);
  sd_goes_on(s, goes_on ? view : NULL, of);
  sd_ear_told(s, &ears[9]);
  const double loud = sd_block(s->engine, s->now, s->now + block, ears, goes_on ? 1.0 : 0.0, out);
  s->now += block;
  s->told[SD_TELLS_STAGE] = goes_on ? SD_HEARS : SD_SILENT;
  return loud;
}

/** The next block into `out`, heard from `wall` on, `ahead` s from now, where it is `on`. */
double sd_score_block(sd_score_t *s, double wall, double on, double ahead, float *out)
{
  const double block = sd_block_s(s);
  sd_view_t    view;
  bool         seen = (on != 0.0) && sd_seen(&s->shown, (wall + block) - s->shown.behind, wall - ahead, &view);
  double       astray = (wall - s->base) - s->now;
  double       loud = -1.0;
  if (seen)
  {
    const uint32_t of = sd_flight(s, view.scene);
    seen = (of < SD_SCENES) && (s->said[of] >= SD_FEWEST);
  }
  /* the stage: what is played goes on, but where the card ran dry - it is broken off already -; out of silence what is seen
     is taken up */
  const uint32_t playing = sd_flight(s, s->told[SD_TELLS_SCENE]);
  const bool     goes_on = (s->told[SD_TELLS_STAGE] == SD_HEARS) && !(fabs(astray) > SD_BROKE_S)
                           && (playing < SD_SCENES) && (s->said[playing] > 0U);
  const bool begins = !goes_on && seen;
  if (begins)
  {
    sd_taken_up(s, &view, sd_flight(s, view.scene), wall);
    astray = 0.0;
  }
  s->told[SD_TELLS_STAGE] = (goes_on || begins) ? SD_HEARS : SD_SILENT;
  if (goes_on || begins)
  {
    double leap2 = 0.0;
    for (uint32_t k = 0U; seen && (k < 3U); k++)
    {
      leap2 += (view.place[k] - s->ear.place[k]) * (view.place[k] - s->ear.place[k]);
    }
    s->base += astray * SD_DRIFT;
    loud = sd_played(s, &view, seen && (view.scene == s->told[SD_TELLS_SCENE]) && (leap2 < (SD_LEAP_M * SD_LEAP_M)), out);
  }
  else
  {
    (void)memset(out, 0, 2U * SD_BLOCK * sizeof(float));
  }
  return loud;
}
