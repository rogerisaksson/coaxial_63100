/** sound_shown.c - what a page shows when, off its frames: between two the way from one to the next, past the last on at the page's pace. */
#include "sound_score.h"

#include <math.h>
#include <string.h>

/* A page that has shown nothing for this long stands still, s; so does one whose flight's time went slower than the least pace over this
   long, s; the pace is read over a run of frames so long, s; its bounds. */
#define SD_STILL_S 0.6
#define SD_STOOD_S 0.4
#define SD_RUN_S   0.45
#define SD_CRAWLS  0.2
#define SD_RACES   1.5
/* How much later than its picture the craft is heard (SD_BEHIND_S), more by a share of how long a frame stands: midway between what goes
   unnoticed at thirty frames a second, what a terminal takes to draw one in it; at six a frame is seen half its time after its own. */
#define SD_STANDING 0.2
/* An ear so fast between two pictures has been cut, m/s. */
#define SD_CUT_M_S 40.0

/** The run a pace is read over, begun anew where the page showed nothing for a while or another scene, else let go of what is past it but
    for the last. */
static void sd_run(sd_shown_t *s, double seen, double scene)
{
  const double gone = (s->runs > 0U) ? (seen - s->run[s->runs - 1U][0]) : 0.0;
  uint32_t     past = 0U;
  if ((scene != s->scene) || (gone <= 0.0) || (gone >= SD_STILL_S))
  {
    past = s->runs;
  }
  else
  {
    while (((past + 1U) < s->runs) && ((seen - s->run[past + 1U][0]) > SD_RUN_S))
    {
      past++;
    }
  }
  s->runs -= past;
  (void)memmove(s->run[0], s->run[past], (size_t)s->runs * sizeof(s->run[0]));
}

/* The pace the craft's time is shown at, by the run of frames kept: none while it stands. */
static void sd_paced(double seen, sd_shown_t *s, double t)
{
  const double over = seen - s->run[0][0];
  const double pace = (t - s->run[0][1]) / over;
  const bool   goes = pace >= SD_CRAWLS;
  if (goes)
  {
    s->pace = fmin(SD_RACES, pace);
    s->apart = over / (double)s->runs;
    s->behind = SD_BEHIND_S + (SD_STANDING * s->apart);
  }
  /* slower than the least pace for long enough, and till it goes again, it stands: its run begins anew */
  s->stands = !goes && (s->stands || (over > SD_STOOD_S));
  s->runs = s->stands ? 0U : s->runs;
}

/** A frame told. */
void sd_showed(sd_shown_t *s, const double *frame)
{
  const double seen = frame[SD_S_SEEN];
  const double t = frame[SD_S_T];
  if (s->shown == SD_FRAMES)
  {
    s->shown--;
    (void)memmove(s->frames[0], s->frames[1], (size_t)s->shown * sizeof(s->frames[0]));
  }
  (void)memcpy(s->frames[s->shown], frame, sizeof(s->frames[0]));
  s->shown++;
  sd_run(s, seen, frame[SD_S_SCENE]);
  s->scene = frame[SD_S_SCENE];
  if (s->runs > 0U)
  {
    sd_paced(seen, s, t);
  }
  if (s->runs == SD_RUN)
  {
    s->runs--;
    (void)memmove(s->run[0], s->run[1], (size_t)s->runs * sizeof(s->run[0]));
  }
  s->run[s->runs][0] = seen;
  s->run[s->runs][1] = t;
  s->runs++;
}

/** What is seen at `wall` on the way from the frame `a` to the one after it, `b`, or on past that at the page's `pace`. */
static void sd_between(const double *a, const double *b, double wall, double pace, sd_view_t *view)
{
  const double over = b[SD_S_SEEN] - a[SD_S_SEEN];
  const double on = wall - b[SD_S_SEEN];
  double       fast = 0.0;
  view->scene = b[SD_S_SCENE];
  view->rate = ((over > 0.0) && (on <= 0.0)) ? fmin(SD_RACES, fmax(0.0, (b[SD_S_T] - a[SD_S_T]) / over)) : pace;
  for (uint32_t k = 0U; k < 3U; k++)
  {
    view->speed[k] = (over > 0.0) ? ((b[SD_S_PLACE + k] - a[SD_S_PLACE + k]) / over) : 0.0;
    fast += view->speed[k] * view->speed[k];
  }
  for (uint32_t k = 0U; k < 3U; k++)
  {
    view->speed[k] = (fast < (SD_CUT_M_S * SD_CUT_M_S)) ? view->speed[k] : 0.0;
    view->place[k] = b[SD_S_PLACE + k] + (view->speed[k] * on);
    view->right[k] = b[SD_S_RIGHT + k];
  }
  view->t = b[SD_S_T] + (view->rate * on);
}

/** Where the frames of `scene` are among those kept, in the order they are seen, into `of`: how many. */
static uint32_t sd_of_scene(const sd_shown_t *s, double scene, uint32_t *of)
{
  uint32_t n = 0U;
  for (uint32_t k = 0U; k < s->shown; k++)
  {
    of[n] = k;
    n += (s->frames[k][SD_S_SCENE] == scene) ? 1U : 0U;
  }
  return n;
}

/** What is to be seen at `wall` as `now` tells, into `view`; false where the page stands still or has shown nothing. */
bool sd_seen(const sd_shown_t *s, double wall, double now, sd_view_t *view)
{
  uint32_t due = 0U;
  while (((due + 1U) < s->shown) && (s->frames[due + 1U][SD_S_SEEN] <= wall))
  {
    due++;
  }
  const bool seen = (s->shown > 0U) && !s->stands && ((wall - s->frames[due][SD_S_SEEN]) <= SD_STILL_S);
  if (seen)
  {
    uint32_t       of[SD_FRAMES];
    const uint32_t last = sd_of_scene(s, s->frames[due][SD_S_SCENE], of) - 1U;
    uint32_t       next = (last > 0U) ? 1U : 0U; /* the first of its scene past `wall` that has one before it, else the last */
    while ((next < last) && (s->frames[of[next]][SD_S_SEEN] <= wall))
    {
      next++;
    }
    const double *b = s->frames[of[next]];
    const double *a = s->frames[of[(next > 0U) ? (next - 1U) : 0U]];
    const double  overdue = fmax(0.0, (now - s->frames[of[last]][SD_S_SEEN]) - s->apart); /* no later picture yet, a frame's time past the last */
    sd_between(a, b, fmax(fmin(wall, b[SD_S_SEEN]), wall - overdue), s->pace, view);
  }
  return seen;
}
