/** sound_law.c - what a craft sounds like by what it does: each hub's hiss, hump, unrest and tones off its speed, its loads and its air. */
#include "sound_score.h"

#include <math.h>
#include <string.h>

#include "sound_libm.h"

#define TWO_PI 6.283185307179586
/* Which of a motor's tones is its cogging's. */
#define SD_COGGED (SD_MOTOR - 1U)
/* Under this many amps its board has let it go, and it runs down quietly: swept down with that, its cogging grew as a rotor stopped. */
#define SD_COGS_A 0.1
/* Under this there is no cloth. */
#define SD_BARE 1e-30
/* The most tops of the ground a sample, a share, a slide knocks at: more of them are one hiss. */
#define SD_TOPS_MOST 0.5
/* How narrow a wind's speed has to lie for a hollow to sing by it. */
#define SD_SINGS 1.5

/** Where a rotor's air stands: its wash now, the one its thrust holds in the end, m/s along that thrust. */
typedef struct
{
  double now;
  double held;
} sd_wash_t;

/** How a rotor's blades stand to their path: the mean lift coefficient their thrust is, what they come to before their wash has, how much
    more they carry then, how fast they meet the air at seven tenths out, m/s. */
typedef struct
{
  double lift;
  double surged;
  double more;
  double meets;
} sd_stand_t;

static double sd_within(double x, double least, double most)
{
  return fmin(most, fmax(least, x));
}

/** A rotor's `wash` `seconds` on under the thrust that would hold it at `held`: the air is a mass, pitch pulled up is not.
    dv/dt = k (held |held| - v |v|), whole: slowed to a stand where it goes the other way, then on toward what is held. */
static double sd_washed(double wash, double held, double k, double seconds)
{
  const double h = fmax(fabs(held), SD_NO_WASH);
  const double way = copysign(1.0, held);
  const double v = way * wash;
  const double against = wbc_arctan(fmax(0.0, -v) / h);
  const double turning = (k * h) * seconds;
  const double near = wbc_tanh(fmax(0.0, turning - against));
  const double from = fmax(0.0, v);
  const double back = h * lm_tan_near(fmin(0.0, turning - against));
  return way * ((v < 0.0) && (turning < against) ? back : ((h * (from + (h * near))) / (h + (from * near))));
}

/** The wash of a rotor of law `of` now and in the end, under `thrust`, `gone` s after the last: late where it is told so, and not another
    flight's. */
static sd_wash_t sd_blown(const sd_score_t *s, const double *of, double thrust, double gone, double *kept)
{
  sd_wash_t wash;
  wash.held = copysign(sqrt(fabs(thrust) * of[SD_W_WASH]), thrust);
  wash.now = ((of[SD_W_LATE] > 0.0) && (gone > 0.0) && (gone < s->laws[SD_G_APART]))
                 ? sd_washed(*kept, wash.held, s->laws[SD_G_WASH_TURN] / of[SD_W_RADIUS], gone)
                 : wash.held;
  *kept = wash.now;
  return wash;
}

static sd_stand_t sd_stood(const double *laws, const double *of, double omega, double thrust, const sd_wash_t *wash)
{
  const double tip = fmax(fabs(omega * of[SD_W_REACH]), 1.0);
  sd_stand_t   stand;
  stand.meets = SD_OUT * fabs(omega * of[SD_W_REACH]);
  stand.lift = fmax(laws[SD_G_LEAST], (of[SD_W_LIFT] * fabs(thrust)) / (tip * tip));
  const double late = ((wash->held - wash->now) * copysign(1.0, thrust)) / fmax(stand.meets, 1.0);
  stand.surged = fmin(fmax(laws[SD_G_SURGE], stand.lift), fmax(laws[SD_G_LEAST], stand.lift + (laws[SD_G_SLOPE] * late)));
  stand.more = fmin(laws[SD_G_SURGES], stand.surged / stand.lift);
  return stand;
}

/** How far a rotor sinks into its own `wash`, a share: whole as it comes down at that one's speed, none as it stands or climbs. */
static double sd_sunk(double wash, double along)
{
  return fmax(0.0, 1.0 - fabs(((-along * copysign(1.0, wash)) / fmax(fabs(wash), SD_CALM)) - 1.0));
}

/** What of a blade's hiss is there, a share, as it meets the air at `meets` under `lift`: its flow is torn at its edge, or smooth and still. */
static double sd_tripped(const double *laws, const double *of, double meets, double lift)
{
  const double smooth = (laws[SD_G_TRIPS] * wbc_exp(-lift / laws[SD_G_TRIPPED])) / (fmax(meets, SD_CALM) * of[SD_W_CHORD]);
  const double square = smooth * smooth;
  return 1.0 / (1.0 + (square * square));
}

/** The hiss of a hub into its state `out`: Pegg's law by its tips' speed and its lift, louder and lower where its blades stall. */
static void sd_hisses(const double *laws, const double *of, const sd_stand_t *stand, double omega, double thrust, double *out)
{
  const double tip = fmax(fabs(omega * of[SD_W_REACH]), 1.0);
  const double part = sd_within((stand->surged - of[SD_W_STALLS]) / laws[SD_G_STALL_SPAN], 0.0, 1.0);
  const double stalled = (part * part) * (3.0 - (2.0 * part));
  const double lift = sd_within((of[SD_W_LIFT] * fabs(stand->more * thrust)) / (tip * tip), laws[SD_G_LEAST], laws[SD_G_MOST]);
  out[SD_H_HISS] = (((of[SD_W_HISS] * ((tip * tip) * tip)) * sqrt(lift)) * wbc_exp(laws[SD_G_STALL] * stalled)) * sd_tripped(laws, of, stand->meets, lift);
  out[SD_H_STALL] = stalled;
  out[SD_H_HUMP] = (of[SD_W_HUMP] * stand->meets) * (1.0 - ((1.0 - laws[SD_G_STALL_HUMP]) * stalled));
}

/** A wing of film, that is told so by its law `of`: its creases buckle by the work it does, `watt`, and hiss; slack, it flutters at its chord's Strouhal
    number, its camber by its load and its load's swing by that. */
static void sd_rustles(const double *laws, const double *of, const sd_stand_t *stand, double watt, double *out)
{
  out[SD_H_HISS] = of[SD_W_FILM] * sqrt(fabs(watt));
  out[SD_H_HUMP] = of[SD_W_CREASE];
  out[SD_H_GUST] = laws[SD_G_FLUTTER];
  out[SD_H_GUSTS] = of[SD_W_FLAPS] * stand->meets;
}

/** What its blades pass once a turn, into its state `out`: a body under them, and the vortex of the blade before, as near as the wash has
    left it: in a wash that changes, or that they sink into, it is no even screw they pass over. */
static void sd_passes(const double *laws, const double *of, const sd_stand_t *stand, const sd_wash_t *wash, double omega, double along, double *out)
{
  const double change = (wash->held - wash->now) / fmax(fmax(fabs(wash->held), fabs(wash->now)), laws[SD_G_WASH_LEAST]);
  const double torn = fmin(1.0, wbc_hypot(change, sd_sunk(wash->now, along)));
  const double each = TWO_PI / (of[SD_W_BLADES] * fmax(fabs(omega), laws[SD_G_SLOW]));
  const double miss = (laws[SD_G_CORE] * of[SD_W_CHORD]) + (fabs(wash->now + along) * each);
  const double pull = of[SD_W_PULL] / sqrt(fmax(stand->surged, laws[SD_G_PULLED]));
  out[SD_H_GAP] = of[SD_W_GAP] + ((miss - of[SD_W_GAP]) * torn);
  out[SD_H_PULL] = pull * (1.0 - torn);
  out[SD_H_SLAP] = ((0.5 * of[SD_W_CHORD]) / miss) * torn;
}

/** How much of a rotor's wash the ground `up` m under it gives it back, of what it does as that stands on it: a half a `radius` up. */
static double sd_grounds(double up, double radius)
{
  return wbc_exp(-(SD_LN_2 * fmax(up, 0.0)) / radius);
}

/** What of a tone of `hz` the cloth about a hub of law `of` lets out, a share: a thin sheet between air and air gives way by its weight, and the
    air goes through it by its threads - two ways beside each other. */
static double sd_let_out(const double *of, double hz)
{
  const double heavy = of[SD_W_HEAVY] * hz;
  const double dense = of[SD_W_DENSE];
  const double both = fmax((heavy * heavy) + (dense * dense), SD_BARE);
  return 1.0 / wbc_hypot(1.0 + ((dense * (heavy * heavy)) / both), (heavy * (dense * dense)) / both);
}

/** The motor's tones and the gear's of `order` a turn, `on` of that, into `tones`: a force wave by its rate and its winding's flux beside its magnets',
    its cogging, the last, by its pull where that is told; each let go near half the samples a second, and all as the motor comes to a stand; a gear by what it
    carries; each as the cloth over them lets it out. */
static void sd_sounded(const double *laws, const double *of, const double *hub, double order, double on, double *tones)
{
  const double w = fabs(hub[SD_D_OMEGA] * of[SD_W_TURNS]);
  const double loud = (of[SD_W_MOTOR] * w) * wbc_hypot(1.0, of[SD_W_DRIVEN] * hub[SD_D_AMPS]);
  const double turns = fmin(1.0, w / laws[SD_G_SLOW]);
  double       clear[SD_MOTOR];
  const double gear = of[SD_W_GEAR] * wbc_power(fabs(hub[SD_D_WATT]) / 1e3, laws[SD_G_GEAR]);
  for (uint32_t k = 0U; k < SD_MOTOR; k++)
  {
    const double hz = ((laws[SD_G_TIMES + k] * of[SD_W_PAIRS]) * w) / (TWO_PI * laws[SD_G_RATE]);
    const double kept = sd_within((laws[SD_G_GONE] - hz) / (laws[SD_G_GONE] - laws[SD_G_GOES]), 0.0, 1.0);
    clear[k] = (kept * turns) * sd_let_out(of, hz * laws[SD_G_RATE]);
    tones[k] = (loud * laws[SD_G_SHARES + k]) * clear[k];
  }
  if (of[SD_W_COGS] > 0.0)
  {
    const double hz = ((laws[SD_G_TIMES + SD_COGGED] * of[SD_W_PAIRS]) * w) / TWO_PI;
    const double held = fmin(1.0, fabs(hub[SD_D_AMPS]) / SD_COGS_A);
    tones[SD_COGGED] = ((of[SD_W_COGS] / wbc_hypot(1.0, hz / of[SD_W_COG_HZ])) * held) * clear[SD_COGGED];
  }
  const double mesh = (order * fabs(hub[SD_D_OMEGA])) / TWO_PI;
  tones[SD_MOTOR] = (gear * on) * sd_let_out(of, mesh);
  tones[SD_MOTOR + 1U] = ((gear * laws[SD_G_SECOND]) * on) * sd_let_out(of, 2.0 * mesh);
}

/** How high over the ground a hub's middle is in the state `raw`, m: upside down it is the disc that is the nearest. */
static double sd_up(const double *raw, const double *at)
{
  const double *up = &raw[SD_TURN + 3U];
  return fmax(0.0, raw[SD_AT + 1U] + (((up[0] * at[0]) + (up[1] * at[1])) + (up[2] * at[2])));
}

/** How far an axis of the craft's stands up in the state `raw`, a share. */
static double sd_upright(const double *raw, const double *axis)
{
  const double *up = &raw[SD_TURN + 3U];
  return ((up[0] * axis[0]) + (up[1] * axis[1])) + (up[2] * axis[2]);
}

/** How deep in the ground the lowest tips of the head `laid` go in the state `raw`, m: over it, or no head with grips, none. */
static double sd_dips(const double *laid, const double *raw)
{
  const double *up = &raw[SD_TURN + 3U];
  const double *at = &laid[SD_L_AT];
  const double  upright = sd_upright(raw, &laid[SD_L_AXES + 6U]);
  const double  high = raw[SD_AT + 1U] + (((up[0] * at[0]) + (up[1] * at[1])) + (up[2] * at[2]));
  const double  low = (laid[SD_L_RADIUS] * SD_TIPS) * sqrt(fmax(0.0, 1.0 - (upright * upright)));
  return (laid[SD_L_CLICKS] > 0.0) ? fmax(0.0, low - high) : 0.0;
}

/** What a rotor's `wash` throws into its blades, `up` m over the ground, its axis so far `upright`: how many grains a second, into `about`, and how
    hard a large one knocks there. The air that goes along the ground takes up what it is fast enough for, by its cube (Bagnold's); a disc that
    stands low has them through it. */
static void sd_throws(const double *laws, const double *of, const sd_stand_t *stand, double wash, double up, double upright, double *about)
{
  const double radii = up / of[SD_W_RADIUS];
  const double goes = ((laws[SD_G_JET] * fabs(wash)) * (upright * upright)) * wbc_exp(-(SD_LN_2 * radii) / laws[SD_G_JET_UP]);
  const double lifts = goes * fmax(0.0, (goes * goes) - (laws[SD_G_HOPS] * laws[SD_G_HOPS]));
  const double rises = radii / laws[SD_G_RISES];
  const double grains = (laws[SD_G_GRAINS] * lifts) * wbc_exp(-(rises * rises));
  about[SD_B_GRAINS] += grains;
  about[SD_B_GRIT] += (laws[SD_G_GRIT] * stand->meets) * grains;
}

/** What is about a craft in its state `row`: the field it is over, the trees' sough by the wind in their crowns, the wind there is at an ear, how
    many of the grains there are where it flies: grass has few. */
static void sd_surrounds(const sd_score_t *s, const double *raw, double *row)
{
  const double     *laws = s->laws;
  const double     *told = &raw[SD_D_ABOUT];
  const sd_field_t *f = &s->engine->field;
  double           *about = &row[SD_ABOUT];
  about[SD_B_FIELD] = told[SD_D_FIELD];
  about[SD_B_LEAVES] = laws[SD_G_LEAF] * wbc_power(told[SD_D_CROWNS], laws[SD_G_LEAF_BY]);
  about[SD_B_RUSTLE] = laws[SD_G_LEAF_HZ] * told[SD_D_CROWNS];
  about[SD_B_WIND] = told[SD_D_WIND];
  about[SD_B_WIND + 1U] = told[SD_D_WIND + 1U];
  about[SD_B_WHIPS] = told[SD_D_WHIPS];
  about[SD_B_DEEP] *= 1.0 - fmin(1.0, told[SD_D_WHIPS]); /* broken blades have no tips to go by */
  about[SD_B_SCRUBS] = fmin(SD_TOPS_MOST * laws[SD_G_RATE], (told[SD_D_SLIDES] / laws[SD_G_TOPS]) * fmax(1.0, told[SD_D_BEARS] / laws[SD_G_BEARS]));
  about[SD_B_SCRUBBED] = laws[SD_G_SCRUB] * sqrt(told[SD_D_SCRUB] / fmax(about[SD_B_SCRUBS], SD_BARE));
  about[SD_B_FALLS] = laws[SD_G_FALLS] * told[SD_D_FELL];
  about[SD_B_SLIDES] = told[SD_D_SLIDES];
  about[SD_B_SKIN] = told[SD_D_SKIN];
  about[SD_B_LOOSE] = told[SD_D_LOOSE];
  about[SD_B_GRIT] /= fmax(about[SD_B_GRAINS], SD_BARE); /* the mean of those blades' that have them */
  if (f->there)
  {
    const double hard = sd_hard(f, (uint32_t)told[SD_D_FIELD] % SD_FIELDS, raw[SD_AT], raw[SD_AT + 2U]);
    const double soft = laws[SD_G_TURF] + ((1.0 - laws[SD_G_TURF]) * hard); /* a knock on grass, too */
    about[SD_B_GRAINS] *= soft;
    about[SD_B_SCRUBBED] *= soft;
    about[SD_B_FALLS] *= soft;
    about[SD_B_DRUMS] *= soft;
  }
}

/** How far the flow has left a wing whose chord lies along the axis `chord` of the craft, by its way `through` the air and its propeller's `wash`
    along it, a share: by the lift it would have there; tail first, whole. */
static double sd_parted(const double *laws, const double *through, uint32_t chord, double wash)
{
  const double on = through[chord] + wash;
  const double off = through[3U - chord];
  const double steep = (on < 0.0) ? 1.0 : (fabs(off) / fmax(wbc_hypot(on, off), SD_CALM));
  const double part = sd_within(((laws[SD_G_WING] * steep) - laws[SD_G_PARTS]) / laws[SD_G_STALL_SPAN], 0.0, 1.0);
  return (part * part) * (3.0 - (2.0 * part));
}

/** What of a hollow's hum a wind of `goes` over its mouth has it sing, a share: whole where that sheds as often as it hums, at `at` m/s, the less the further from
    that; of any other noise, `at` none, all. */
static double sd_sung(double goes, double at)
{
  const double off = SD_SINGS * ((fmax(goes, SD_CALM) / fmax(at, SD_CALM)) - (at / fmax(goes, SD_CALM)));
  return (at > 0.0) ? (1.0 / wbc_hypot(1.0, off)) : 1.0;
}

/** A craft's state as its engine hears it, `row`, off what its flight tells of it, `raw`: how it moves as it is, each hub's sound by its
    laws, the airframe's noises by how fast the air goes past, or what rubs; how its limbs stand as it is. */
void sd_voiced(sd_score_t *s, const double *raw, double *row)
{
  const double *laws = s->laws;
  const double  gone = raw[0] - s->washed;
  const double  along = raw[SD_THROUGH + 1U];
  const double  wind = sqrt(((raw[SD_THROUGH] * raw[SD_THROUGH]) + (along * along)) + (raw[SD_THROUGH + 2U] * raw[SD_THROUGH + 2U]));
  (void)memset(row, 0, SD_STATE * sizeof(double));
  (void)memcpy(row, raw, SD_HUB * sizeof(double));
  for (uint32_t h = 0U; h < s->engine->hubs; h++)
  {
    const double    *of = s->law[h];
    const double    *hub = &raw[SD_D_HUB + (h * SD_OF_DRIVE)];
    double          *out = &row[SD_HUB + (h * SD_OF_HUB)];
    const double     omega = hub[SD_D_OMEGA];
    const double     on = fmin(1.0, fabs(omega) / laws[SD_G_SLOW]);
    const sd_wash_t  wash = sd_blown(s, of, hub[SD_D_THRUST], gone, &s->wash[h]);
    const sd_stand_t stand = sd_stood(laws, of, omega, hub[SD_D_THRUST], &wash);
    const double     up = sd_up(raw, &s->engine->laid[h][SD_L_AT]);
    const double     round = laws[SD_G_ROUND] * sd_grounds(up, of[SD_W_RADIUS]); /* the ground gives a wash back, torn */
    const double     churned = fabs(wash.now) * ((laws[SD_G_OWN] + round) + (laws[SD_G_SUNK] * sd_sunk(wash.now, along)));
    const double     rough = wbc_hypot(raw[SD_D_ROUGH], churned);
    out[SD_H_OMEGA] = omega;
    out[SD_H_THRUST] = stand.more * hub[SD_D_THRUST];
    out[SD_H_TORQUE] = stand.more * hub[SD_D_TORQUE];
    out[SD_H_GUST] = fmin(laws[SD_G_UNREST], (TWO_PI * rough) / (fmax(stand.lift, laws[SD_G_UNREST_LIFT]) * fmax(stand.meets, laws[SD_G_UNREST_M_S])));
    out[SD_H_GUSTS] = stand.meets / (TWO_PI * (2.0 * of[SD_W_RADIUS]));
    sd_hisses(laws, of, &stand, omega, hub[SD_D_THRUST], out);
    if (of[SD_W_FILM] > 0.0)
    {
      sd_rustles(laws, of, &stand, hub[SD_D_WATT], out);
    }
    sd_passes(laws, of, &stand, &wash, omega, along, out);
    sd_sounded(laws, of, hub, s->engine->laid[h][SD_L_ORDERS + 1U], on, &out[SD_H_TONES]);
    sd_throws(laws, of, &stand, wash.now, up, sd_upright(raw, &s->engine->laid[h][SD_L_AXES + 6U]), &row[SD_ABOUT]);
    row[SD_ABOUT + SD_B_DEEP] = fmax(row[SD_ABOUT + SD_B_DEEP], sd_dips(s->engine->laid[h], raw));
    const double bears = raw[SD_D_ABOUT + SD_D_BEARS] / (double)s->engine->hubs;
    const double hops = (fmax(0.0, (of[SD_W_HOPS] * hub[SD_D_THRUST]) - bears) / of[SD_W_HOPS_KG]) / fmax(fabs(omega), 1.0);
    row[SD_ABOUT + SD_B_DRUMS] = fmax(row[SD_ABOUT + SD_B_DRUMS], (bears > 0.0) ? (laws[SD_G_FALLS] * hops) : 0.0);
    out[SD_H_HISS] *= on;
    out[SD_H_PULL] *= on;
    out[SD_H_SLAP] *= on;
  }
  for (uint32_t k = 0U; k < SD_BODY; k++)
  {
    const double *of = s->shed[k];
    const double  goes = wind + raw[SD_D_RUBS + k];
    const double  parts = (of[4] > 0.0) ? sd_parted(laws, &raw[SD_THROUGH], (uint32_t)of[4], raw[SD_D_RUBS + k]) : 0.0;
    row[SD_FRAME + (2U * k)] = ((of[0] * wbc_power(goes, of[1])) * wbc_exp(laws[SD_G_STALL] * parts)) * sd_sung(goes, of[5]);
    row[SD_FRAME + (2U * k) + 1U] = (of[2] * wbc_power(fmax(goes, SD_CALM), of[3])) * (1.0 - ((1.0 - laws[SD_G_STALL_HUMP]) * parts));
  }
  (void)memcpy(&row[SD_LIMB], &raw[SD_D_LIMB], (size_t)(SD_LIMBS * SD_OF_LIMB) * sizeof(double));
  sd_surrounds(s, raw, row);
  s->washed = raw[0];
}
