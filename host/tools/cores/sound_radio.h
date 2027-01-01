/** sound_radio.h - a far radio in a large room: the rows it is told by (coaxial.audio.radio), what it remembers. */
#ifndef SOUND_RADIO_H
#define SOUND_RADIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sound_last.h"

/* A block's samples at the card's rate, at the room's and at the set's, and how many of the finer one each one is. */
#define SR_BLOCK 960U
#define SR_TWICE 2U
#define SR_MID   (SR_BLOCK / SR_TWICE)
#define SR_FINER 4U
#define SR_SLOW  (SR_MID / SR_FINER)
#define SR_SIDES 2U
/* The set's samples between two looks at a row: 5 ms; the most rows that wait. */
#define SR_STEP 60U
#define SR_ROWS 2048U
/* A row: how long it takes, the set's samples, and what stands at its end, each place come to in a straight line. */
#define SR_R_LONG    0U
#define SR_R_RINGS   1U /* a mouth's three resonances, Hz */
#define SR_R_VOICE   4U /* how loud a throat beats, and how often a second */
#define SR_R_PITCH   5U
#define SR_R_HISS    6U /* how loud a breath hisses, where, and how broad, Hz */
#define SR_R_HISS_HZ 7U
#define SR_R_BROAD   8U
#define SR_R_TONE    9U /* how loud a tone is, and its Hz */
#define SR_R_TONE_HZ 10U
#define SR_R_STATIC  11U /* how much static lies under it, and how loud all of it is heard */
#define SR_R_LOUD    12U
#define SR_ROW       13U
/* A mouth's resonances, the last of them fixed; the set's band's sections and what one is laid by. */
#define SR_RINGS 4U
#define SR_BANDS 4U
#define SR_COEFS 5U
/* The taps a sample of the room's is laid of, and one of the card's; the second way's ring. */
#define SR_TAPS  8U
#define SR_WIDER 16U
#define SR_AGAIN 32U
/* The room: its hall's lines and the longest, the pads at a time and the overtones of one, the beeps at a time. */
#define SR_LINES 4U
#define SR_HALL  8192U
#define SR_PADS  12U
#define SR_OVERS 8U
#define SR_BEEPS 16U
/* What goes from as loud as it is to as loud as asked (sr_goes): the hull's rumble, the rain. */
#define SR_RUMBLE 0U
#define SR_RAIN   1U
#define SR_GOES   2U

/** What a set and its room are laid by, at the set's rate. */
typedef struct
{
  double rings[SR_RINGS];          /* how much of each resonance is left a sample on, a share */
  double fourth;                   /* the fixed one's turns a sample */
  double tilt;                     /* a throat's pole's share */
  double lifts;                    /* how much of a sample's rise a station adds */
  double bands[SR_BANDS][SR_COEFS];
  double taps[SR_FINER][SR_TAPS];
  /* the room's, at its own rate */
  double wider[SR_TWICE][SR_WIDER];
  double lines[SR_LINES][2];       /* how many samples long each of the hall's lines is, and what is left of a sound once round it */
  double dulls;                    /* the hall's pole's share */
  double sends[3];                 /* how much of the radio, of a beep and of a pad goes into the hall */
  double apart;                    /* how far a pad's two sides are out of tune, a share */
  double rumbles;                  /* the rumble's pole's share */
  double rains[2];                 /* the rain's two poles' shares, at the card's rate: over the one, under the other */
  double drops[4];                 /* a drop's turns a sample of the card's, how many more the hardest has, what is left of it a sample on, how often one falls */
  double rate;
} sr_laid_t;

/** A beep: when it begins, samples on; its turns a sample, and those it slides to; what is left of it a sample on. */
typedef struct
{
  double after;
  double turns;
  double slides;
  double rings;
  double loud;
  double at;
  double turn;
  double left;
} sr_beep_t;

/** A pad: its turns a sample and each side's turn; how loud and how bright it is, and is on its way to, in so many blocks. */
typedef struct
{
  double turns;
  double turn[SR_SIDES];
  float  loud;
  float  bright;
  float  louder;
  float  brighter;
  float  left;
} sr_pad_t;

typedef struct
{
  sr_laid_t laid;
  float     rows[SR_ROWS][SR_ROW];
  float     was[SR_ROW];
  float     now[SR_ROW];
  uint32_t  first;
  uint32_t  count;
  float     gone;
  uint32_t  dice;
  float     beat;
  float     carried;
  float     uneven;
  float     throat;
  float     held[SR_RINGS][2];
  float     coef[SR_RINGS];
  float     breath[2];
  float     tone;
  float     last;
  float     band[SR_BANDS][2];
  float     level;
  float     again[SR_AGAIN];
  uint32_t  again_at;
  float     wander[2];
  float     set[SR_TAPS + SR_SLOW];
  /* the room */
  float     side[SR_SIDES][SR_WIDER + SR_MID];
  float     sent[SR_MID];
  float     hall[SR_LINES][SR_HALL];
  float     dull[SR_LINES];
  uint32_t  hall_at;
  sr_beep_t beeps[SR_BEEPS];
  uint32_t  beep_at;
  sr_pad_t  pads[SR_PADS];
  float     goes[SR_GOES][3]; /* how loud, how much louder a block, in so many blocks */
  float     low[SR_SIDES][2];
  float     wet[SR_SIDES][2];
  float     drop[SR_SIDES][3];
  sl_last_t ends;
} sr_radio_t;

/* sound_radio.c: the set */
size_t   sr_bytes(void);
void     sr_begin(sr_radio_t *r, const double *laid, uint32_t seed);
uint32_t sr_free(const sr_radio_t *r);
double   sr_waits(const sr_radio_t *r);
void     sr_rows(sr_radio_t *r, const float *rows, uint32_t count);
void     sr_received(sr_radio_t *r);
float    sr_even(sr_radio_t *r);

/* sound_hall.c: the room */
void sr_beep(sr_radio_t *r, const double *beep);
void sr_pad(sr_radio_t *r, uint32_t k, const double *told);
void sr_goes(sr_radio_t *r, uint32_t which, double to, double blocks);
void sr_block(sr_radio_t *r, double was, double gain, float *out);

#endif
