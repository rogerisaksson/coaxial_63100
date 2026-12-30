/** raster_fsaa.h - The FSAA pixel resolve entry, and the lit shading's numbers the two pixel shaders share. */
#ifndef RASTER_FSAA_H
#define RASTER_FSAA_H

#include <stddef.h>
#include <stdint.h>

/* The lit shading's numbers as coaxial.graphics.lit and its card's shader (gpu_lit_wgsl) state them: raster_fsaa_shade.c
 * and raster_win.c draw the same surface. First a material word's flags, over its 24 bits of colour: lit.PAINTED,
 * WOVEN, TWILL, HARD, GLOW and WORN. */
#define RL_PAINTED ((uint32_t)1u << 24u)
#define RL_CORE 3u                  /* lit.CORE: a light's own face, no lamp on it */
#define RL_WOVEN ((uint32_t)1u << 25u)
#define RL_TWILL ((uint32_t)1u << 27u)
#define RL_HARD ((uint32_t)1u << 28u)
#define RL_GLOW ((uint32_t)1u << 29u)
#define RL_WORN ((uint32_t)1u << 30u)
/* What a worn cloth's colour goes toward (lit.PALE). */
#define RL_PALE_RED 0.804
#define RL_PALE_GREEN 0.855
#define RL_PALE_BLUE 0.894
/* The default material's seam grid: its cells along `u` and `v`, and where in a cell the seam begins, off its middle. */
#define RL_SEAMS_U 22.0
#define RL_SEAMS_V 30.0
#define RL_SEAM_FROM 0.36
/* A colour's shares of the key light and of the fill light, beside its tenth of ambient. */
#define RL_KEY 0.85
#define RL_FILL 0.35
/* The highlight's share of white: a skin's, a painted part's, the bare palette's, a twill's (lit.GLOSS). */
#define RL_SHINE_SKIN 0.12
#define RL_SHINE_PAINTED 0.3
#define RL_SHINE_BARE 0.55
#define RL_SHINE_TWILL 0.9
/* The highlight's exponents: any surface's, a twill's glint (lit.GLINT) and its softer sheen, with the sheen's share of
 * white (lit.SHEEN). */
#define RL_LOBE 40.0
#define RL_GLINT 160.0
#define RL_SHEEN_LOBE 28.0
#define RL_SHEEN 0.6
/* The rim light's share: a cloth's, a hard shell's (lit.HARD_RIM), any other's; its red beside a blue of one. */
#define RL_RIM_WOVEN 0.15
#define RL_RIM_HARD 0.3
#define RL_RIM 0.8
#define RL_RIM_RED 0.55
/* A hard shell's mark in the alpha byte, where a plain surface stands at 255. */
#define RL_HARD_ALPHA 224u

/** The base colour `b` of a worn cloth: its `tone`'s share of the way to pale, or of the way to black where it is under none. */
static inline void rl_worn(double tone, double *b)
{
  const double pale = (tone > 0.0) ? tone : 0.0;
  const double left = 1.0 + ((tone < 0.0) ? tone : 0.0);
  b[0] = (b[0] * left) + (pale * (RL_PALE_RED - b[0]));
  b[1] = (b[1] * left) + (pale * (RL_PALE_GREEN - b[1]));
  b[2] = (b[2] * left) + (pale * (RL_PALE_BLUE - b[2]));
}

void rf_resolve_pixel(size_t pix, int ns, const double *restrict rw, int nverts,
                      const int32_t *restrict idx, const uint32_t *restrict materials,
                      const double *restrict uv, const double *restrict vbuf,
                      const float *restrict obuf, const int32_t *restrict tbuf,
                      const float *restrict bbuf, const double *restrict key3,
                      const double *restrict fill3, const double *restrict half3,
                      const double *restrict pal12, double *restrict out_depth,
                      uint8_t *restrict out_rgba);

#endif
