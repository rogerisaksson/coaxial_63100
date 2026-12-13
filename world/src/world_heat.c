/** world_heat.c - A board's heat: thermal.c's network stepped as the truth, the stand-in's way. */
#include "world_heat.h"

#include "thermal_ident.h"

#include <math.h>
#include <string.h>

void world_heat_init(world_heat_t *h, float ambient)
{
  thermal_cfg_t cfg;

  thermal_defaults(&cfg);
  thermal_init(&h->th, &cfg, ambient);
  h->base = cfg;
  thermal_losses(&h->loss);
  (void)memset(&h->power, 0, sizeof(h->power));
  h->app = THERMAL_APP_STILL;
  h->capacity = 1.0f;
  h->air = 1.0f;
}

void world_heat_room(world_heat_t *h, float ambient, float air, float capacity)
{
  thermal_cfg_t base;
  thermal_ident_t laid;

  base = h->base;
  thermal_application(&base, h->app);
  (void)memset(&laid, 0, sizeof(laid));
  laid.scale[THERMAL_IDENT_AIR] = air;
  laid.scale[THERMAL_IDENT_CAPACITY] = capacity;
  laid.scale[THERMAL_IDENT_SPREAD] = 1.0f;
  laid.scale[THERMAL_IDENT_NTC] = 1.0f;
  thermal_ident_apply(&laid, &base, &h->th.cfg);
  h->th.ambient = ambient;
  h->air = air;
  h->capacity = capacity;
}

void world_heat_application(world_heat_t *h, thermal_app_t app)
{
  h->app = app;
  world_heat_room(h, h->th.ambient, h->air, h->capacity);
}

void world_heat_base(world_heat_t *h, const thermal_cfg_t *base)
{
  h->base = *base;
  world_heat_room(h, h->th.ambient, h->air, h->capacity);
}

void world_heat_step(world_heat_t *h, const thermal_load_t *load, float dt,
                     thermal_sense_t *seen)
{
  const thermal_sense_t none = { NAN, NAN, NAN };
  const float phase_c[3] = { h->th.t[THERMAL_DRIVER_U], h->th.t[THERMAL_DRIVER_V],
                             h->th.t[THERMAL_DRIVER_W] };

  thermal_power_estimate(&h->power, load, &h->loss, phase_c);
  thermal_step(&h->th, &h->power, &none, load, dt);
  seen->ntc_c = thermal_expected_ntc(&h->th);
  seen->mcu_c = h->th.t[THERMAL_MCU]
                + (h->power.watt[THERMAL_MCU] * h->th.cfg.node[THERMAL_MCU].rth_die);
  seen->afe_c = h->th.t[THERMAL_AFE]
                + (h->power.watt[THERMAL_AFE] * h->th.cfg.node[THERMAL_AFE].rth_die);
}
