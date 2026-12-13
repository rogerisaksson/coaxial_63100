/** harness.h - The flat C API harness.c lays over daq/, as test_daq_core.py binds it. */
#ifndef DAQ_HARNESS_H
#define DAQ_HARNESS_H

#include "daq.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API void daq_h_init(uint32_t bytes);
API void daq_h_ladder(uint32_t climb_at, uint32_t fall_at, uint32_t eighths, uint32_t climb_max,
                      uint32_t fall_after);
API void daq_h_begin(uint8_t fields, uint16_t accumulate, uint16_t decimate,
                     uint32_t interval_cycles, uint8_t pins, uint16_t sensors,
                     uint32_t records, int adapt);
API int daq_h_start(uint32_t now);
API void daq_h_stop(void);
API void daq_h_lose_power(void);
API void daq_h_words(const int16_t *words);
API void daq_h_feed(const int32_t *values, uint32_t at, uint32_t digital);
API int daq_h_trigger_due(uint32_t now);
API void daq_h_sweep_begin(uint32_t at, uint32_t digital);
API int daq_h_sweep_put(int32_t raw);
API void daq_h_sweep_close(uint32_t now);
API void daq_h_live_insert(uint8_t field, int32_t value, uint32_t at, uint32_t digital);
API int daq_h_take_live(int32_t *sum, uint32_t *additions, int32_t *lowest, int32_t *highest,
                        uint32_t *span);
API const char *daq_h_set_filter(const float *coeffs, uint8_t count, uint16_t decimate);
API const char *daq_h_set_rung(uint8_t rung, uint16_t boxcar, const float *coeffs, uint8_t count,
                               uint16_t decimate);
API const char *daq_h_set_tone(uint32_t hz, uint32_t rate_hz, int32_t amplitude, int32_t offset,
                               uint8_t kind, uint32_t cycles_per_second, uint32_t now);
API void daq_h_tone_poll(uint32_t now, uint32_t burst);
API uint16_t daq_h_take(uint8_t *out, uint16_t max_records);
API uint32_t daq_h_available(void);
API uint32_t daq_h_capacity(void);
API uint32_t daq_h_dropped(void);
API uint32_t daq_h_produced(void);
API uint32_t daq_h_worst(void);
API uint32_t daq_h_triggers(void);
API uint32_t daq_h_rung(void);
API uint32_t daq_h_rung_changes(void);
API uint32_t daq_h_accumulate(void);
API uint32_t daq_h_stride(void);
API int daq_h_filtering(void);
API int daq_h_running(void);
API int daq_h_done(void);
API int daq_h_tone_on(void);
API int daq_h_holds(void);
API uint32_t daq_h_triggers_per_record(void);
API uint32_t daq_h_max_channels(void);
API uint32_t daq_h_max_sensors(void);
API uint32_t daq_h_max_additions(void);
API uint32_t daq_h_record_max(void);

#endif /* DAQ_HARNESS_H */
