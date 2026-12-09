/** native.h - What board/native's files share: the clock, the interrupts, the parts. */
#ifndef NATIVE_H
#define NATIVE_H

#include <stdbool.h>
#include <stdint.h>

/* native.c: main() waiting `cycles`, the interrupts due running; an interrupt's
   handler run as the NVIC runs it; whether one is enabled. */
void native_wait(uint64_t cycles);
void native_irq(int irq, void (*handler)(void));
bool native_irq_enabled(int irq);

/* native.c: what the parts sense - AFE_ON, the A1335's die, the shaft; the STO chain's
   KEEPALIVE (PA10) written and its FAULTOUT (PE15). */
bool native_powered(void);
double native_angle_celsius(void);
double native_shaft_degrees(void);
void native_keepalive(bool level);
bool native_faultout(void);
uint32_t native_afe_code(uint8_t adc, uint32_t channel);

/* native_adc.c: ADC1-3 peripheral handles and TRGO2 injected conversion. */
void native_adc_open(void);
bool native_adc_armed(void);
void native_adc_convert(void);

/* native_io.c: the pins and the SPI buses. */
void native_io_open(void);
void native_io_poll(void);

/* native_a1335.c: the angle sensor on SPI4, chip select PE4. */
void a1335_open(void);
void a1335_select(bool level);
uint8_t a1335_transmit(uint8_t word);

/* native_bno085.c: the IMU on SPI2; its pins 0 chip select PB12, 1 WAKE PD9, 2 NRSTN PD10. */
void bno085_open(void);
void bno085_pin(uint8_t which, bool level);
uint8_t bno085_transmit(uint8_t byte);
bool bno085_interrupt(void);
void bno085_tick(void);

/* native_body.c: coupled rigid-body electrical PMSM plant and Modbus RTU tick. */
void native_body_clear(void);
bool native_body_is_attached(void);
void native_body_step(float d0, float d1, float d2, bool driven, float ts, float *got);
void native_body_set_motor(double pole_pairs, double vdc);
void native_body_set_kinematics(double theta_mech, double omega_mech, double vdc);
double native_afe_v_per_a(void);
double native_ntc_celsius(void);
void native_run_to(uint64_t us);

#endif /* NATIVE_H */
