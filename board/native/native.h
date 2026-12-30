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

/* native_bno085.c: the IMU on SPI2; its pins 0 chip select PB12, 1 WAKE PD9, 2 NRSTN PD10;
   the readings the host's world gives it. */
void bno085_open(void);
void bno085_pin(uint8_t which, bool level);
uint8_t bno085_transmit(uint8_t byte);
bool bno085_interrupt(void);
void bno085_tick(void);
void native_imu(const double *readings);

/* native_body.c: coupled rigid-body electrical PMSM plant. */
void native_body_clear(void);
bool native_body_is_attached(void);
void native_body_step(float d0, float d1, float d2, bool driven, float ts, float *got);
void native_body_set_motor(double pole_pairs, double vdc);
void native_body_set_kinematics(double theta_mech, double omega_mech, double vdc);
double native_afe_v_per_a(void);
double native_ntc_celsius(void);
void native_run_to(uint64_t us);

/* native_body.c: what the host's body binds - the joint attached, posed and reset. The joint: its
   motor, the link it runs from and the current loop's gains; the drive's bounds are its board's. */
typedef struct
{
  double r;            /* ohm */
  double ld;           /* H */
  double lq;           /* H */
  double lambda;       /* V s */
  double pole_pairs;
  double vdc;          /* V */
  double kp;           /* the current loop's, V/A and V/(A s) */
  double ki;
} native_joint_t;
_Static_assert(sizeof(native_joint_t) == 64U, "native_joint_t is 64 bytes: sil_node.py mirrors it");

uint32_t native_joint_bytes(void);
int native_body_attach(const native_joint_t *joint);
void native_body_pose(double theta_mech, double omega_mech, double vdc);
double native_body_torque(void);
void native_body_status(double *out);
void native_body_reset(double theta_mech, double omega_mech, double vdc);

/* native_host.c: what the host's ctypes binds (tools/cores/native_board.py) - the front end,
   the world and its room, the heat's clock, the pilot, the link, the shaft, the handover slot,
   power on and the board's time. */
void native_afe(double volts_per_amp, double zero_volts, double gain_sigma, double zero_sigma,
                double bus_sigma, uint32_t seed);
void native_world(void *step, void *shaft, int node, double pole_pairs);
void native_temperatures(double *out);
void native_squares(double *out);
void native_nodes(double *out);
void native_room(double ambient, double air, double capacity);
void native_application(int app);
void native_airspeed(double m_s);
void native_haste(double haste);
void native_pilot(double volts, double hz, double noise);
void native_link(double volts);
void native_angle(double degrees);
void native_hand(uint8_t unit, uint8_t position, uint8_t flags);
void native_open(void);
void native_run(uint32_t us);
/* native.c: main() held `us` from now, a stalled loop's - time, the interrupts and the keepalive's
   burst running, no pass of main()'s. */
void native_stall(uint32_t us);
/* native.c: whether the bridge follows the compares now, for the host: no op tells an armed stage's
   open bridge. */
int native_bridge(void);
double native_seconds(void);
void native_lockstep(void (*const *run_to)(uint64_t us), int boards, uint64_t from, uint64_t to,
                     uint64_t step);

#endif /* NATIVE_H */
