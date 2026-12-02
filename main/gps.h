#ifndef GYROX_GPS_H
#define GYROX_GPS_H

#include <driver/gpio.h>
#include <stdbool.h>
#include <stdint.h>

/*
 * gyroX GPS speed telemetry (GP-02-Kit / AT6558R on the expansion port).
 *
 * Single-wire NMEA: the module's TX0 reaches the MCU through a 1 k resistor
 * and RX0 is tied to the same net, so the firmware can bit-bang CASIC config
 * commands during boot and then listen forever. Config is re-sent at every
 * start (10 Hz + 115200 baud); module NVM is never relied on, and a unit
 * that was saved at 115200 is picked up by the baud probe.
 *
 * Session stats live in s_cfg (max speed, max G from the IMU, distance,
 * moving time, best 0-30, run count + last-20 run summaries) and are
 * flushed to NVS by this module: on run end, on a 60 s dirty timer, and on
 * gps_reset_session(). See port_implementation.md section 3.
 */

/* Live snapshot - fields are independently updated ints/bools; readers copy
 * them without locking (benign races, single-writer task). */
typedef struct {
    bool seen;             /* any checksum-valid NMEA this session  */
    bool ready;            /* boot probe/config phase finished      */
    bool fix;              /* RMC status 'A'                        */
    int32_t sats;          /* satellites used (GGA)                 */
    int32_t speed_kmh_x10; /* live speed, km/h x10 (0 without fix)  */
    int32_t rate_hz;       /* measured RMC updates per second       */
} gps_live_t;

esp_err_t gps_start(gpio_num_t pin);   /* install UART1, launch probe task */
void gps_stop(void);                   /* flush stats, stop task, free UART */
bool gps_running(void);
const gps_live_t *gps_get_live(void);

/* 100 Hz total-acceleration sample from the IMU (gyro_accel_g()). Owns the
 * max-G capture: moving-gated, 2-sample latched, GPS-speed-tagged. */
void gps_feed_accel(float a_total_g);

/* Zero the session stats and history (RAM + NVS). */
void gps_reset_session(void);

#endif /* GYROX_GPS_H */