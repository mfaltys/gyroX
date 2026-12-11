#ifndef GYROX_CONFIG_H
#define GYROX_CONFIG_H

#include <driver/gpio.h>
#include <cJSON.h>

/*
 * gyroX - RC car gyro (custom carrier PCB on ESP32-C6-MINI-1U-H4 + BMI323)
 *
 * GPIO assignments are compile-time and match the carrier PCB routing (see
 * port_implementation.md section 2) - they are changed here. Tuning values
 * are stored in NVS and editable over the web UI.
 */

/* -------------------------- GPIOs -------------------------- */
/* Custom carrier PCB (ESP32-C6-MINI-1U-H4 module). Reserved on this board and
 * therefore unused: 8/9/15 (strapping), 12/13 (native USB-JTAG - no USB wired),
 * 16/17 (UART0 - flashing/console through the external auto-reset flasher),
 * 24-30 (in-package flash), 9 (flash strap, driven by the flasher). */
#define GPIO_PWM_IN      GPIO_NUM_0    /* steering channel from ELRS PWM receiver      */
#define GPIO_SERVO_OUT   GPIO_NUM_1    /* signal to steering servo                     */
#define GPIO_BOOT_BTN    GPIO_NUM_2    /* PCB pushbutton (active low, internal pull-up):
                                        * tap = gyro off/on, hold 3 s = web UI AP. GPIO2
                                        * is NOT a strapping pin on the C6, so holding
                                        * it at power-up is harmless. */
#define GPIO_PORT_SIG    GPIO_NUM_18   /* XTRA CH SIG - the only spare IO on the board:
                                        * WS2812B data in Lights mode, GPS UART in GPS mode */

/* ---------------------- BMI323 (SPI) ---------------------- */
#define GPIO_GYRO_SCK    GPIO_NUM_4    /* BMI323 SCK (wired-JTAG MTMS - JTAG unused here) */
#define GPIO_GYRO_MOSI   GPIO_NUM_5    /* BMI323 SDI (MCU MOSI)                           */
#define GPIO_GYRO_MISO   GPIO_NUM_6    /* BMI323 SDO (MCU MISO)                           */
#define GPIO_GYRO_CS     GPIO_NUM_7    /* BMI323 CSB                                      */
#define GPIO_GYRO_INT1   GPIO_NUM_3    /* BMI323 INT1 (wired, unused - the driver polls)  */

/* ---------------------- Build options ---------------------- */
/* Master RF switch: 0 compiles out ALL radio use - BLE and the button-
 * triggered web UI AP stay down, the PHY never initializes, nothing ever
 * transmits (bench bring-up without an antenna fitted to the module's
 * u.FL connector). 1 = normal operation (BLE config/OTA + web UI).
 * Compile-time on purpose: with RF off there is no radio left to reach a
 * runtime setting, so flipping this back always goes through a reflash
 * (build.bat flash -p COMx over UART0). */
#define GYROX_RF_ENABLE  1

/* --------------------------- NVS -------------------------- */
#define NVS_NAMESPACE     "gyrox"

/* ----------------- Servo output (LEDC, 50 Hz) -------------- */
#define SERVO_FREQ_HZ         50
#define SERVO_LEDC_TIMER      LEDC_TIMER_0
#define SERVO_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_CHANNEL    LEDC_CHANNEL_0
#define SERVO_RESOLUTION_BITS 16

#define DEF_SERVO_MIN_US      500
#define DEF_SERVO_CENTER_US   1500
#define DEF_SERVO_MAX_US      2500

/* ---------------- PWM input (ELRS receiver) --------------- */
#define DEF_PWM_MIN_US        800
#define DEF_PWM_CENTER_US    1500
#define DEF_PWM_MAX_US       2200
#define PWM_LOST_TIMEOUT_MS   600   /* no valid pulse -> failsafe steering */

/* --------------------- Gyro --------------------- */
#define GYRO_CAL_SAMPLES   1500     /* samples at boot while car sits still      */
#define GYRO_CAL_MS        1500     /* time allowed for boot calibration         */
#define DEF_GYRO_DLPF      21       /* DLPF bandwidth Hz: 5 / 10 / 21 / 44       */
#define DEF_GYRO_BOOT_OFF  0        /* 0 = gyro arms at power-up, 1 = starts off */
#define DEF_GYRO_FS        1000     /* full-scale deg/s: 250 / 500 / 1000 / 2000 */

/* ----------------------- mDNS ----------------------- */
/* Advertise the web UI as gyrox.local (and gyroX.local alias) so a client
 * that has joined the gyroX AP can reach it by name instead of 192.168.4.1.
 * This matters for OTA firmware uploads, which the captive portal blocks. */
#define MDNS_HOSTNAME        "gyrox"      /* gyrox.local */
#define MDNS_HOSTNAME_ALIAS  "gyroX"      /* gyroX.local alias */
#define MDNS_INSTANCE_NAME   "gyroX"

/* ------------------- Web UI (AP mode) ------------------- */
#define WEB_BTN_HOLD_MS   3000      /* hold BOOT button this long after boot  */
#define WEB_BTN_TAP_MIN_MS 40      /* shorter press than this = bounce, ignore */
#define WEB_BTN_POLL_MS   20        /* button task sampling period            */
#define WEB_AP_SSID       "gyroX"   /* base name: AP = gyroX-<dev>, BLE = <dev> */
#define WEB_AP_PASSWORD   ""        /* open AP                                   */
#define WEB_AP_CHANNEL    1
#define WEB_AP_IP         "192.168.4.1"
#define WEB_AP_NETMASK    "255.255.255.0"
#define WEB_AP_GW         "192.168.4.1"
#define WEB_DNS_PORT      53

/* ----------------------- LED rail ------------------------- */
#define LED_COUNT          3        /* WS2812B LEDs on the rail (legacy default) */
#define LEDS_MAX           30       /* frame-buffer ceiling across all zones     */
#define DEF_LEDS_ON        0        /* rail off by default                       */
#define DEF_LEDS_COLOR     0xFF0000 /* packed 0xRRGGBB                           */
#define DEF_LEDS_BRIGHT    100      /* 0..100 percent                            */

/* ---------------- Zone lights (dynamic strip) ---------------- */
/* One strip, an ordered list of zones - the wire order is the list order.
 * Each zone: role, LED count, color and idle brightness. Roles:
 *   STATIC      - color x brightness whenever the master power is on
 *   BRAKE       - dark at idle, full brightness while hard decel lasts
 *   FLASH_BRAKE - rapid flash while hard decel lasts (racer style)
 *   F1          - static light at idle brightness while moving; on/off
 *                 blink at the blink brightness while staged (at rest)
 * The default single static zone (3 LEDs) reproduces the original rail. */
#define LIGHT_ROLE_STATIC       0
#define LIGHT_ROLE_BRAKE_LIGHTS 1  /* two sliders: idle + brake brightness */
#define LIGHT_ROLE_FLASH_BRAKE  2  /* 10 Hz flash while braking            */
#define LIGHT_ROLE_F1           3  /* idle while moving, on/off blink while staged */
#define LIGHT_ZONES_MAX  6

typedef struct {
    int32_t role;            /* LIGHT_ROLE_x                                */
    int32_t count;           /* LED count for this zone                     */
    uint32_t color;          /* packed 0xRRGGBB                             */
    int32_t bright;          /* static/idle brightness %, 0..100            */
    int32_t brake_bright;    /* brake brightness % (brake-lights role)      */
} light_zone_t;

#define DEF_LIGHT_BRAKE_AXIS  0        /* 0=+X 1=-X 2=+Y 3=-Y 4=+Z 5=-Z */
#define DEF_LIGHT_BRAKE_G     30       /* trigger, g x100      */
#define DEF_LIGHT_BRAKE_ON    1        /* brake feature 0/1    */

/* ------------------------ Port (XTRA CH) ------------------------ */
/* One shared IO whose function the user selects in the web UI - see
 * port_implementation.md. Mode 3 (throttle) is reserved, not implemented. */
#define PORT_MODE_OFF       0
#define PORT_MODE_LIGHTS    1
#define PORT_MODE_GPS       2
#define PORT_MODE_THROTTLE  3   /* reserved */

#define DEF_XTRA_MODE   PORT_MODE_LIGHTS  /* feature parity: LEDs as today */
/* The port pin is compile-time (GPIO_PORT_SIG): every carrier PCB routes XTRA CH
 * to GPIO18, so the dev-bench-era runtime pin setting is gone. */
#define DEF_GPS_UNITS   1                 /* 0 = km/h, 1 = mph             */

/* GPS run-history ring: 20 runs x 6 bytes, one NVS blob */
#define GPS_HIST_ENTRIES      20
#define GPS_HIST_ENTRY_BYTES  6
#define GPS_HIST_BYTES        (GPS_HIST_ENTRIES * GPS_HIST_ENTRY_BYTES)

/* ------------------- NVS config keys ------------------- */
#define CFG_VERSION          "cfg_ver"        /* int32  */
#define CFG_GYRO_GAIN        "gyro_gain"      /* int32  x10  (correction per 100 deg/s) */
#define CFG_GYRO_MODE        "gyro_mode"      /* int32  0 = rate, 1 = heading hold      */
#define CFG_GYRO_REVERSE     "gyro_reverse"   /* int32  0/1                             */
#define CFG_STEER_REVERSE    "steer_reverse"  /* int32  0/1                             */
#define CFG_STEER_DEADBAND   "steer_deadband" /* int32  0..50 percent                   */
#define CFG_STEER_TRIM       "steer_trim"     /* int32 -100..100                        */
#define CFG_SERVO_MIN_US     "servo_min_us"   /* int32                                  */
#define CFG_SERVO_CENTER_US  "servo_center_us"/* int32                                  */
#define CFG_SERVO_MAX_US     "servo_max_us"   /* int32                                  */
#define CFG_GYRO_Z_OFFSET    "gyro_z_off"    /* float (blob) deg/s                     */
#define CFG_HEADING_HOLD_P   "hold_p"         /* int32  x10                             */
#define CFG_GYRO_DLPF        "gyro_dlpf"      /* int32  Hz: 5/10/21/44                  */
#define CFG_GYRO_BOOT_OFF    "gyro_boot_off"  /* int32  0/1: start with gyro off        */
#define CFG_GYRO_FS          "gyro_fs"        /* int32  deg/s: 250/500/1000/2000        */
#define CFG_PROFILE          "profile"        /* int32  0 gen 1 drift 2 bash 3 custom   */
#define CFG_LEDS_ON          "leds_on"        /* int32  0/1                             */
#define CFG_LEDS_COLOR       "leds_color"     /* int32  packed 0xRRGGBB (legacy)        */
#define CFG_LEDS_BRIGHT      "leds_bright"    /* int32  0..100 percent (legacy)         */
#define CFG_LIGHT_ZONES      "light_zones"    /* blob   legacy zone array (pre-consolidation) */
#define CFG_LIGHT_ZONES_V2   "light_zones2"   /* blob   light_zone_t array (current)          */
#define CFG_LIGHT_ZONE_N     "light_zone_n"   /* int32  zones in use                          */
#define CFG_LIGHT_BRAKE_AXIS "light_brk_axis" /* int32  0=+X 1=-X 2=+Y 3=-Y 4=+Z 5=-Z   */
#define CFG_LIGHT_BRAKE_G    "light_brk_g"    /* int32  trigger, g x100 (set by calib)  */
#define CFG_DEVICE_NAME      "dev_name"       /* string, max 20 chars (BLE + AP name)   */
#define CFG_XTRA_MODE        "xtra_mode"      /* int32  PORT_MODE_x                     */
#define CFG_GPS_UNITS        "gps_units"      /* int32  0 km/h, 1 mph                   */
/* Session stats below are owned by gps.c (RAM live, NVS flushed by gps.c -
 * deliberately NOT part of config_save() so stats don't rewrite on every Save). */
#define CFG_GPS_MAX_SPD      "gps_max_spd"    /* int32  top speed, km/h x10             */
#define CFG_GPS_MAX_G        "gps_max_g"      /* int32  max dynamic G, x100             */
#define CFG_GPS_MAX_G_KPH    "gps_max_g_kph"  /* int32  speed at max G, km/h x10        */
#define CFG_GPS_DIST         "gps_dist"       /* int32  distance, meters                */
#define CFG_GPS_MOVING       "gps_moving"     /* int32  moving time, seconds            */
#define CFG_GPS_030          "gps_030"        /* int32  best 0-30 mph, x100 s (0=none)  */
#define CFG_GPS_RUNS         "gps_runs"       /* int32  completed run count             */
#define CFG_GPS_HIST         "gps_hist"       /* blob   last-20 run summaries           */
#define CFG_GPS_HIST_N       "gps_hist_n"     /* int32  valid history entries           */

/* ------------------- Compile-time defaults ------------------- */
#define DEF_CFG_VERSION          1
#define DEF_GYRO_GAIN           80   /* 8.0 % correction per 100 deg/s yaw rate */
#define DEF_GYRO_MODE            0   /* 0 = rate, 1 = heading hold              */
#define DEF_GYRO_REVERSE         0
#define DEF_STEER_REVERSE        0
#define DEF_STEER_DEADBAND       8
#define DEF_STEER_TRIM           0
#define DEF_HEADING_HOLD_P      40   /* 4.0 deg/s per degree heading error      */
#define DEF_PROFILE              0   /* 0 general, 1 drift, 2 bashing, 3 custom  */

/* ------------------------------------------------------------------ */
/* Runtime configuration (loaded from / saved to NVS)                 */
/* ------------------------------------------------------------------ */
typedef struct {
    int32_t version;
    int32_t gyro_gain;       /* x10 */
    int32_t gyro_mode;       /* 0 = rate, 1 = heading hold */
    int32_t gyro_reverse;
    int32_t steer_reverse;
    int32_t steer_deadband;  /* 0..50 */
    int32_t steer_trim;      /* -100..100 */
    int32_t servo_min_us;
    int32_t servo_center_us;
    int32_t servo_max_us;
    float   gyro_z_offset;   /* deg/s */
    int32_t hold_p;          /* x10 */
    int32_t gyro_dlpf;       /* Hz: 5/10/21/44 */
    int32_t gyro_boot_off;   /* 1 = gyro assist starts OFF at power-up */
    int32_t gyro_fs;         /* deg/s: 250/500/1000/2000 */
    int32_t profile;         /* 0 general, 1 drift, 2 bashing, 3 custom */
    int32_t leds_on;         /* 0/1 */
    uint32_t leds_color;     /* packed 0xRRGGBB (legacy - migration source) */
    int32_t leds_bright;     /* 0..100 percent (legacy - migration source) */
    /* Zone lights: ordered list, wire order = list order */
    light_zone_t light_zones[LIGHT_ZONES_MAX];
    int32_t light_zone_n;    /* zones in use (0..LIGHT_ZONES_MAX) */
    int32_t light_brake_axis;/* 0=+X 1=-X 2=+Y 3=-Y 4=+Z 5=-Z (set by calib) */
    int32_t light_brake_g;   /* decel trigger, g x100 */
    int32_t xtra_mode;       /* port function: PORT_MODE_x            */
    int32_t gps_units;       /* 0 = km/h, 1 = mph                     */
    /* GPS session stats - written by gps.c, read by the web/BLE state view */
    int32_t gps_max_spd;     /* top speed, km/h x10                   */
    int32_t gps_max_g;       /* max dynamic G, x100 (0 = none yet)    */
    int32_t gps_max_g_kph;   /* speed when max G latched, km/h x10    */
    int32_t gps_dist;        /* distance, meters                      */
    int32_t gps_moving;      /* moving time, seconds                  */
    int32_t gps_030;         /* best 0-30 mph, x100 s (0 = none yet)  */
    int32_t gps_runs;        /* completed runs                        */
    uint8_t gps_hist[GPS_HIST_BYTES]; /* ring of run summaries        */
    int32_t gps_hist_n;      /* valid entries in gps_hist (0..20)     */
    char    device_name[21]; /* BLE name; AP = gyroX-<name>     */
} gyrox_config_t;

extern gyrox_config_t s_cfg;

/* config.c */
esp_err_t config_load(void);     /* load from NVS, write defaults on first boot */
esp_err_t config_save(void);     /* persist current s_cfg to NVS (rate-limited:
                                  * rapid calls defer to config_save_pending_service) */
void config_save_pending_service(void);  /* flush a deferred save - main loop */
bool config_take_sensor_dirty(void);     /* sensor register key changed? clears flag */
esp_err_t config_set_from_json(cJSON *root);   /* apply + save fields from web UI */
void config_apply_defaults(void);

#endif /* GYROX_CONFIG_H */
