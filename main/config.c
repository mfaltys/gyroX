#include "config.h"

#include <string.h>
#include <inttypes.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <esp_log.h>
#include <cJSON.h>

static const char *TAG = "CONFIG";

gyrox_config_t s_cfg = {0};

static bool s_nvs_ready = false;

esp_err_t config_load(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS needs erase, reformatting");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    s_nvs_ready = true;

    nvs_handle_t handle;
    ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(ret));
        return ret;
    }

    config_apply_defaults();

    bool dirty = false;

    int32_t v;
    size_t sz;

    if (nvs_get_i32(handle, CFG_VERSION, &v) != ESP_OK) { v = DEF_CFG_VERSION; dirty = true; }
    s_cfg.version = v;
    if (nvs_get_i32(handle, CFG_GYRO_GAIN, &v) != ESP_OK) { v = DEF_GYRO_GAIN; dirty = true; }
    s_cfg.gyro_gain = v;
    if (nvs_get_i32(handle, CFG_GYRO_MODE, &v) != ESP_OK) { v = DEF_GYRO_MODE; dirty = true; }
    s_cfg.gyro_mode = v;
    if (nvs_get_i32(handle, CFG_GYRO_REVERSE, &v) != ESP_OK) { v = DEF_GYRO_REVERSE; dirty = true; }
    s_cfg.gyro_reverse = v;
    if (nvs_get_i32(handle, CFG_STEER_REVERSE, &v) != ESP_OK) { v = DEF_STEER_REVERSE; dirty = true; }
    s_cfg.steer_reverse = v;
    if (nvs_get_i32(handle, CFG_STEER_DEADBAND, &v) != ESP_OK) { v = DEF_STEER_DEADBAND; dirty = true; }
    s_cfg.steer_deadband = v;
    if (nvs_get_i32(handle, CFG_STEER_TRIM, &v) != ESP_OK) { v = DEF_STEER_TRIM; dirty = true; }
    s_cfg.steer_trim = v;
    if (nvs_get_i32(handle, CFG_SERVO_MIN_US, &v) != ESP_OK) { v = DEF_SERVO_MIN_US; dirty = true; }
    s_cfg.servo_min_us = v;
    if (nvs_get_i32(handle, CFG_SERVO_CENTER_US, &v) != ESP_OK) { v = DEF_SERVO_CENTER_US; dirty = true; }
    s_cfg.servo_center_us = v;
    if (nvs_get_i32(handle, CFG_SERVO_MAX_US, &v) != ESP_OK) { v = DEF_SERVO_MAX_US; dirty = true; }
    s_cfg.servo_max_us = v;
    if (nvs_get_i32(handle, CFG_HEADING_HOLD_P, &v) != ESP_OK) { v = DEF_HEADING_HOLD_P; dirty = true; }
    s_cfg.hold_p = v;
    if (nvs_get_i32(handle, CFG_GYRO_DLPF, &v) != ESP_OK) { v = DEF_GYRO_DLPF; dirty = true; }
    s_cfg.gyro_dlpf = v;
    if (nvs_get_i32(handle, CFG_GYRO_FS, &v) != ESP_OK) { v = DEF_GYRO_FS; dirty = true; }
    s_cfg.gyro_fs = v;
    if (nvs_get_i32(handle, CFG_GYRO_BOOT_OFF, &v) != ESP_OK) { v = DEF_GYRO_BOOT_OFF; dirty = true; }
    s_cfg.gyro_boot_off = v;
    if (nvs_get_i32(handle, CFG_PROFILE, &v) != ESP_OK) { v = DEF_PROFILE; dirty = true; }
    s_cfg.profile = v;
    if (nvs_get_i32(handle, CFG_LEDS_ON, &v) != ESP_OK) { v = DEF_LEDS_ON; dirty = true; }
    s_cfg.leds_on = v;
    if (nvs_get_i32(handle, CFG_LEDS_COLOR, &v) != ESP_OK) { v = DEF_LEDS_COLOR; dirty = true; }
    s_cfg.leds_color = (uint32_t)v;
    if (nvs_get_i32(handle, CFG_LEDS_BRIGHT, &v) != ESP_OK) { v = DEF_LEDS_BRIGHT; dirty = true; }
    s_cfg.leds_bright = v;
    /* Zone list: blob of LIGHT_ZONES_MAX entries + live count. Three
     * generations are handled on load: the current 20-byte-entry blob, the
     * first zone blob (16-byte entries, no brake slider - upgraded in RAM
     * with the brake slider at 100, and first-format brake zones idling at
     * 0 since they were dark at idle), and the pre-zone legacy key (roles
     * remapped). A missing blob means first boot - synthesize one static
     * zone from the legacy rail color/brightness so an existing strip
     * looks unchanged. */
    {
        light_zone_t zbuf[LIGHT_ZONES_MAX];
        size_t zsz = sizeof(zbuf);
        bool have_zones = false;
        bool add_brake_slider = false;
        if (nvs_get_blob(handle, CFG_LIGHT_ZONES_V2, zbuf, &zsz) == ESP_OK &&
            zsz >= (size_t)LIGHT_ZONES_MAX * 16) {
            /* 96-byte blob = first zone format (no brake slider yet) */
            add_brake_slider = (zsz < (size_t)LIGHT_ZONES_MAX * 20);
            have_zones = true;
        } else {
            zsz = sizeof(zbuf);
            if (nvs_get_blob(handle, CFG_LIGHT_ZONES, zbuf, &zsz) == ESP_OK &&
                zsz >= (size_t)LIGHT_ZONES_MAX * 16) {
                /* Pre-consolidation roles: 0 ug, 1 head, 2 tail (dual
                 * state), 3 brake (dark idle), 4 f1. */
                for (int i = 0; i < LIGHT_ZONES_MAX; i++) {
                    int old_role = zbuf[i].role;
                    int32_t idle = zbuf[i].bright;
                    int32_t brk = 100;
                    if (old_role == 2 || old_role == 3) {
                        zbuf[i].role = LIGHT_ROLE_BRAKE_LIGHTS;
                    } else if (old_role == 4) {
                        zbuf[i].role = LIGHT_ROLE_F1;
                    } else {
                        zbuf[i].role = LIGHT_ROLE_STATIC;
                    }
                    if (old_role == 3) {
                        idle = 0;      /* was dark at idle */
                        brk = zbuf[i].bright;
                    }
                    zbuf[i].bright = idle;
                    zbuf[i].brake_bright = brk;
                    add_brake_slider = true;
                }
                have_zones = true;
            }
        }
        if (have_zones) {
            int32_t zn = 0;
            if (nvs_get_i32(handle, CFG_LIGHT_ZONE_N, &zn) != ESP_OK) {
                zn = (int32_t)(zsz / 16);
            }
            if (zn < 0) zn = 0;
            if (zn > LIGHT_ZONES_MAX) zn = LIGHT_ZONES_MAX;
            s_cfg.light_zone_n = zn;
            memcpy(s_cfg.light_zones, zbuf, sizeof(zbuf));
            if (add_brake_slider) {
                for (int i = 0; i < LIGHT_ZONES_MAX; i++) {
                    s_cfg.light_zones[i].brake_bright = 100;
                }
                /* First-format brake zones (role 1) were dark at idle:
                 * their saved brightness was the braking level. */
                for (int i = 0; i < LIGHT_ZONES_MAX; i++) {
                    if (s_cfg.light_zones[i].role == LIGHT_ROLE_BRAKE_LIGHTS &&
                        zbuf[i].role == 1) {
                        s_cfg.light_zones[i].brake_bright = s_cfg.light_zones[i].bright;
                        s_cfg.light_zones[i].bright = 0;
                    }
                }
            }
        } else {
            s_cfg.light_zone_n = 1;
            memset(s_cfg.light_zones, 0, sizeof(s_cfg.light_zones));
            s_cfg.light_zones[0].role = LIGHT_ROLE_STATIC;
            s_cfg.light_zones[0].count = 3;
            s_cfg.light_zones[0].color = s_cfg.leds_color;
            s_cfg.light_zones[0].bright = s_cfg.leds_bright;
            s_cfg.light_zones[0].brake_bright = 100;
            dirty = true;
        }
    }
    if (nvs_get_i32(handle, CFG_XTRA_MODE, &v) != ESP_OK) { v = DEF_XTRA_MODE; dirty = true; }
    s_cfg.xtra_mode = v;
    if (nvs_get_i32(handle, CFG_XTRA_PIN, &v) != ESP_OK) { v = DEF_XTRA_PIN; dirty = true; }
    s_cfg.xtra_pin = v;
    if (nvs_get_i32(handle, CFG_GPS_UNITS, &v) != ESP_OK) { v = DEF_GPS_UNITS; dirty = true; }
    s_cfg.gps_units = v;
    if (nvs_get_i32(handle, CFG_LIGHT_BRAKE_AXIS, &v) != ESP_OK) { v = DEF_LIGHT_BRAKE_AXIS; dirty = true; }
    s_cfg.light_brake_axis = v;
    if (nvs_get_i32(handle, CFG_LIGHT_BRAKE_G, &v) != ESP_OK) { v = DEF_LIGHT_BRAKE_G; dirty = true; }
    s_cfg.light_brake_g = v;

    sz = sizeof(s_cfg.gyro_z_offset);
    if (nvs_get_blob(handle, CFG_GYRO_Z_OFFSET, &s_cfg.gyro_z_offset, &sz) != ESP_OK) {
        s_cfg.gyro_z_offset = 0.0f;
        dirty = true;
    }

    sz = sizeof(s_cfg.device_name);
    if (nvs_get_str(handle, CFG_DEVICE_NAME, s_cfg.device_name, &sz) != ESP_OK || sz == 0) {
        s_cfg.device_name[0] = '\0';
        dirty = true;
    }
    s_cfg.device_name[sizeof(s_cfg.device_name) - 1] = '\0';

    if (dirty) {
        ESP_LOGI(TAG, "Writing first-boot defaults to NVS");
        nvs_set_i32(handle, CFG_VERSION, s_cfg.version);
        nvs_set_i32(handle, CFG_GYRO_GAIN, s_cfg.gyro_gain);
        nvs_set_i32(handle, CFG_GYRO_MODE, s_cfg.gyro_mode);
        nvs_set_i32(handle, CFG_GYRO_REVERSE, s_cfg.gyro_reverse);
        nvs_set_i32(handle, CFG_STEER_REVERSE, s_cfg.steer_reverse);
        nvs_set_i32(handle, CFG_STEER_DEADBAND, s_cfg.steer_deadband);
        nvs_set_i32(handle, CFG_STEER_TRIM, s_cfg.steer_trim);
        nvs_set_i32(handle, CFG_SERVO_MIN_US, s_cfg.servo_min_us);
        nvs_set_i32(handle, CFG_SERVO_CENTER_US, s_cfg.servo_center_us);
        nvs_set_i32(handle, CFG_SERVO_MAX_US, s_cfg.servo_max_us);
        nvs_set_i32(handle, CFG_HEADING_HOLD_P, s_cfg.hold_p);
        nvs_set_i32(handle, CFG_GYRO_DLPF, s_cfg.gyro_dlpf);
        nvs_set_i32(handle, CFG_GYRO_FS, s_cfg.gyro_fs);
        nvs_set_i32(handle, CFG_GYRO_BOOT_OFF, s_cfg.gyro_boot_off);
        nvs_set_i32(handle, CFG_PROFILE, s_cfg.profile);
        nvs_set_i32(handle, CFG_LEDS_ON, s_cfg.leds_on);
        nvs_set_i32(handle, CFG_LEDS_COLOR, (int32_t)s_cfg.leds_color);
        nvs_set_i32(handle, CFG_LEDS_BRIGHT, s_cfg.leds_bright);
        nvs_set_blob(handle, CFG_LIGHT_ZONES_V2, s_cfg.light_zones, sizeof(s_cfg.light_zones));
        nvs_set_i32(handle, CFG_LIGHT_ZONE_N, s_cfg.light_zone_n);
        nvs_set_i32(handle, CFG_XTRA_MODE, s_cfg.xtra_mode);
        nvs_set_i32(handle, CFG_XTRA_PIN, s_cfg.xtra_pin);
        nvs_set_i32(handle, CFG_GPS_UNITS, s_cfg.gps_units);
        nvs_set_i32(handle, CFG_LIGHT_BRAKE_AXIS, s_cfg.light_brake_axis);
        nvs_set_i32(handle, CFG_LIGHT_BRAKE_G, s_cfg.light_brake_g);
        nvs_set_blob(handle, CFG_GYRO_Z_OFFSET, &s_cfg.gyro_z_offset, sizeof(s_cfg.gyro_z_offset));
        nvs_set_str(handle, CFG_DEVICE_NAME, s_cfg.device_name);
        nvs_commit(handle);
    }

    nvs_close(handle);
    ESP_LOGI(TAG, "Config loaded: gain=%" PRId32 " mode=%" PRId32 " center=%" PRId32 " us",
             s_cfg.gyro_gain, s_cfg.gyro_mode, s_cfg.servo_center_us);
    ESP_LOGI(TAG, "Config: dlpf=%" PRId32 " Hz fs=%" PRId32 " deg/s profile=%" PRId32
             " leds=%" PRId32 " color=0x%06" PRIX32,
             s_cfg.gyro_dlpf, s_cfg.gyro_fs, s_cfg.profile, s_cfg.leds_on, s_cfg.leds_color);
    return ESP_OK;
}

esp_err_t config_save(void)
{
    if (!s_nvs_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    nvs_handle_t handle;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = nvs_set_i32(handle, CFG_GYRO_GAIN, s_cfg.gyro_gain);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_GYRO_MODE, s_cfg.gyro_mode);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_GYRO_REVERSE, s_cfg.gyro_reverse);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_STEER_REVERSE, s_cfg.steer_reverse);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_STEER_DEADBAND, s_cfg.steer_deadband);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_STEER_TRIM, s_cfg.steer_trim);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_SERVO_MIN_US, s_cfg.servo_min_us);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_SERVO_CENTER_US, s_cfg.servo_center_us);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_SERVO_MAX_US, s_cfg.servo_max_us);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_HEADING_HOLD_P, s_cfg.hold_p);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_GYRO_DLPF, s_cfg.gyro_dlpf);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_GYRO_FS, s_cfg.gyro_fs);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_GYRO_BOOT_OFF, s_cfg.gyro_boot_off);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_PROFILE, s_cfg.profile);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_LEDS_ON, s_cfg.leds_on);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_LEDS_COLOR, (int32_t)s_cfg.leds_color);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_LEDS_BRIGHT, s_cfg.leds_bright);
    if (ret == ESP_OK) ret = nvs_set_blob(handle, CFG_LIGHT_ZONES_V2, s_cfg.light_zones, sizeof(s_cfg.light_zones));
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_LIGHT_ZONE_N, s_cfg.light_zone_n);
    /* Port settings persist with the rest of the config; GPS session stats
     * are deliberately NOT written here - gps.c owns their NVS keys and
     * flushes them on its own schedule (run end / 60 s dirty timer). */
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_XTRA_MODE, s_cfg.xtra_mode);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_XTRA_PIN, s_cfg.xtra_pin);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_GPS_UNITS, s_cfg.gps_units);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_LIGHT_BRAKE_AXIS, s_cfg.light_brake_axis);
    if (ret == ESP_OK) ret = nvs_set_i32(handle, CFG_LIGHT_BRAKE_G, s_cfg.light_brake_g);
    if (ret == ESP_OK) ret = nvs_set_blob(handle, CFG_GYRO_Z_OFFSET, &s_cfg.gyro_z_offset, sizeof(s_cfg.gyro_z_offset));
    if (ret == ESP_OK) ret = nvs_set_str(handle, CFG_DEVICE_NAME, s_cfg.device_name);

    if (ret == ESP_OK) {
        ret = nvs_commit(handle);
    }
    nvs_close(handle);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Config saved to NVS");
    } else {
        ESP_LOGE(TAG, "Config save failed: %s", esp_err_to_name(ret));
    }
    return ret;
}


void config_apply_defaults(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.version = DEF_CFG_VERSION;
    s_cfg.gyro_gain = DEF_GYRO_GAIN;
    s_cfg.gyro_mode = DEF_GYRO_MODE;
    s_cfg.gyro_reverse = DEF_GYRO_REVERSE;
    s_cfg.steer_reverse = DEF_STEER_REVERSE;
    s_cfg.steer_deadband = DEF_STEER_DEADBAND;
    s_cfg.steer_trim = DEF_STEER_TRIM;
    s_cfg.servo_min_us = DEF_SERVO_MIN_US;
    s_cfg.servo_center_us = DEF_SERVO_CENTER_US;
    s_cfg.servo_max_us = DEF_SERVO_MAX_US;
    s_cfg.gyro_z_offset = 0.0f;
    s_cfg.hold_p = DEF_HEADING_HOLD_P;
    s_cfg.gyro_dlpf = DEF_GYRO_DLPF;
    s_cfg.gyro_fs = DEF_GYRO_FS;
    s_cfg.gyro_boot_off = DEF_GYRO_BOOT_OFF;
    s_cfg.profile = DEF_PROFILE;
    s_cfg.leds_on = DEF_LEDS_ON;
    s_cfg.leds_color = DEF_LEDS_COLOR;
    s_cfg.leds_bright = DEF_LEDS_BRIGHT;
    memset(s_cfg.light_zones, 0, sizeof(s_cfg.light_zones));
    s_cfg.light_zone_n = 1;
    s_cfg.light_zones[0].role = LIGHT_ROLE_STATIC;
    s_cfg.light_zones[0].count = 3;
    s_cfg.light_zones[0].color = DEF_LEDS_COLOR;
    s_cfg.light_zones[0].bright = DEF_LEDS_BRIGHT;
    s_cfg.light_zones[0].brake_bright = 100;
    s_cfg.light_brake_axis = DEF_LIGHT_BRAKE_AXIS;
    s_cfg.light_brake_g = DEF_LIGHT_BRAKE_G;
    s_cfg.xtra_mode = DEF_XTRA_MODE;
    s_cfg.xtra_pin = DEF_XTRA_PIN;
    s_cfg.gps_units = DEF_GPS_UNITS;
    s_cfg.device_name[0] = '\0';
}

esp_err_t config_set_from_json(cJSON *root)
{
    if (!root || !cJSON_IsObject(root)) {
        return ESP_ERR_INVALID_ARG;
    }

    cJSON *item;
    bool changed = false;

#define UPDATE_I32(key, field, minv, maxv)                                              \
    do {                                                                                \
        item = cJSON_GetObjectItem(root, key);                                          \
        if (item && cJSON_IsNumber(item)) {                                             \
            int32_t val = (int32_t)item->valueint;                                      \
            if (val < (minv)) val = (minv);                                             \
            if (val > (maxv)) val = (maxv);                                             \
            if (s_cfg.field != val) { s_cfg.field = val; changed = true; }              \
        }                                                                               \
    } while (0)

    UPDATE_I32(CFG_GYRO_GAIN, gyro_gain, 0, 500);
    UPDATE_I32(CFG_GYRO_MODE, gyro_mode, 0, 1);
    UPDATE_I32(CFG_GYRO_REVERSE, gyro_reverse, 0, 1);
    UPDATE_I32(CFG_STEER_REVERSE, steer_reverse, 0, 1);
    UPDATE_I32(CFG_STEER_DEADBAND, steer_deadband, 0, 50);
    UPDATE_I32(CFG_STEER_TRIM, steer_trim, -100, 100);
    UPDATE_I32(CFG_SERVO_MIN_US, servo_min_us, 100, 4000);
    UPDATE_I32(CFG_SERVO_CENTER_US, servo_center_us, 100, 4000);
    UPDATE_I32(CFG_SERVO_MAX_US, servo_max_us, 100, 4000);
    UPDATE_I32(CFG_HEADING_HOLD_P, hold_p, 0, 500);
    UPDATE_I32(CFG_PROFILE, profile, 0, 3);
    UPDATE_I32(CFG_LEDS_ON, leds_on, 0, 1);
    UPDATE_I32(CFG_LEDS_BRIGHT, leds_bright, 0, 100);

    /* Zone list: array of {role, count, color, bright}. Wire order = list
     * order. The total LED count is clamped to the frame buffer ceiling by
     * trimming each zone's count as the budget runs out. */
    item = cJSON_GetObjectItem(root, CFG_LIGHT_ZONES);
    if (item && cJSON_IsArray(item)) {
        int n = cJSON_GetArraySize(item);
        if (n > LIGHT_ZONES_MAX) n = LIGHT_ZONES_MAX;
        light_zone_t buf[LIGHT_ZONES_MAX];
        memset(buf, 0, sizeof(buf));
        int used = 0;
        int total = 0;
        for (int i = 0; i < n; i++) {
            cJSON *e = cJSON_GetArrayItem(item, i);
            if (!e || !cJSON_IsObject(e)) continue;
            cJSON *jr = cJSON_GetObjectItem(e, "role");
            cJSON *jc = cJSON_GetObjectItem(e, "count");
            cJSON *jl = cJSON_GetObjectItem(e, "color");
            cJSON *jb = cJSON_GetObjectItem(e, "bright");
            cJSON *jbb = cJSON_GetObjectItem(e, "brake_bright");
            if (!cJSON_IsNumber(jr) || !cJSON_IsNumber(jc) ||
                !cJSON_IsNumber(jl) || !cJSON_IsNumber(jb)) continue;
            light_zone_t z;
            z.role = jr->valueint;
            if (z.role < LIGHT_ROLE_STATIC) z.role = LIGHT_ROLE_STATIC;
            if (z.role > LIGHT_ROLE_F1) z.role = LIGHT_ROLE_F1;
            z.count = jc->valueint;
            if (z.count < 0) z.count = 0;
            if (z.count > 24) z.count = 24;
            int32_t cv = jl->valueint;
            if (cv < 0) cv = 0;
            if (cv > 0xFFFFFF) cv = 0xFFFFFF;
            z.color = (uint32_t)cv;
            z.bright = jb->valueint;
            if (z.bright < 0) z.bright = 0;
            if (z.bright > 100) z.bright = 100;
            z.brake_bright = cJSON_IsNumber(jbb) ? jbb->valueint : 100;
            if (z.brake_bright < 0) z.brake_bright = 0;
            if (z.brake_bright > 100) z.brake_bright = 100;
            if (total + z.count > LEDS_MAX) z.count = LEDS_MAX - total;
            if (z.count < 0) z.count = 0;
            buf[used++] = z;
            total += z.count;
        }
        bool diff = (s_cfg.light_zone_n != used);
        if (!diff) {
            for (int i = 0; i < used && !diff; i++) {
                diff = memcmp(&s_cfg.light_zones[i], &buf[i], sizeof(light_zone_t)) != 0;
            }
        }
        if (diff) {
            memcpy(s_cfg.light_zones, buf, sizeof(buf));
            s_cfg.light_zone_n = used;
            changed = true;
        }
    }

    /* Port: mode 3 (throttle) is reserved and not accepted until it exists.
     * xtra_pin is only range-clamped here - semantic validation (strap pins,
     * console pins, in-use pins) happens in the port layer, which can reject
     * the change and leave the previously running configuration in place. */
    UPDATE_I32(CFG_XTRA_MODE, xtra_mode, 0, 2);
    UPDATE_I32(CFG_XTRA_PIN, xtra_pin, 0, 45);
    UPDATE_I32(CFG_GPS_UNITS, gps_units, 0, 1);
    UPDATE_I32(CFG_LIGHT_BRAKE_AXIS, light_brake_axis, 0, 5);
    UPDATE_I32(CFG_LIGHT_BRAKE_G, light_brake_g, 10, 200);

#undef UPDATE_I32

    item = cJSON_GetObjectItem(root, CFG_GYRO_Z_OFFSET);
    if (item && cJSON_IsNumber(item)) {
        float val = (float)item->valuedouble;
        if (s_cfg.gyro_z_offset != val) { s_cfg.gyro_z_offset = val; changed = true; }
    }

    /* Advanced sensor settings: only discrete valid values are accepted */
    item = cJSON_GetObjectItem(root, CFG_GYRO_DLPF);
    if (item && cJSON_IsNumber(item)) {
        int32_t val = (int32_t)item->valueint;
        if (val == 5 || val == 10 || val == 21 || val == 44) {
            if (s_cfg.gyro_dlpf != val) { s_cfg.gyro_dlpf = val; changed = true; }
        }
    }
    item = cJSON_GetObjectItem(root, CFG_GYRO_FS);
    if (item && cJSON_IsNumber(item)) {
        int32_t val = (int32_t)item->valueint;
        if (val == 250 || val == 500 || val == 1000 || val == 2000) {
            if (s_cfg.gyro_fs != val) { s_cfg.gyro_fs = val; changed = true; }
        }
    }
    item = cJSON_GetObjectItem(root, CFG_GYRO_BOOT_OFF);
    if (item && cJSON_IsNumber(item)) {
        int32_t val = (int32_t)item->valueint;
        if (val != 0 && val != 1) val = 0;
        if (s_cfg.gyro_boot_off != val) { s_cfg.gyro_boot_off = val; changed = true; }
    }
    item = cJSON_GetObjectItem(root, CFG_LEDS_COLOR);
    if (item && cJSON_IsNumber(item)) {
        int32_t val = (int32_t)item->valueint;
        if (val < 0) val = 0;
        if (val > 0xFFFFFF) val = 0xFFFFFF;
        if (s_cfg.leds_color != (uint32_t)val) { s_cfg.leds_color = (uint32_t)val; changed = true; }
    }

    /* NOTE: the JSON/API field is "device_name" (what both web pages send and
     * what get_config returns); CFG_DEVICE_NAME is the NVS key ("dev_name") -
     * they are deliberately different strings. */
    item = cJSON_GetObjectItem(root, "device_name");
    if (item && cJSON_IsString(item)) {
        /* Sanitize: strip control chars, trim spaces, cap at 20 chars so the
         * derived AP SSID (gyroX-<name>) stays within the 32-char limit. */
        char clean[sizeof(s_cfg.device_name)];
        size_t out = 0;
        const char *p = item->valuestring;
        while (*p == ' ') p++;
        for (; *p && out < sizeof(clean) - 1; p++) {
            unsigned char c = (unsigned char)*p;
            if (c < 0x20 || c == 0x7f || c == '"' || c == '\\') continue;
            clean[out++] = (char)c;
        }
        while (out > 0 && clean[out - 1] == ' ') out--;
        clean[out] = '\0';
        if (strcmp(s_cfg.device_name, clean) != 0) {
            strncpy(s_cfg.device_name, clean, sizeof(s_cfg.device_name) - 1);
            s_cfg.device_name[sizeof(s_cfg.device_name) - 1] = '\0';
            changed = true;
        }
    }

    if (changed) {
        return config_save();
    }
    return ESP_OK;
}
