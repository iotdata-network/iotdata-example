// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/*
 * IoT Sensor Telemetry Protocol
 * Copyright(C) 2026 Matthew Gream (https://libiotdata.org)
 *
 * survey_lora_esp32
 *
 */

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wnested-externs"
#pragma GCC diagnostic ignored "-Wredundant-decls"

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#pragma GCC diagnostic pop

// -----------------------------------------------------------------------------------------------------------------------------------------
// EXAMPLE config + hardware
// -----------------------------------------------------------------------------------------------------------------------------------------

#ifndef IOTDATA_NODE_CONFIG_LORA_ADDRESS
#define IOTDATA_NODE_CONFIG_LORA_ADDRESS LORA_E22_ADDRESS_MONITOR
#endif

#include "iotdata_config.h"
#include "iotdata_hardware.h"

// -----------------------------------------------------------------------------------------------------------------------------------------
// TUNABLE
// -----------------------------------------------------------------------------------------------------------------------------------------

#ifndef SURVEY_AUTO_MS
#define SURVEY_AUTO_MS ((uint32_t)iotdata_node_config_u16(SURVEY_AUTO_S) * 1000u)
#endif
#ifndef CONSOLE_DRAIN_MS
#define CONSOLE_DRAIN_MS 100 /* let the console flush before a restart     */
#endif
#ifndef RECEIVE_POLL_MS
#define RECEIVE_POLL_MS 10 /* polling during the recieve window */
#endif
#ifndef RESTART_MS
#define RESTART_MS 30000 /* duration of restart on failure */
#endif

/* The directive is short-lived and RE-ISSUED while the walk continues, rather than issued once for
   an optimistic duration. Re-issue is idempotent by design -- a relay already holding the id passes
   it on and carries on unchanged -- and the useful consequence is the one that matters in a field:
   switch this node off, or walk out of range, and every relay stops surveying by itself within
   SURVEY_DURATION_M. Nobody has to remember to tell them.

   THE LIFETIME IS DERIVED, not chosen. It only has to outlast a few missed re-issues, and a walk
   goes to the edge of coverage on purpose -- so the relay most likely to miss one is exactly the
   relay worth keeping. Three intervals tolerates two consecutive misses. What this number really
   governs is how long relays keep spending airtime AFTER the walk ends; the cadence that actually
   costs airtime during it is SURVEY_BATCH_S. */
#define SURVEY_LOOP_MS        100u
#define SURVEY_FIX_REFRESH_MS 5000u  /* how often to look for a newer fix */
#define SURVEY_FIX_STALE_MS   60000u /* after this, report NO position rather than an old one */
#define SURVEY_LIVENESS_MS    30000u

// -----------------------------------------------------------------------------------------------------------------------------------------
// HARDWARE
// -----------------------------------------------------------------------------------------------------------------------------------------

// AE GEN LORA I2C --> BME280
// (A) SDA -> (4) SDA
// (B) SCL -> (3) SCL
// (C) VCC -> (1) VCC + (5) CSB
// (D) GND -> (2) GND + (6) SD0

#define PIN_DEVICE_UART_TX    PIN_E22_RXD
#define PIN_DEVICE_UART_RX    PIN_E22_TXD
#define PIN_DEVICE_LORA_AUX   PIN_E22_AUX
#define PIN_DEVICE_LORA_M0    PIN_E22_M0
#define PIN_DEVICE_LORA_M1    PIN_E22_M1
#define PIN_DEVICE_I2C_SDA    PIN_I2C_SDA
#define PIN_DEVICE_I2C_SCL    PIN_I2C_SCL

#define GNSS_UART_PORT        UART_NUM_0

#define PIN_GNSS_UART_TX      GPIO_NUM_1 /* -> module RX */
#define PIN_GNSS_UART_RX      GPIO_NUM_0 /* <- module TX */

/* The button. Circuit is the SDS's: VCC -> 10k -> GPIO <- button <- GND, so released reads HIGH and
   pressed reads LOW, and the module leaves the internal pull-up off because the external one does
   the work. GPIO3 is the last pin free on this board.
     single press   send a position packet, survey or no survey -- marking a spot is useful
                    on its own, and the packet is the same one either way
     double press   start a survey, or stop the one running
     long  (2s)     start automatic position reporting, or stop it -- also independent of
                    whether a survey is running
     xlong (8s)     cancel everything and reboot -- the only physical recovery on a node
                    with no console

   The SDS's 10s/20s long presses are retuned here: that was a sealed outdoor unit where an
   accidental press mattered more than a convenient one. This is a handheld being operated on
   purpose, and waiting ten seconds to do something deliberate is its own kind of wrong. */
#define PIN_BUTTON            PIN_I2C_SDA /* GPIO5 on the carrier map */
#define PIN_LED               PIN_I2C_SCL /* GPIO6 on the carrier map */

/* THE I2C PINS ARE THE CONTROLS NOW. There is no I2C sensor on this board, so the header's pull-ups
   were cut and a combined LED+button fitted in their place -- SDA takes the button, SCL drives the
   LED. That is what a handheld most needed: a survey was started and stopped blind, with the only
   confirmation being a monitor on a phone.
     button   one side to GND, the other to SDA with a 10k pull-up to VCC and 100nF to GND.
              Pressed reads LOW, which is why the driver leaves its internal pull-up off.
     LED      LED+ through 470R to VCC, LED- to SCL, with a 10k pull-up to VCC on the control side.
              ACTIVE LOW -- and that pull-up is what holds it dark while the pin floats at boot or
              in sleep, so a wedged app cannot leave it lit.
   GPIO3 is free again, having been the button's temporary home. */

// -----------------------------------------------------------------------------------------------------------------------------------------

#include "d_platform_esp32.h"
#include "d_common.h"
#include "d_format.h"
#include "d_module_version_esp32.h"
#include "d_firmware_esp32.h"
#include "d_console_esp32.h"
#include "d_readings.h"
#include "d_module_datastore_esp32.h"
#include "d_module_filestore_esp32.h"
#include "d_module_otaslot_esp32.h"
#include "d_module_inflate_esp32.h"
#include "d_module_hpatch.h"
#include "d_hardware_gpio.h"
#include "d_hardware_uart.h"
#include "d_hardware_timer.h"
#include "d_interface_e22900t22.h"
#include "d_interface_at6558.h"
#include "d_interface_button.h"
#include "d_interface_led.h"

// -----------------------------------------------------------------------------------------------------------------------------------------
// IOTDATA PROTOCOL + PLATFORM
// -----------------------------------------------------------------------------------------------------------------------------------------

/*
 * Strip everything except the encoder for a minimal ESP32 build:
 *   - NO_JSON:     no cJSON dependency
 *   - NO_DUMP:     no dump output
 *   - NO_PRINT:    no print output
 *   - NO_FLOATING: iotdata_float_t = int32_t (value * 100)
 */
#define IOTDATA_NO_JSON
#define IOTDATA_NO_DUMP
#define IOTDATA_NO_PRINT
#define IOTDATA_NO_FLOATING
#include "iotdata_variant.h"
#include "iotdata.h"
#include "iotdata.c"
#include "iotdata_mesh.h"
#include "iotdata_node.h"

// -----------------------------------------------------------------------------------------------------------------------------------------

#define IOTDATA_NODE_DIAGNOSTICS_FLUSH BLACKBOX_FLUSH_MANUAL /* never sleeps: flushed on the liveness interval, see app_exec_status */
#include "iotdata_node_platform.h"
static void _node_diagnostics_emit(const char *const line) {
    ESP_LOGI("app", "%s", line); // XXX
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// CONFIG
// -----------------------------------------------------------------------------------------------------------------------------------------

static bool on_lora_changed(const iotdata_node_config_row_t *row, const iotdata_node_config_value_t *was, const iotdata_node_config_info_t *info);
#define IOTDATA_NODE_CONFIG_LORA_NOTIFY on_lora_changed
#include "iotdata_node_config_device_e22900t22.h"
#include "iotdata_node_config_content.h"

#define IOTDATA_NODE_CONFIG_ENTRIES(X) \
    /*NAME  id  TYPE  min  max  default  flags  validate  notify */ \
    X(SURVEY_AUTO_S, 0x080, U16, 5, 3600, 30, 0, NULL, NULL, "seconds between automatic reports, once a long press turns them on") \
    IOTDATA_NODE_CONFIG_ENTRIES_LORA(X) \
    IOTDATA_NODE_CONFIG_ENTRIES_CONTENT(X)

#include "iotdata_node_config.h"

#include "iotdata_node_config_device_e22900t22.h"
static bool on_lora_changed(const iotdata_node_config_row_t *row, const iotdata_node_config_value_t *was, __attribute__((unused)) const iotdata_node_config_info_t *info) {
    ESP_LOGW("config", "%s changed (was %llu); the radio is configured once, so this needs a restart", row->name, (unsigned long long)was->u);
    return true;
}
#include "iotdata_node_config_content.h"

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static void _app_node_status(const uint16_t station, iotdata_node_status_t *const out);
static bool _app_node_transmit(const uint8_t *const packet, const size_t len);
static int _app_config_build(uint8_t *buf, size_t size, iotdata_node_partial_t *partial, const uint8_t *sel, size_t sellen);
static int _app_config_build_written(uint8_t *buf, size_t size);
static bool _app_config_apply(const uint8_t *buf, size_t len, bool *reboot_out);

// -----------------------------------------------------------------------------------------------------------------------------------------
// APP STATE
// -----------------------------------------------------------------------------------------------------------------------------------------

static const char *__tag_app = "app";

// -----------------------------------------------------------------------------------------------------------------------------------------

static filestore_esp32_t _state_filestore;
static iotdata_node_content_t _state_content;

static void app_content_begin(const uint32_t now_ms) {
    const bool enabled = iotdata_node_config_bool(CONTENT_ENABLED);
    const d_filestore_t *const be = enabled ? filestore_esp32_mount(&_state_filestore) : NULL;
    iotdata_node_content_init(&_state_content, be);
    iotdata_node_content_control_init(&_state_content, NULL); /* no OTA device: not a target yet */
    if (!enabled) {
        ESP_LOGI(__tag_app, "content: disabled -- the store will not be mounted");
        return;
    }
    if (be == NULL) {
        ESP_LOGW(__tag_app, "content: no store -- the `storage` partition would not mount");
        return;
    }
    const int offered = iotdata_node_content_begin(&_state_content, now_ms);
    uint32_t total = 0u, used = 0u;
    (void)filestore_esp32_info(&_state_filestore, &total, &used);
    ESP_LOGI(__tag_app, "content: %" PRIu32 " file(s), %d offered, %u owned, %" PRIu32 " of %" PRIu32 " bytes used", iotdata_node_content_count(&_state_content), offered, (unsigned)_state_content.owns, used, total);
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static iotdata_node_control_result_t app_node_control(__attribute__((unused)) const uint16_t station, const uint8_t subject, const uint8_t action, const uint8_t *const val, const uint8_t vlen, const uint32_t now_ms,
                                                      const char **const reason) {
    switch (subject) {
    /* The recorder's own API answers the narrower "was it mine?", and has no refusal to express;
       content's answers all three, so a store that is not mounted or an update switched off comes
       back REFUSED with its condition rather than counted as a serviced command. */
    case IOTDATA_NODE_SUBJECT_RECORDER:
        return iotdata_node_control_result_of(iotdata_node_diagnostics_control(subject, action, val, vlen));
    case IOTDATA_NODE_SUBJECT_STORE:
        return iotdata_node_content_control(subject, action, val, vlen, now_ms, reason);
    default:
        return IOTDATA_NODE_CONTROL_RESULT_UNKNOWN; /* not ours: the node layer counts it unknown */
    }
}

/* ADVERTISED WHETHER OR NOT THE STORE MOUNTED, because the handler answers either way -- a node
   that dropped a word when a partition failed would look like one running older firmware. */
static const uint8_t _state_control_actions[] = { IOTDATA_NODE_DIAGNOSTICS_CONTROL_ACTION_PAIRS IOTDATA_NODE_CONTENT_CONTROL_ACTION_PAIRS };
#define APP_CONTROL_ACTIONS_COUNT ((uint8_t)(sizeof(_state_control_actions) / 2u))

/* Before the state struct that holds a survey_t. It takes this board's answers -- how a packet is
   built, how the radio is brought up -- as function POINTERS, resolved where the config literal is
   initialised in app_init(), so it needs none of them in scope here. */
#include "app_survey.h"

#define STATE_MAGIC 0xB1E28003UL
#define STATE_TAG   0xB1E28004UL

typedef struct {
    _RTC_DATA_STAMP_ENTRY;
    iotdata_node_version_caps_t caps;
    iotdata_node_t node;
    uint32_t restarts;  /* boots since the last cold boot                  */
    uint32_t cycles;    /* wake cycles since the last restart              */
    uint32_t tx_count;  /* packets transmitted                             */
    uint32_t tx_errors; /* packets the radio would not take                */
    int16_t battery_mv; /* last reading, for the charging trend bit        */
    bool lora_present;  /* E22 NVM configuration verified this power cycle */
    bool gnss_present;  /* the AT6558 answered a product query at cold boot  */
    uint32_t rx_count;  /* frames heard, of anything, from anyone */
    bool fix_valid;
    uint32_t fix_at_ms, fix_last_ms; /* when it was taken, and when we last looked */
    iotdata_mesh_diag_position_t fix;
    survey_t survey; /* the instrument: see app_survey.h */
} state_operating_t;

typedef struct {
    datastore_t datastore;
    iotdata_node_state_t node;
    iotdata_node_settings_t settings; /* the PROTOCOL's own: station id, reporting, receive */
    const iotdata_node_params_t iotdata_node_cfg;
} state_running_t;

static _RTC_DATA_STRUCT state_operating_t _state_operating;
static state_running_t _state_running = { .iotdata_node_cfg = {
                                              .caps = &_state_operating.caps,
                                              .status = _app_node_status,
                                              .tx = _app_node_transmit,
                                              .control = app_node_control,
                                              .control_actions = _state_control_actions,
                                              .control_actions_count = APP_CONTROL_ACTIONS_COUNT,
                                              .diag = IOTDATA_NODE_DIAGNOSTICS_PULL,
                                              .receive_every_s = IOTDATA_NODE_RECEIVE_EVERY_S,
                                              .receive_window_s = IOTDATA_NODE_RECEIVE_WINDOW_S,
                                              .settings = &_state_running.settings,
                                              .state = &_state_running.node,
                                              .config_build = _app_config_build,
                                              .config_build_written = _app_config_build_written,
                                              .config_apply = _app_config_apply,
                                              .packet_max = LORA_PACKET_SIZE_MAX,
                                              /* AN INSTRUMENT ORIGINATES NO TELEMETRY. This node
                                                 reports what it HEARS, through SURVEY's own control
                                                 records, and never encodes a data packet -- there is
                                                 no iotdata_encode_begin in this app. So its produced
                                                 set is empty, stated rather than defaulted. */
                                              .variants_produced = IOTDATA_NODE_VARIANT_PRODUCES_NONE,
                                              .receive_always = true, /* it listens continuously, so any command finds it */
                                          } };

static const struct {
    state_operating_t *const operating;
    state_running_t *const running;
} app_state = { .operating = &_state_operating, .running = &_state_running };

// -----------------------------------------------------------------------------------------------------------------------------------------

static int _app_config_build(uint8_t *const buf, const size_t size, iotdata_node_partial_t *const partial, const uint8_t *const sel, const size_t sellen) {
    return iotdata_node_config_encode(buf, size, partial, sel, sellen);
}
/* the reply to a write: the rows it named, not the whole table */
static int _app_config_build_written(uint8_t *const buf, const size_t size) {
    return iotdata_node_config_encode_written(buf, size);
}

static bool _app_config_apply(const uint8_t *const buf, const size_t len, bool *const reboot_out) {
    return iotdata_node_config_apply(buf, len, &app_state.running->datastore, reboot_out);
}

static void _app_node_status(__attribute__((unused)) const uint16_t station, iotdata_node_status_t *const out) {
    const state_operating_t *const s = app_state.operating;
    out->uptime_s = (uint32_t)(hw_time_ms() / 1000);
    out->reason = iotdata_node_reason_reset();
    out->has_heap = true;
    out->heap_free_bytes = (uint32_t)esp_get_free_heap_size();
    out->heap_min_bytes = (uint32_t)esp_get_minimum_free_heap_size();
    out->has_restarts = true;
    out->restarts = (uint16_t)s->restarts;
    /* AND WHAT IT DECLINED (I.26), from the node layer's counter rather than a second count here. */
    iotdata_node_counters_t c;
    iotdata_node_counters(&app_state.operating->node, &c);
    out->has_refused = true;
    out->refused = c.refused;
}

static bool _app_node_transmit(const uint8_t *const packet, const size_t len) {
    return app_state.operating->lora_present && lora_write_complete(packet, len, /*wait_complete=*/true) == ESP_OK;
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static bool _app_exec_transmit(const uint8_t *const buf, const size_t len) {
    return app_state.operating->lora_present && lora_write_complete(buf, len, /*wait_complete=*/true) == ESP_OK;
}

static bool _app_exec_position(iotdata_mesh_diag_position_t *const p) {
    if (!app_state.operating->fix_valid)
        return false;
    *p = app_state.operating->fix;
    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static void app_exec_receive(const uint32_t now_ms) {
    for (;;) {
        static uint8_t buf[IOTDATA_MAX_PACKET_SIZE]; // XXX
        int len = 0, rssi_dbm = LORA_RSSI_NONE;
        if (!app_state.operating->lora_present || lora_read(buf, sizeof(buf), &len, &rssi_dbm, SURVEY_LOOP_MS) != ESP_OK || len <= 0)
            return;
        // a downstream command for us: the node layer decides whether it is, and answers it
        bool reboot = false;
        if (iotdata_node_on_frame(&app_state.operating->node, buf, (size_t)len, now_ms, &reboot))
            ESP_LOGI(__tag_app, "node: acted on a downstream command");
        if (reboot) {
            ESP_LOGW(__tag_app, "node: REBOOT commanded -- restarting");
            iotdata_node_diagnostics_event(IOTDATA_NODE_BB_LC_STOP, 0);
            iotdata_node_diagnostics_flush();
            iotdata_node_state_flush(&app_state.running->node);
            hw_delay_ms_yieldable(CONSOLE_DRAIN_MS);
            esp_restart();
        }
        uint8_t variant = 0;
        uint16_t station = 0, sequence = 0;
        if (iotdata_mesh_peek_header(buf, len, &variant, &station, &sequence)) {
            /* a downstream frame names the station it is FOR and was sent by a gateway or relay, so
               it says nothing about how well that station is heard: not an observation */
            if (station != iotdata_node_station(&app_state.operating->node) && !iotdata_node_is_down(sequence)) {
                survey_observe(&app_state.operating->survey, station, sequence, rssi_dbm);
                app_state.operating->rx_count++;
            }
        }
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* Stricter than the driver's default, because a survey's whole worth is the position being right:
 *   quality >= 1  rejects GGA quality 6, the receiver's own ESTIMATE, which looks like a fix and
 *                 is not one -- the first fixes on this bench were exactly that;
 *   sats >= 4     a 3D solution needs four, and fewer is arithmetic rather than measurement;
 *   hdop_max 0    deliberately OFF. A poor fix is still evidence the node was there, and the HDOP
 *                 rides along in the TLV so the decision can be made later, with the whole map in
 *                 view, rather than here with one point in view.
 */
static const gnss_strategy_t survey_gnss_strategy = {
    /* SHORT, deliberately. The 45s default is for a node that gets ONE attempt before sleeping;
       this one retries every SURVEY_FIX_REFRESH_MS and the module keeps tracking regardless, so a
       long budget buys nothing and costs everything: gnss_read() blocks, so a cold start froze the
       whole node -- no receive, no button -- for the entire window. Fail fast, try again. */
    .fix_timeout_ms = 2500u, .nmea_timeout_ms = 1000u, .max_fix_retries = 0, .min_satellites = 4, .min_quality = GNSS_QUALITY_GPS, .hdop_max = 0.0f,
};

static void app_exec_refresh_gnss(void) {
    if (app_state.operating->gnss_present && (hw_time_ms() - app_state.operating->fix_last_ms) >= SURVEY_FIX_REFRESH_MS) {
        app_state.operating->fix_last_ms = hw_time_ms();
        gnss_reading_t r;
        if (gnss_read(&r, GNSS_READ_POSN, &survey_gnss_strategy) == ESP_OK) {
            app_state.operating->fix.latitude_e7 = (int32_t)(r.latitude * 1e7);
            app_state.operating->fix.longitude_e7 = (int32_t)(r.longitude * 1e7);
            app_state.operating->fix.altitude_m = (int16_t)(r.altitude + (r.altitude < 0.0f ? -0.5f : 0.5f));
            app_state.operating->fix_at_ms = hw_time_ms();
            if (!app_state.operating->fix_valid) {
                app_state.operating->fix_valid = true;
                ESP_LOGI(__tag_app, "gnss: fix %.6f,%.6f alt=%dm sats=%u hdop=%.1f", r.latitude, r.longitude, (int)app_state.operating->fix.altitude_m, (unsigned)r.satellites, (double)r.hdop);
            }
        } else {
            if (app_state.operating->fix_valid && (hw_time_ms() - app_state.operating->fix_at_ms) >= SURVEY_FIX_STALE_MS) {
                app_state.operating->fix_valid = false;
                ESP_LOGW(__tag_app, "gnss: no fix for %us -- reports will carry no position rather than an old one", (unsigned)(SURVEY_FIX_STALE_MS / 1000u));
            }
        }
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static void app_exec_status(void) {
    static uint32_t last_ms = 0;
    const uint32_t now = hw_time_ms();
    if (last_ms == 0 || (now - last_ms) >= SURVEY_LIVENESS_MS) {
        last_ms = now;
        ESP_LOGI(__tag_app, "alive: rx=%" PRIu32 " heard=%" PRIu32 " (dropped %" PRIu32 ") tx=%" PRIu32 " errors=%" PRIu32 " | survey=%s auto=%s fix=%s", app_state.operating->rx_count, app_state.operating->survey.obs_total,
                 app_state.operating->survey.obs_dropped, app_state.operating->tx_count, app_state.operating->tx_errors, app_state.operating->survey.active ? "on" : "off", app_state.operating->survey.auto_report ? "on" : "off",
                 app_state.operating->fix_valid ? "yes" : "no");
        iotdata_node_diagnostics_flush();
        iotdata_node_state_flush(&app_state.running->node);
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

// The startup reports -- VERSION and VARIANT by default, read off the settings -- sent once the
// radio has settled, one per pass so the receiver is never held off, each a gap after the last:
// receivers split frames on idle time, up to 100ms behind a USB dongle. Always on, so owed on every
// boot, as the relay does. Given up after a few refusals, and a receiver can still ask (`vers`).
#ifndef STARTUP_REPORT_DELAY_MS
#define STARTUP_REPORT_DELAY_MS 2000
#endif
#ifndef STARTUP_REPORT_GAP_MS
#define STARTUP_REPORT_GAP_MS 300
#endif
static uint16_t _startup_owed; /* bit N = system TLV N still to report */
static uint8_t _startup_fails;
static uint32_t _startup_next_ms;

static void app_exec_startup(const uint32_t now_ms) {
    if (_startup_owed == 0u || !app_state.operating->lora_present || (int32_t)(now_ms - _startup_next_ms) < 0)
        return;
    for (uint8_t t = 0; t < IOTDATA_NODE_TLV_SYSTEM_COUNT; t++)
        if ((_startup_owed & (uint16_t)(1u << t)) != 0u) {
            if (iotdata_node_report(&app_state.operating->node, t)) {
                _startup_owed &= (uint16_t)~(1u << t);
                ESP_LOGI(__tag_app, "startup: reported %s", iotdata_node_tlv_name(t));
            } else if (++_startup_fails >= 3u) {
                ESP_LOGW(__tag_app, "startup: giving up on reports 0x%04" PRIX16, _startup_owed);
                _startup_owed = 0u;
            }
            break;
        }
    _startup_next_ms = now_ms + STARTUP_REPORT_GAP_MS;
}

bool app_exec(void) {
    for (;;) {
        const uint32_t now_ms = hw_time_ms();
        iotdata_node_diagnostics_tick(now_ms); /* clock + canary */
        (void)iotdata_node_content_tick(&_state_content, now_ms);
        app_exec_receive(now_ms);
        app_exec_startup(now_ms);
        (void)esp_task_wdt_reset();
        app_exec_refresh_gnss();
        survey_poll(&app_state.operating->survey);
        app_exec_status();
        app_state.operating->cycles++;
    }
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* The node layer's boot lines, in this application's logging -- see iotdata_node_platform_print_fn.
   PLATFORM_LOG_* is an ordered ceiling (ERROR 1 < WARN 2 < INFO 3). */
static void survey_platform_print(const platform_log_level_t level, const char *const what, const char *const detail) {
    if (level <= PLATFORM_LOG_WARN)
        ESP_LOGW(__tag_app, "%s: %s", what, detail);
    else
        ESP_LOGI(__tag_app, "%s: %s", what, detail);
}

/* THE FITTED HARDWARE PROBE, cold boot only, called through the caps hook -- see
   iotdata_node_platform_caps_fn. It also records `gnss_present`, which is this application's own
   fact about the same probe and has nowhere better to be set. */
static void survey_platform_caps(iotdata_node_version_caps_t *const caps) {
    if ((app_state.operating->gnss_present = (gnss_setup(&gnss_config_default) == ESP_OK)))
        iotdata_node_version_caps_add(caps, IOTDATA_NODE_VERSION_CAPS_SENSOR, IOTDATA_NODE_VERSION_SENSOR_GNSS);
    else
        ESP_LOGW(__tag_app, "gnss: no module answered on tx=GPIO%d rx=GPIO%d", (int)PIN_GNSS_UART_TX, (int)PIN_GNSS_UART_RX);
}

bool app_init(void) {

    const esp_reset_reason_t reset_reason = esp_reset_reason();
    const bool restarted = (reset_reason != ESP_RST_DEEPSLEEP);

    ESP_LOGI(__tag_app, "iotdata lora survey instrument: listens continuously, reports on demand");
    ESP_LOGI(__tag_app, "boot: reset_reason=%d %s", (int)reset_reason, reset_reason_str(reset_reason));

    if (!iotdata_node_platform_diagnostics_begin(_node_diagnostics_emit))
        ESP_LOGW(__tag_app, "diag: the recorder did not start");

    if (reset_reason == ESP_RST_BROWNOUT && _RTC_DATA_VALID(app_state.operating, STATE_MAGIC) && app_state.operating->battery_mv > 0)
        ESP_LOGE(__tag_app, "boot: BROWNOUT -- the last reading before it was %dmV", (int)app_state.operating->battery_mv);

    if (restarted)
        app_state.operating->restarts++; /* zeroed below on a cold boot, as the template does */
    /* THIS BLOCK IS WHY THE SHARED BOOT STEPS ARE TWO FUNCTIONS AND NOT ONE (2026-11-27): the
       brownout line above has to read the RTC struct BEFORE this wipes it, and the capability set
       lives inside that same struct -- so the recorder and the capabilities cannot be one call
       here. See iotdata_node_platform.h. */
    const bool cold_boot = IOTDATA_NODE_PLATFORM_COLD_BOOT(app_state.operating, STATE_MAGIC);
    if (cold_boot) {
        _RTC_DATA_INIT(app_state.operating, STATE_MAGIC);
        iotdata_node_identity_t identity;
        iotdata_node_init(&app_state.operating->node, iotdata_node_station_from_mac(&identity), NULL, 0u);
        char ibuf[IOTDATA_NODE_IDENTITY_STR_MAX + 1];
        if (identity.source == IOTDATA_NODE_IDENTITY_MAC)
            ESP_LOGI(__tag_app, "board: %s", iotdata_node_identity_str(ibuf, sizeof(ibuf), &identity));
        else
            ESP_LOGW(__tag_app, "board: %s", iotdata_node_identity_str(ibuf, sizeof(ibuf), &identity));
    }
    iotdata_node_attach(&app_state.operating->node, &app_state.running->iotdata_node_cfg); /* every boot: the node lives in RTC, its config does not */

    if (!iotdata_node_platform_begin(&(const iotdata_node_platform_conf_t){
            .caps = &app_state.operating->caps,
            .caps_fn = survey_platform_caps,
            .cold_boot = cold_boot,
            .print_fn = survey_platform_print,
        }))
        return false;

    // protocol settings start from defaults with or without a store to load over them
    iotdata_node_settings_defaults(&app_state.running->settings, iotdata_node_station(&app_state.operating->node));

    if (datastore_open(&app_state.running->datastore, "iotdata")) {
        iotdata_node_state_init(&app_state.running->node, &app_state.running->datastore, "state");
        if (!iotdata_node_settings_attach(&app_state.running->settings, &app_state.running->node))
            ESP_LOGW(__tag_app, "state: settings block not registered -- protocol settings will not persist");
        if (!iotdata_node_bind(&app_state.operating->node, &app_state.running->node, STATE_TAG))
            ESP_LOGW(__tag_app, "state: persistence failed (bind STATE_TAG)");
        const bool restored = iotdata_node_state_load(&app_state.running->node);
        char sbuf[IOTDATA_NODE_STATE_STR_MAX + 1];
        ESP_LOGI(__tag_app, "state: %s, %s", restored ? "restored" : "defaulted", iotdata_node_state_str(&app_state.running->node, sbuf, sizeof(sbuf)));
        if (!iotdata_node_state_fits(&app_state.running->node))
            ESP_LOGE(__tag_app, "state: the registered blocks do not fit -- NOTHING will persist");
        if (iotdata_node_station_restore(&app_state.operating->node, &app_state.running->settings))
            ESP_LOGI(__tag_app, "node: station=%" PRIu16 " restored from settings", iotdata_node_station(&app_state.operating->node));
        if (!iotdata_node_config_load(&app_state.running->datastore))
            ESP_LOGI(__tag_app, "config: nothing stored yet -- every row at its default");
    } else
        ESP_LOGW(__tag_app, "state: persistence disabled (no datastore)");

    for (uint8_t t = 0; t < IOTDATA_NODE_TLV_SYSTEM_COUNT; t++)
        if (iotdata_node_tlv_is_reportable(t) && iotdata_node_settings_at_startup(&app_state.running->settings, t))
            _startup_owed |= (uint16_t)(1u << t);
    _startup_next_ms = (uint32_t)hw_time_ms() + STARTUP_REPORT_DELAY_MS;
    ESP_LOGI(__tag_app, "startup: reports owed 0x%04" PRIX16 " (%s boot)", _startup_owed, cold_boot ? (reset_reason == ESP_RST_USB ? "usb" : "cold") : "warm");

    static const survey_config_t survey_config = {
        .node = &_state_operating.node,
        .button_gpio = PIN_BUTTON,
        .led_gpio = PIN_LED,
        .send = _app_exec_transmit,
        .position = _app_exec_position,
        .tx_count = &_state_operating.tx_count,
        .tx_errors = &_state_operating.tx_errors,
    };
    (void)survey_init(&app_state.operating->survey, &survey_config);

    lora_config_t cfg;
    iotdata_node_config_lora_apply(&cfg);
    esp_log_level_set(__tag_device_e22900t22, cfg.debug ? ESP_LOG_DEBUG : ESP_LOG_INFO);
    if ((app_state.operating->lora_present = (lora_setup(&cfg) == ESP_OK)) && lora_start() == ESP_OK)
        ESP_LOGI(__tag_app, "lora: listening continuously on uart%d", (int)E22_UART_PORT);
    else {
        app_state.operating->lora_present = false;
        ESP_LOGE(__tag_app, "lora: would not start -- this node can neither hear nor be heard");
    }

    if (app_state.operating->gnss_present) {
        if (gnss_start() == ESP_OK) {
            ESP_LOGI(__tag_app, "gnss: running continuously on uart%d (tx=GPIO%d rx=GPIO%d)", (int)GNSS_UART_PORT, (int)PIN_GNSS_UART_TX, (int)PIN_GNSS_UART_RX);
        } else {
            app_state.operating->gnss_present = false;
            ESP_LOGW(__tag_app, "gnss: would not start -- carrying on without a fix");
        }
    }

    app_content_begin(hw_time_ms());

    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void app_fail(void) {
    ESP_LOGE(__tag_app, "failed");
    iotdata_node_diagnostics_event(IOTDATA_NODE_BB_LC_STOP, 0);
    hw_delay_ms_yieldable(RESTART_MS);
    esp_restart();
}

// -----------------------------------------------------------------------------------------------------------------------------------------

void app_main(void) {

    setbuf(stdout, NULL);

    const esp_err_t wdt_err = esp_task_wdt_add(NULL);
    if (wdt_err != ESP_OK)
        ESP_LOGE(__tag_app, "task watchdog: subscribe failed: %s", esp_err_to_name(wdt_err));
    else
        ESP_LOGI(__tag_app, "task watchdog: subscribed (timeout=%ds)", CONFIG_ESP_TASK_WDT_TIMEOUT_S);

    if (!app_init() || !app_exec())
        app_fail();
}

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------
