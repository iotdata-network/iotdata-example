
// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

/*
 * IoT Sensor Telemetry Protocol
 * Copyright(C) 2026 Matthew Gream (https://libiotdata.org)
 *
 * BME280/LTR390 weather sensor on esp32
 *
 */

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#include "iotdata_config.h"
#include "iotdata_hardware.h"
#include "iotdata_node_sensor_mask.h" /* the bit contract this node's CONFIG row and CONTROL key share */

// AE GEN LORA I2C --> BME280/LTR390
// (A) SDA -> (4) SDA
// (B) SCL -> (3) SCL
// (C) VCC -> (1) VCC + (5) CSB
// (D) GND -> (2) GND + (6) SD0

// -----------------------------------------------------------------------------------------------------------------------------------------

#ifndef PACKET_VARIANT
#define PACKET_VARIANT IOTDATA_VSUITE_WEATHER_STATION
#endif

typedef struct {
    bool bme280_present; /* bme280_setup succeeded this power cycle */
    bool ltr390_present; /* ltr390_setup succeeded this power cycle */
} app_operating_t;

typedef struct {
    /* WHAT A TRIGGER ASKED FOR, 0 for none pending. In `running` and NOT in `operating`, which is
       the whole of the decision: `operating` is RTC-backed and survives a deep sleep, and a command
       that outlived the sleep it was heard in would fire a reading at some unrelated time later --
       to an operator who stopped waiting for it hours ago. A trigger is answered in the cycle that
       heard it or not at all. */
    uint8_t trigger_mask;
} app_running_t;

/* THE RANGE STARTS AT 1 AND THAT IS THE POINT, not an oversight about zero: a node you can silence
   with one byte over a radio link is a node you can lose. It would still beacon and still answer a
   REQUEST, so it would not look dead -- it would look like a sensor whose readings had stopped
   arriving, which is the most expensive thing on a bench to diagnose. The row's own range refuses
   0, so the mistake is impossible rather than merely unlikely.
 *
 * AND THE TRIGGER'S ZERO MEANS THE OPPOSITE -- "whatever you have" -- because there it is an absent
 * argument rather than a decision. iotdata_node_sensor_mask.h carries that asymmetry at length. */
#define APP_CONFIG_ENTRIES(X) \
    X(TRANSMIT_PERIOD_S, 0x080, U16, IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MIN_S, IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MAX_S, IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_S, 0, NULL, NULL, "how often a reading goes out") \
    X(SEND_MASK, 0x081, U8, 1, IOTDATA_NODE_SENSOR_MASK_ALL, IOTDATA_NODE_CONFIG_SENSOR_SEND_MASK, 0, NULL, NULL, "which sensor groups go on the air: 1 environment, 2 solar, 3 both")

/* THE APPLICATION'S ONE COMMAND. Declared as a macro because the template's node config is a const
   initialiser and this pointer has to be known where that is written -- see the note beside
   _iapp_control_app in the template. */
#define APP_CONTROL_APP_KEYS APP_CONTROL_MEASURE
#define APP_CONTROL_MEASURE  0x00u /* value: [mask:u8] of IOTDATA_NODE_SENSOR_MASK_*, 0 or absent = all */

_Static_assert(IOTDATA_NODE_CONFIG_SENSOR_SEND_MASK == IOTDATA_NODE_SENSOR_MASK_ALL, "the default in iotdata_config.h and IOTDATA_NODE_SENSOR_MASK_ALL have drifted apart");

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

#include "app_template_simple_lora_esp32.c"

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------

static const char *__tag_app = "app";

// -----------------------------------------------------------------------------------------------------------------------------------------

#if !defined(PIN_DEVICE_I2C_SDA) || !defined(PIN_DEVICE_I2C_SCL)
#error "must define all of PIN_DEVICE_I2C_SDA/PIN_DEVICE_I2C_SCL"
#endif
#include "d_hardware_i2c.h"
#include "d_interface_bme280.h"
#include "d_interface_ltr390.h"

static inline uint16_t ltr390_wm2_16bit(const float lux) {
#define LUX_PER_WM2_DAYLIGHT 126.7f
#define SOLAR_IRRADIANCE_MAX 1023.0f /* the field is 10 bits */
    const float wm2 = lux / LUX_PER_WM2_DAYLIGHT;
    return (uint16_t)lroundf(wm2 < 0.0f ? 0.0f : (wm2 > SOLAR_IRRADIANCE_MAX ? SOLAR_IRRADIANCE_MAX : wm2));
}

static inline uint8_t ltr390_uvi_8bit(const float uvi) {
#define SOLAR_UV_INDEX_MAX 15.0f /* the field is 4 bits  */
    return (uint8_t)lroundf(uvi < 0.0f ? 0.0f : (uvi > SOLAR_UV_INDEX_MAX ? SOLAR_UV_INDEX_MAX : uvi));
}

static bool packet_build(app_state_t *const as, iotdata_node_t *const node, uint8_t *const buf, size_t len, size_t *out, const uint16_t station, const uint16_t sequence, const bme280_reading_t *const reading_environment,
                         const ltr390_reading_t *const reading_ltr390, const battery_reading_t *const battery, uint8_t flags, const bool advertise_receive) {

    static iotdata_encoder_t enc;

    iotdata_status_t rc;
    if ((rc = iotdata_encode_begin(&enc, buf, len, PACKET_VARIANT, station, sequence)) != IOTDATA_OK) {
        ESP_LOGE(__tag_app, "encode_begin: %s", iotdata_strerror(rc));
        return false;
    }

    if (battery != NULL && (rc = iotdata_encode_battery(&enc, battery->percent, battery->charging)) != IOTDATA_OK)
        ESP_LOGW(__tag_app, "encode_battery: %s", iotdata_strerror(rc));

    if (reading_environment != NULL && (rc = iotdata_encode_environment(&enc, (iotdata_float_t)lroundf(reading_environment->temperature_c * 100.0f), (uint16_t)lroundf(reading_environment->pressure_hpa),
                                                                        (uint8_t)lroundf(reading_environment->humidity_pct))) != IOTDATA_OK) {
        ESP_LOGW(__tag_app, "encode_environment: %s", iotdata_strerror(rc));
        flags |= (uint8_t)(1U << VSUITE_FLAG_SENSOR_FAULTS);
    }

    if (reading_ltr390 != NULL && (rc = iotdata_encode_solar(&enc, ltr390_wm2_16bit(reading_ltr390->lux), ltr390_uvi_8bit(reading_ltr390->uvi))) != IOTDATA_OK) {
        ESP_LOGW(__tag_app, "encode_solar: %s", iotdata_strerror(rc));
        flags |= (uint8_t)(1U << VSUITE_FLAG_SENSOR_FAULTS);
    }

    if (flags != 0 && (rc = iotdata_encode_flags(&enc, flags)) != IOTDATA_OK)
        ESP_LOGW(__tag_app, "encode_flags: %s", iotdata_strerror(rc));

    if (advertise_receive && !iotdata_node_receive_append(node, &enc))
        ESP_LOGW(__tag_app, "encode_receive: no room");

    if ((rc = iotdata_encode_end(&enc, out)) != IOTDATA_OK) {
        ESP_LOGE(__tag_app, "encode_end: %s", iotdata_strerror(rc));
        return false;
    }
    return true;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

static uint16_t app_board_id(void) {
    static uint16_t cached = 0u;
    if (cached == 0u) {
        iotdata_node_identity_t identity;
        cached = iotdata_node_station_from_mac(&identity);
        char ibuf[IOTDATA_NODE_IDENTITY_STR_MAX + 1];
        if (identity.source == IOTDATA_NODE_IDENTITY_MAC)
            ESP_LOGI(__tag_app, "board: %s", iotdata_node_identity_str(ibuf, sizeof(ibuf), &identity));
        else
            ESP_LOGW(__tag_app, "board: %s", iotdata_node_identity_str(ibuf, sizeof(ibuf), &identity));
    }
    return cached;
}

#define QUIRK_BOARD_BME280_ADDR_77 0x769

static const bme280_config_t *app_bme280_config(void) {
    static bme280_config_t config = bme280_config_default;
    if (app_board_id() == QUIRK_BOARD_BME280_ADDR_77) {
        config.i2c_addr = 0x77;
        ESP_LOGW(__tag_app, "bme280: quirk for board %03X -- i2c address 0x%02X, not 0x%02X", QUIRK_BOARD_BME280_ADDR_77, config.i2c_addr, BME280_I2C_ADDR_DEFAULT);
    }
    return &config;
}

static const ltr390_config_t *app_ltr390_config(void) {
    static ltr390_config_t config = ltr390_config_default;
    return &config;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* ONE ROUND OF SENSOR READS, shared by the cadence and by a triggered reading -- which is the whole
   reason it is a function. Before 2026-12-07 these two blocks were inline in the cadence and there
   was no other caller; a trigger that read its sensors a second way would be a trigger whose frames
   could differ from the cadence's for reasons nobody could see on the wire. */
typedef struct {
    bme280_reading_t environment_storage;
    bme280_reading_t *environment; /* NULL: not asked for, not fitted, or it did not answer */
    ltr390_reading_t solar_storage;
    ltr390_reading_t *solar;
    uint8_t flags; /* VSUITE_FLAG_* the reads themselves earned, for the caller to merge */
} app_round_t;

/* `probe` RETRIES A SETUP THAT FAILED AT BOOT, and only the cadence does it: a triggered reading is
   somebody waiting on a radio link, so it works with the hardware the node already knows it has
   rather than spending that wait on an i2c probe that has already failed once. */
static void app_round_read(app_state_t *const as, const bool want_environment, const bool want_solar, const bool probe, app_round_t *const r) {
    r->environment = NULL;
    r->solar = NULL;
    r->flags = 0;

    if (want_environment) {
        if (!as->operating->bme280_present && probe)
            if (!(as->operating->bme280_present = (bme280_setup(app_bme280_config()) == ESP_OK)))
                bme280_diagnose();
        if (as->operating->bme280_present) {
            if (bme280_start() == ESP_OK) {
                r->environment = bme280_read(&r->environment_storage, 0, NULL) == ESP_OK ? &r->environment_storage : NULL;
                (void)bme280_stop();
            }
            if (r->environment == NULL) {
                ESP_LOGE(__tag_app, "bme280: detected, but no reading this cycle");
                r->flags |= (uint8_t)(1U << VSUITE_FLAG_SENSOR_FAULTS);
            }
        }
    }

    if (want_solar) {
        if (!as->operating->ltr390_present && probe)
            if (!(as->operating->ltr390_present = (ltr390_setup(&ltr390_config_default) == ESP_OK)))
                ltr390_diagnose();
        if (as->operating->ltr390_present) {
            if (ltr390_start() == ESP_OK) {
                r->solar = ltr390_read(&r->solar_storage, 0, NULL) == ESP_OK ? &r->solar_storage : NULL;
                (void)ltr390_stop();
            }
            if (r->solar == NULL) {
                ESP_LOGE(__tag_app, "ltr390: detected, but no reading this cycle");
                r->flags |= (uint8_t)(1U << VSUITE_FLAG_SENSOR_FAULTS);
            }
        }
    }
}

iapp_event_t app_exec__build_sensor_packet(app_state_t *const as, iotdata_node_t *const node, const uint32_t cycle, const bool battery_present, const battery_reading_t *const battery_reading, const int16_t battery_mv_was,
                                           uint8_t *const buf, const size_t len, const bool receive, size_t *const transmit) {

    uint8_t flags = 0;

    if (cycle == 0)
        flags |= (uint8_t)(1U << VSUITE_FLAG_RESTART_RECENT);

    /* THE POLICY DECIDES WHAT IS EVEN READ, not merely what is sent. A group the policy excludes
       has no reader on the far side, and reading it anyway costs a wake and three bus transactions
       on a battery. packet_build already omits a bundle whose reading is NULL, so gating the READ
       gates the wire as a consequence and there is no second place to keep in step. */
    const uint8_t policy = iotdata_node_config_u8(SEND_MASK);
    app_round_t sensors;
    app_round_read(as, iotdata_node_sensor_mask_permits(policy, IOTDATA_NODE_SENSOR_MASK_ENVIRONMENT), iotdata_node_sensor_mask_permits(policy, IOTDATA_NODE_SENSOR_MASK_SOLAR), cycle == 0, &sensors);
    bme280_reading_t *const reading_bme280 = sensors.environment;
    ltr390_reading_t *const reading_ltr390 = sensors.solar;
    flags = (uint8_t)(flags | sensors.flags);

    const bool measured = reading_bme280 != NULL || reading_ltr390 != NULL;
    if (!measured) {
        ESP_LOGE(__tag_app, "sensors: nothing answered this cycle");
        flags |= (uint8_t)(1U << VSUITE_FLAG_SENSOR_FAULTS);
    }

    /* --- battery --- */
    if (battery_present && battery_reading == NULL)
        flags |= (uint8_t)(1U << VSUITE_FLAG_SENSOR_FAULTS);
    if (battery_reading != NULL) {
        power_sample(battery_reading, reading_bme280 ? &reading_bme280->temperature_c : NULL, cycle, battery_mv_was, battery_reading->percent);
        if (battery_reading->percent <= BATTERY_PCT_LOW)
            flags |= (uint8_t)(1U << VSUITE_FLAG_BATTERY_DRAINING);
    }

    if (packet_build(as, node, buf, len, transmit, iotdata_node_station(node), iotdata_node_sequence(node), reading_bme280, reading_ltr390, battery_reading, flags, receive))
        ESP_LOGI(__tag_app, "packet: variant=%s station=%03" PRIX16 " sequence=%" PRIu16 " flags=0x%02" PRIX8 "%s", iotdata_vsuite_name(PACKET_VARIANT), iotdata_node_station(node), iotdata_node_sequence(node), flags,
                 receive ? " +receive" : "");
    else
        *transmit = 0;

    return IAPP_EV_OK;
}

// -----------------------------------------------------------------------------------------------------------------------------------------

#define TRANSMIT_PERIOD_MIN_S IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MIN_S

#ifndef TRANSMIT_PERIOD_S
#define TRANSMIT_PERIOD_S iotdata_node_config_u16(TRANSMIT_PERIOD_S)
#endif

void app_init_log__timing_and_build_info(__attribute__((unused)) app_state_t *const as, __attribute__((unused)) iotdata_node_t *const node, char *const buf, const size_t len) {
    snprintf(buf, len,
             "transmit every %us"
#ifdef NO_SLEEP_DEEP
             " (NO_SLEEP_DEEP -- DO NOT SHIP)"
#endif
             ,
             (unsigned)TRANSMIT_PERIOD_S);
}

iapp_event_t app_init_rtc__add_sensors_to_caps(app_state_t *const as, iotdata_node_t *const node, iotdata_node_version_caps_t *const caps) {
    if ((as->operating->bme280_present = (bme280_setup(app_bme280_config()) == ESP_OK)))
        iotdata_node_version_caps_add(caps, IOTDATA_NODE_VERSION_CAPS_SENSOR, IOTDATA_NODE_VERSION_SENSOR_BME280);
    if ((as->operating->ltr390_present = (ltr390_setup(app_ltr390_config()) == ESP_OK)))
        iotdata_node_version_caps_add(caps, IOTDATA_NODE_VERSION_CAPS_SENSOR, IOTDATA_NODE_VERSION_SENSOR_LTR390);
    return IAPP_EV_OK;
}

iapp_event_t app_sleep__delay(__attribute__((unused)) app_state_t *const as, __attribute__((unused)) iotdata_node_t *const node, uint32_t *const sleep_ms, __attribute__((unused)) const uint32_t start_ms, const uint32_t awake_ms,
                              __attribute__((unused)) const bool deep) {
    *sleep_ms = MAX_INT((TRANSMIT_PERIOD_S * 1000) - awake_ms, (TRANSMIT_PERIOD_MIN_S * 1000));
    return IAPP_EV_OK;
}

iapp_event_t app_exec__sleep_style(__attribute__((unused)) app_state_t *const as, __attribute__((unused)) iotdata_node_t *const node, __attribute__((unused)) const uint32_t start_ms) {
#ifdef NO_SLEEP_DEEP
    return IAPP_EV_SLEEP_LIGHT;
#else
    return IAPP_EV_SLEEP_DEEP;
#endif
}

// -----------------------------------------------------------------------------------------------------------------------------------------

/* THE ONE APPLICATION COMMAND THIS NODE TAKES: read now, optionally naming which groups.
 *
 * IT DOES NOT READ ANYTHING HERE, and that is the design rather than a shortcut. This runs inside
 * the receive window, with the radio in receive and an operator's frame just decoded; starting an
 * i2c round here would hold the window open on a bus transaction and build a packet there is no
 * clear air to send. So it decides, records, and returns -- and app_exec__measure_now below puts
 * the frame up once the window has closed. The template calls that hook for exactly this reason.
 *
 * DONE MEANS THE NODE WILL ACT, not that the reading succeeded: nothing in CONTROL carries a reply,
 * so the only honest claim at this point is that the command was understood and accepted. An
 * operator sees the answer when the frame arrives, which is the reply in every sense that matters.
 *
 * REFUSED IS THE INTERESTING CASE, and the only one with a reason to give: a request naming only
 * groups that SEND_MASK forbids. The command had an argument, the node did nothing with any of it,
 * and the next cadence frame would otherwise be mistaken for a reply. The reason is local-only --
 * see iotdata_node_control.h -- so it reaches a bench console and not the operator, which is a gap
 * the protocol has and not one this handler can close. */
static iotdata_node_control_result_t app_control__measure(app_state_t *const as, iotdata_node_t *const node, const uint8_t key, const uint8_t *const val, const uint8_t vlen, const uint32_t now_ms, const char **const reason) {
    (void)node;
    (void)now_ms;
    if (key != APP_CONTROL_MEASURE)
        return IOTDATA_NODE_CONTROL_RESULT_UNKNOWN; /* not ours: the node layer counts it */

    /* AN ABSENT VALUE IS A VALUE, and it is 0, which the contract reads as "every group the policy
       allows". A bare `measure` is the common case and needs no argument. */
    const uint8_t request = (val != NULL && vlen >= 1u) ? val[0] : 0u;
    const uint8_t policy = iotdata_node_config_u8(SEND_MASK);

    bool want_environment = false, want_solar = false;
    if (!iotdata_node_sensor_mask_resolve(request, policy, as->operating->bme280_present, as->operating->ltr390_present, &want_environment, &want_solar)) {
        /* LOGGED BESIDE THE REASON, which is the convention (relay/main/app_control.h does the same
           at its own refusals) and is load-bearing here rather than tidy: the reason string does not
           leave the node, so without this line a refusal produces NO evidence anywhere -- the
           counter is not published either (I.26) -- and the only observable is the absence of an
           effect, which is indistinguishable from a command that never arrived. On a duty-cycled
           node that is the common case, so it is the one confusion worth a line of flash. */
        ESP_LOGW(__tag_app, "measure: requested 0x%02" PRIX8 " REFUSED -- policy 0x%02" PRIX8 " permits none of it", request, policy);
        *reason = "no sensor group is both asked for and permitted by SEND_MASK";
        return IOTDATA_NODE_CONTROL_RESULT_REFUSED;
    }

    as->running->trigger_mask = (uint8_t)((want_environment ? IOTDATA_NODE_SENSOR_MASK_ENVIRONMENT : 0u) | (want_solar ? IOTDATA_NODE_SENSOR_MASK_SOLAR : 0u));
    ESP_LOGI(__tag_app, "measure: requested 0x%02" PRIX8 ", policy 0x%02" PRIX8 " -> reading 0x%02" PRIX8 " after this window", request, policy, as->running->trigger_mask);
    return IOTDATA_NODE_CONTROL_RESULT_DONE;
}

/* THE TRIGGERED READING, after the window and before the radio stops. Returns false on every cycle
   that heard no command, which is almost all of them. */
static bool app_exec__measure_now(app_state_t *const as, iotdata_node_t *const node, uint8_t *const buf, const size_t len, size_t *const out) {
    *out = 0;
    const uint8_t mask = as->running->trigger_mask;
    if (mask == 0u)
        return false;
    /* CLEARED BEFORE THE READ, not after a successful send: a trigger is answered once. If the read
       finds nothing or the transmit fails, the operator retries -- which is a decision they make
       with the evidence, and better than a node that keeps trying to answer an old question. */
    as->running->trigger_mask = 0u;

    app_round_t sensors;
    app_round_read(as, (mask & IOTDATA_NODE_SENSOR_MASK_ENVIRONMENT) != 0u, (mask & IOTDATA_NODE_SENSOR_MASK_SOLAR) != 0u, /*probe=*/false, &sensors);
    if (sensors.environment == NULL && sensors.solar == NULL) {
        ESP_LOGE(__tag_app, "measure: nothing answered, no frame to send");
        return false;
    }

    /* NO BATTERY READING AND NO RECEIVE ADVERT. The battery went out with this cycle's cadence
       frame minutes-or-seconds ago and has not moved; the window this frame answers has just
       closed, so advertising another would be inviting a manager to transmit into a radio that is
       about to stop. This frame carries the readings that were asked for and nothing else. */
    if (!packet_build(as, node, buf, len, out, iotdata_node_station(node), iotdata_node_sequence(node), sensors.environment, sensors.solar, NULL, sensors.flags, /*receive=*/false)) {
        *out = 0;
        return false;
    }
    ESP_LOGI(__tag_app, "measure: frame built for 0x%02" PRIX8 " (%zu bytes)", mask, *out);
    return true;
}

static const app_descr_t _app_spec = {
    .name = "lora/esp32 sensor[bme280|ltr390]",
    .variant = PACKET_VARIANT,
    .func_init_log = app_init_log__timing_and_build_info,
    .func_init_rtc = app_init_rtc__add_sensors_to_caps,
    .func_sleep = app_sleep__delay,
    .func_exec_packet = app_exec__build_sensor_packet,
    .func_exec_trigger = app_exec__measure_now,
    .func_control_app = app_control__measure,
    .func_exec_final = app_exec__sleep_style,
};

const app_descr_t *app_spec = &_app_spec;

// -----------------------------------------------------------------------------------------------------------------------------------------
// -----------------------------------------------------------------------------------------------------------------------------------------
