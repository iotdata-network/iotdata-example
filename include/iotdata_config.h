#ifndef IOTDATA_EXAMPLE_CONFIG_H
#define IOTDATA_EXAMPLE_CONFIG_H

// ---------------------------------------------------------------------------------------------------------------------------
// ---------------------------------------------------------------------------------------------------------------------------
//
// iotdata_config.h - shared compile-time config for the iotdata-example device apps (simulator, sensors).
//
// Host-local overrides: the project Makefile locates a gitignored iotdata_config.<hostname>.h -- the shared
// iotdata-example/include/ one if present, else the project-local one -- and passes its path as
// -DIOTDATA_CONFIG=... . That header just #defines the IOTDATA_NODE_CONFIG_* knobs it wants to change; every
// knob it leaves alone falls through to the committed default below. So one gitignored header per host carries
// all local test tuning, never committed.
//
// To add a knob: add one #ifndef block here + use IOTDATA_NODE_CONFIG_<...> in the app. No Makefile/CMake per-knob
// wiring (that was the point of moving off the make-variable/-D-foreach mechanism).
//
// ---------------------------------------------------------------------------------------------------------------------------

#ifdef IOTDATA_CONFIG
#include IOTDATA_CONFIG /* gitignored iotdata_config.<host>.h, path injected by the Makefile */
#endif

// --- hardware pin-map variant ----------------------------------------------------------------------------------------------

#ifndef IOTDATA_NODE_CONFIG_CARRIER
#define IOTDATA_NODE_CONFIG_CARRIER 1 /* 1 = GEN-LORA-I2C carrier PCB pin map (default); 0 = original bench wiring */
#endif

// --- LoRa radio (E22 today; the names are radio-agnostic for the RAK3272/WM1302 ports) -------------------------------------
// Channel is the one hard fleet-wide match (freq); network/address do NOT gate RX in E22 transparent mode.

#ifndef IOTDATA_NODE_CONFIG_LORA_CHANNEL
#define IOTDATA_NODE_CONFIG_LORA_CHANNEL 0x0F
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_NETWORK
#define IOTDATA_NODE_CONFIG_LORA_NETWORK 0x00
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_ADDRESS
#define IOTDATA_NODE_CONFIG_LORA_ADDRESS 0x0008
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_CRYPT
#define IOTDATA_NODE_CONFIG_LORA_CRYPT 0x0000 /* E22 scrambling key; 0 = off */
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_LBT
#define IOTDATA_NODE_CONFIG_LORA_LBT 1 /* listen before transmit */
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_AIR_RATE
#define IOTDATA_NODE_CONFIG_LORA_AIR_RATE 2400 /* bps on air */
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_PACKET_SIZE
#define IOTDATA_NODE_CONFIG_LORA_PACKET_SIZE 240 /* the E22 sub-packet */
#endif
#ifndef IOTDATA_NODE_CONFIG_LORA_TX_POWER
#define IOTDATA_NODE_CONFIG_LORA_TX_POWER 22 /* dBm */
#endif

// --- simulator (simulator_lora_esp32) --------------------------------------------------------------------------------------

#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_SENSORS_MAX
#define IOTDATA_NODE_CONFIG_SIMULATOR_SENSORS_MAX 16 /* what the arrays are dimensioned for */
#endif
#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_SENSORS
#define IOTDATA_NODE_CONFIG_SIMULATOR_SENSORS 8 /* sensors/board — keeps the shared channel sane across ~4 boards */
#endif
#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_VARIANTS_MAX
#define IOTDATA_NODE_CONFIG_SIMULATOR_VARIANTS_MAX IOTDATA_VARIANT_MAX /* the whole telemetry variant space */
#endif
#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_VARIANTS
#define IOTDATA_NODE_CONFIG_SIMULATOR_VARIANTS 4 /* distinct types/board; a fleet spreads the 9-type suite out */
#endif
#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_TRANSMIT_MIN_MS
#define IOTDATA_NODE_CONFIG_SIMULATOR_TRANSMIT_MIN_MS 20000 /* 20s min tx interval */
#endif
#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_TRANSMIT_MAX_MS
#define IOTDATA_NODE_CONFIG_SIMULATOR_TRANSMIT_MAX_MS 40000 /* 40s max tx interval */
#endif
#ifndef IOTDATA_NODE_CONFIG_SIMULATOR_EXTRA_FIELDS
#define IOTDATA_NODE_CONFIG_SIMULATOR_EXTRA_FIELDS 10 /* add extra fields every ~Nth tx */
#endif

// --- bme280/ltr390 sensor (sensor_lora_esp32) ------------------------------------------------------------------------------

#ifndef IOTDATA_NODE_CONFIG_SENSOR_ENABLED
#define IOTDATA_NODE_CONFIG_SENSOR_ENABLED true
#endif
/* WHICH SENSOR GROUPS A SENSOR PUTS ON THE AIR -- the standing policy behind
 * IOTDATA_NODE_SENSOR_MASK_* (iotdata_node_sensor_mask.h). 3 is both groups, which is every
 * deployment until somebody decides otherwise.
 *
 * SPELLED AS A NUMBER HERE, not as IOTDATA_NODE_SENSOR_MASK_ALL, so this file keeps depending on
 * nothing -- it is a sheet of knobs that a host override replaces wholesale. The app static-asserts
 * the two agree, so a renumbering cannot leave this behind silently. */
#ifndef IOTDATA_NODE_CONFIG_SENSOR_SEND_MASK
#define IOTDATA_NODE_CONFIG_SENSOR_SEND_MASK 3
#endif

#ifndef IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_S
#define IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_S (5 * 60)
#endif
#ifndef IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MIN_S
#define IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MIN_S (30)
#endif
#ifndef IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MAX_S
#define IOTDATA_NODE_CONFIG_SENSOR_TRANSMIT_PERIOD_MAX_S (12 * 60 * 60)
#endif

// ---------------------------------------------------------------------------------------------------------------------------

#ifndef IOTDATA_NODE_CONFIG_BLACKBOX
// Blackbox diagnostics:
//  0 = off (compiled out entirely)
//  1 = RAM only    — store in RTC_NOINIT ring; survives deep sleep and watchdog/panic resets, but not a power cycle.
//  2 = RAM + flash — the ring is backed into the `diag` partition (partitions.csv), so records outlive a power loss.
#define IOTDATA_NODE_CONFIG_BLACKBOX 2
#endif

// ---------------------------------------------------------------------------------------------------------------------------

#endif /* IOTDATA_EXAMPLE_CONFIG_H */
