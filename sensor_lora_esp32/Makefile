
##

IOTDATA_SRC=../..
include $(IOTDATA_SRC)/iotdata-depend/make/config.mk
include $(IOTDATA_SRC)/iotdata-platform/make/config.mk

IOTDATA_VARIANT=$(IOTDATA_SRC_PLATFORM)/include/iotdata_variant_weather_station.h
IOTDATA_CONFIG := $(firstword $(wildcard $(IOTDATA_SRC_EXAMPLE)/include/iotdata_config.$(IOTDATA_HOST).h iotdata_config.$(IOTDATA_HOST).h))

##

PLATFORM = esp32c3
NAME     = sensor
VERSION  = 0.9.11

##

NO_SLEEP_DEEP ?=
NO_BATTERY_PROBE ?=
# TRACE FROM BOOT (iotdata_node_trace.h). A sensor has no console and no ctrl channel, so a
# diagnostic session needs this thrown at build time. Committed EMPTY -- a shipped node must not
# trace every frame for ever; the bench sets it in Makefile.<host>.defs beside NO_SLEEP_DEEP.
TRACE_FROM_BOOT ?=

##

SOURCES_TARGET= main/app.c
SOURCES_DEPEND=
SOURCES=$(SOURCES_TARGET) $(SOURCES_DEPEND)

##

BUILDER_DEFS = \
    -DIOTDATA_SRC_LIBRARY=$(IOTDATA_SRC_LIBRARY) \
    -DIOTDATA_SRC_DEPEND_BLACKBOX=$(IOTDATA_SRC_DEPEND_BLACKBOX) \
    -DIOTDATA_SRC_DEPEND_HPATCH=$(IOTDATA_SRC_DEPEND_HPATCH) \
    -DIOTDATA_SRC_PLATFORM=$(IOTDATA_SRC_PLATFORM) \
    -DIOTDATA_SRC_EXAMPLE=$(IOTDATA_SRC_EXAMPLE) \
    \
    -DIOTDATA_VARIANT=$(IOTDATA_VARIANT) \
    -DNO_SLEEP_DEEP=$(strip $(NO_SLEEP_DEEP)) \
    -DNO_BATTERY_PROBE=$(strip $(NO_BATTERY_PROBE))
ifneq ($(strip $(TRACE_FROM_BOOT)),)
# the NAME the CMakeLists reads, not the name the C reads: main/CMakeLists.txt turns this into
# -DIOTDATA_NODE_TRACE_DEFAULT=1. Passing the C name here sets a cache entry nobody reads.
BUILDER_DEFS += -DTRACE_FROM_BOOT=$(strip $(TRACE_FROM_BOOT))
endif
ifneq ($(strip $(IOTDATA_CONFIG)),)
BUILDER_DEFS += -DIOTDATA_CONFIG=$(abspath $(IOTDATA_CONFIG))
endif

##

include $(IOTDATA_SRC_PLATFORM)/make/target-esp32.mk

##

