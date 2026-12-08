
include ../iotdata-platform/make/config.mk

NATIVE   = simulator gateway_mqtt_lora_linux
EMBEDDED = simulator_lora_esp32 sensor_lora_esp32 survey_lora_esp32

.DEFAULT_GOAL := all
.PHONY: all native embedded everything clean config help $(NATIVE) $(EMBEDDED)

all: native

native: $(NATIVE)

embedded: $(EMBEDDED)

everything: native embedded

$(NATIVE) $(EMBEDDED):
	$(MAKE) -C $@

clean:
	@for d in $(NATIVE); do $(MAKE) -C $$d clean; done
	@for d in $(EMBEDDED); do $(MAKE) -C $$d clean; done

format:
	@for d in $(NATIVE) $(EMBEDDED); do $(MAKE) -C $$d format; done
	@$(FORMAT) -i include/*.h

config:
	@echo "IOTDATA_APEX                  = $(IOTDATA_APEX)"
	@echo "IOTDATA_SRC                   = $(IOTDATA_SRC)"
	@echo "IOTDATA_SRC_LIBRARY           = $(IOTDATA_SRC_LIBRARY)"
	@echo "IOTDATA_SRC_DEPEND            = $(IOTDATA_SRC_DEPEND)"
	@echo "IOTDATA_SRC_PLATFORM          = $(IOTDATA_SRC_PLATFORM)"
	@echo "IOTDATA_SRC_EXAMPLE           = $(IOTDATA_SRC_EXAMPLE)"
	@echo "IOTDATA_SRC_EXAMPLE_SIMULATOR = $(IOTDATA_SRC_EXAMPLE_SIMULATOR)"
	@echo "IOTDATA_VARIANT               = $(IOTDATA_VARIANT)"

help:
	@echo "iotdata-example — worked examples (plain 'make' builds the native ones)"
	@echo
	@awk 'BEGIN{FS=":.*## "} /^[a-zA-Z_-]+:.*## /{printf "  make %-11s %s\n",$$1,$$2}' $(MAKEFILE_LIST)
