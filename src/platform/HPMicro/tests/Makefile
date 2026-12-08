# Host test for the HPMicro USB activity state.
ROOT := $(abspath ../../../..)
HPM_SDK_BASE ?= $(ROOT)/lib/modules/hpm_sdk
CHERRYUSB := $(HPM_SDK_BASE)/middleware/cherryusb
BUILD_DIR := $(ROOT)/obj/test/hpmicro
CC ?= cc

.PHONY: test
test: $(BUILD_DIR)/usb_state_test
	$<

$(BUILD_DIR)/usb_state_test: usb_state_test.c $(wildcard include/*.h) ../usb/cdc_acm.c
	@mkdir -p $(BUILD_DIR)
	$(CC) -std=gnu11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
	    -Iinclude -I$(ROOT)/src/main -I../usb \
	    -I$(CHERRYUSB)/core -I$(CHERRYUSB)/common -I$(CHERRYUSB)/class/cdc \
	    $< -Wl,--gc-sections -o $@
