# Harmony-NG RF dongle firmware (nRF52840 Dongle, PCA10059)
#   make BOARD=nrf52840dongle              build
#   make BOARD=nrf52840dongle DEBUG_CMDS=1 build with the bring-up / research console commands
# The TinyUSB submodule supplies the board support and build rules; its nrfx and CMSIS copies are
# fetched with: python3 tinyusb/tools/get_deps.py nrf
include tinyusb/hw/bsp/family_support.mk

# Output name: _build/<board>/harmony-ng-rf-dongle.hex, whatever the checkout folder is called
PROJECT := harmony-ng-rf-dongle

INC += \
	src

EXAMPLE_SOURCE += \
	src/main.c \
	src/usb_descriptors.c \
	src/rf_proto.c \
	src/esb_prx.c \
	src/bond_store.c

SRC_C += $(addprefix $(EXAMPLE_PATH)/, $(EXAMPLE_SOURCE))

# Firmware version, shown by the console's 'v' command: the tag (v1.2.3) in a release build, else
# the nearest tag plus commits and commit id (git describe). Override with FW_VERSION=...
FW_VERSION ?= $(shell git describe --tags --always --dirty 2>/dev/null || echo dev)
CFLAGS += -DFW_VERSION=\"$(FW_VERSION)\"

ifeq ($(DEBUG_CMDS),1)
CFLAGS += -DDONGLE_DEBUG
endif

include tinyusb/hw/bsp/family_rules.mk
