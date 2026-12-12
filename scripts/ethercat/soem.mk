# Build SOEM (Simple Open EtherCAT Master) v2 without cmake
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Usage (from the top of the Klipper tree):
#   make -f scripts/ethercat/soem.mk SOEM_DIR=lib/soem SOEM_OUT=out/soem/
# Produces $(SOEM_OUT)libsoem.a, $(SOEM_OUT)slaveinfo, ecat_test, ecat_sdo
# and the generated
# header $(SOEM_OUT)include/soem/ec_options.h

SOEM_DIR ?= lib/soem
SOEM_OUT ?= out/soem/
CC ?= gcc
AR ?= ar
PYTHON ?= python3

SOEM_SRCS := src/ec_base.c src/ec_coe.c src/ec_config.c src/ec_dc.c \
    src/ec_eoe.c src/ec_foe.c src/ec_main.c src/ec_print.c src/ec_soe.c \
    osal/linux/osal.c oshw/linux/oshw.c oshw/linux/nicdrv.c
SOEM_OBJS := $(patsubst %.c,$(SOEM_OUT)obj/%.o,$(SOEM_SRCS))

SOEM_INC := -I$(SOEM_OUT)include -I$(SOEM_DIR)/include -I$(SOEM_DIR)/osal \
    -I$(SOEM_DIR)/osal/linux -I$(SOEM_DIR)/oshw/linux
SOEM_CFLAGS := -O2 -g -Wall $(SOEM_INC)

all: $(SOEM_OUT)libsoem.a $(SOEM_OUT)slaveinfo $(SOEM_OUT)ecat_test \
    $(SOEM_OUT)ecat_sdo

$(SOEM_OUT)include/soem/ec_options.h: $(SOEM_DIR)/include/soem/ec_options.h.in
	@echo "  Generating $@"
	@mkdir -p $(dir $@)
	@$(PYTHON) scripts/ethercat/soem_options.py $< $@

$(SOEM_OUT)obj/%.o: $(SOEM_DIR)/%.c $(SOEM_OUT)include/soem/ec_options.h
	@echo "  Compiling SOEM $*.c"
	@mkdir -p $(dir $@)
	@$(CC) $(SOEM_CFLAGS) -c $< -o $@

$(SOEM_OUT)libsoem.a: $(SOEM_OBJS)
	@echo "  Archiving $@"
	@$(AR) rcs $@.tmp $^ && mv $@.tmp $@

$(SOEM_OUT)slaveinfo: $(SOEM_DIR)/samples/slaveinfo/slaveinfo.c $(SOEM_OUT)libsoem.a
	@echo "  Linking $@"
	@$(CC) $(SOEM_CFLAGS) $< $(SOEM_OUT)libsoem.a -lpthread -lrt -o $@

# Read/write/store Omron 2200h (Communications Error Setting)
$(SOEM_OUT)ecat_sdo: scripts/ethercat/ecat_sdo.c $(SOEM_OUT)libsoem.a
	@echo "  Linking $@"
	@$(CC) $(SOEM_CFLAGS) $< $(SOEM_OUT)libsoem.a -lpthread -lrt -o $@

ECAT_TEST_SRCS := scripts/ethercat/ecat_test.c src/linux/ecat_bus_sim.c

# Phase 1 test program (real hardware + simulator)
$(SOEM_OUT)ecat_test: $(ECAT_TEST_SRCS) src/linux/ecat_bus_soem.c src/linux/ecat_bus.h $(SOEM_OUT)libsoem.a
	@echo "  Linking $@"
	@$(CC) $(SOEM_CFLAGS) -Isrc/linux $(ECAT_TEST_SRCS) src/linux/ecat_bus_soem.c \
	    $(SOEM_OUT)libsoem.a -lpthread -lrt -lm -o $@

# Simulator only version (does not need SOEM)
$(SOEM_OUT)ecat_test_sim: $(ECAT_TEST_SRCS) src/linux/ecat_bus.h
	@echo "  Linking $@"
	@mkdir -p $(dir $@)
	@$(CC) -O2 -g -Wall -DECAT_NO_SOEM -Isrc/linux $(ECAT_TEST_SRCS) \
	    -lpthread -lrt -lm -o $@

.PHONY: all
