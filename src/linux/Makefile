# Additional linux build rules

dirs-y += src/linux src/generic

src-y += linux/main.c linux/timer.c linux/console.c linux/watchdog.c
src-y += linux/pca9685.c linux/spidev.c linux/analog.c linux/hard_pwm.c
src-y += linux/i2c.c linux/gpio.c generic/crc16_ccitt.c generic/alloc.c
src-y += linux/sensor_ds18b20.c

CFLAGS_klipper.elf += -lutil -lrt -lpthread

flash: $(OUT)klipper.elf
	@echo "  Flashing"
	$(Q)sudo ./scripts/flash-linux.sh $(OUT)

# EtherCAT master (see docs/EtherCAT.md)
src-$(CONFIG_WANT_ETHERCAT) += linux/ecat_master.c linux/ecat_stepper.c \
    linux/ecat_bus_sim.c
ifeq ($(CONFIG_WANT_ETHERCAT),y)
CFLAGS_klipper.elf += -lm
endif

ifeq ($(CONFIG_ETHERCAT_SOEM),y)
SOEM_DIR := $(patsubst "%",%,$(CONFIG_ETHERCAT_SOEM_DIR))
src-y += linux/ecat_bus_soem.c
CFLAGS += -I$(OUT)soem/include -I$(SOEM_DIR)/include -I$(SOEM_DIR)/osal \
    -I$(SOEM_DIR)/osal/linux -I$(SOEM_DIR)/oshw/linux
CFLAGS_klipper.elf += $(OUT)soem/libsoem.a -lpthread -lrt
$(OUT)klipper.elf: $(OUT)soem/libsoem.a
$(OUT)src/linux/ecat_bus_soem.o: $(OUT)soem/libsoem.a

$(OUT)soem/libsoem.a:
	@if [ ! -f $(SOEM_DIR)/include/soem/soem.h ]; then \
	    echo "SOEM not found in $(SOEM_DIR)."; \
	    echo "Run: scripts/ethercat/fetch_soem.sh $(SOEM_DIR)"; exit 1; fi
	$(Q)$(MAKE) -f scripts/ethercat/soem.mk SOEM_DIR=$(SOEM_DIR) \
	    SOEM_OUT=$(OUT)soem/ CC="$(CC)" AR="$(CROSS_PREFIX)ar" \
	    $(OUT)soem/libsoem.a $(OUT)soem/slaveinfo
endif
