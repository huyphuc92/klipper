// Read/write the Omron 1S "Communications Error Setting" (2200h:00) over
// EtherCAT SDO and store it in the drive's EEPROM (1010h:01 = "save").
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Run only while klipper-ecat-mcu is stopped (it owns the interface).
//   ecat_sdo eth0 --read          read 2200h:00 of slave 1
//   ecat_sdo eth0 --write N       write 2200h:00 = N (0..15), read back,
//                                 then store with 1010h:01 = 0x65766173
// The new value takes effect after the drive is power cycled.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "soem/soem.h"

#define SLAVE 1
#define IDX_COMM_ERR 0x2200
#define IDX_STORE 0x1010
#define STORE_SAVE 0x65766173 // "save"

static ecx_contextt ctx;

static int
read_u8(uint16_t idx, uint8_t sub, uint8_t *val)
{
    int len = sizeof(*val);
    *val = 0;
    int wkc = ecx_SDOread(&ctx, SLAVE, idx, sub, FALSE, &len, val
                          , EC_TIMEOUTRXM);
    return wkc > 0 && len == 1;
}

static void
print_errors(void)
{
    while (ctx.ecaterror)
        printf("  SOEM: %s", ecx_elist2string(&ctx));
}

static void
shutdown_bus(void)
{
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE);
    ecx_close(&ctx);
}

int
main(int argc, char **argv)
{
    if (argc < 3 || (strcmp(argv[2], "--read") && strcmp(argv[2], "--write"))
        || (!strcmp(argv[2], "--write") && argc < 4)) {
        fprintf(stderr, "usage: %s IFNAME --read | --write N\n", argv[0]);
        return 2;
    }
    int do_write = !strcmp(argv[2], "--write");
    int newval = do_write ? atoi(argv[3]) : 0;
    if (do_write && (newval < 0 || newval > 15)) {
        fprintf(stderr, "value must be 0..15\n");
        return 2;
    }

    if (ecx_init(&ctx, argv[1]) <= 0) {
        printf("ecx_init(%s) failed\n", argv[1]);
        return 1;
    }
    if (ecx_config_init(&ctx) <= 0 || ctx.slavecount < SLAVE) {
        printf("no slaves found\n");
        ecx_close(&ctx);
        return 1;
    }
    ecx_statecheck(&ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);
    ecx_readstate(&ctx);
    printf("slaves=%d slave%d='%s' state=0x%02x\n", ctx.slavecount, SLAVE
           , ctx.slavelist[SLAVE].name, ctx.slavelist[SLAVE].state);

    // First SDO after PRE-OP may fail - retry a harmless read of 6041h
    int i, ok = 0;
    for (i=0; i<5 && !ok; i++) {
        uint16_t sw;
        int len = sizeof(sw);
        ok = ecx_SDOread(&ctx, SLAVE, 0x6041, 0, FALSE, &len, &sw
                         , EC_TIMEOUTRXM) > 0;
    }
    print_errors();
    if (!ok) {
        printf("SDO access failed\n");
        shutdown_bus();
        return 1;
    }

    uint8_t cur;
    if (!read_u8(IDX_COMM_ERR, 0, &cur)) {
        print_errors();
        printf("read 2200h:00 failed\n");
        shutdown_bus();
        return 1;
    }
    printf("2200h:00 (Communications Error Setting) = %u\n", cur);
    if (!do_write) {
        shutdown_bus();
        return 0;
    }

    uint8_t v = newval;
    int wkc = ecx_SDOwrite(&ctx, SLAVE, IDX_COMM_ERR, 0, FALSE, sizeof(v), &v
                           , EC_TIMEOUTRXM);
    print_errors();
    uint8_t back;
    if (wkc <= 0 || !read_u8(IDX_COMM_ERR, 0, &back) || back != v) {
        printf("write 2200h:00 = %u failed (wkc=%d)\n", v, wkc);
        shutdown_bus();
        return 1;
    }
    printf("2200h:00 written: %u -> %u (read back %u)\n", cur, v, back);

    uint32_t save = STORE_SAVE;
    wkc = ecx_SDOwrite(&ctx, SLAVE, IDX_STORE, 1, FALSE, sizeof(save), &save
                       , 5000000);
    print_errors();
    if (wkc <= 0) {
        printf("store 1010h:01 failed (wkc=%d)\n", wkc);
        shutdown_bus();
        return 1;
    }
    printf("stored to EEPROM (1010h:01 = 0x%08x) - power cycle the drive\n"
           , save);
    shutdown_bus();
    return 0;
}
