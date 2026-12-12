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
//   ecat_sdo eth0 --diag          read only: 2200h, sync manager counters
//                                 (1C32h), ESC error counters and the
//                                 diagnosis history (10F3h)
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

static int
read_obj(uint16_t idx, uint8_t sub, void *buf, int size)
{
    int len = size;
    memset(buf, 0, size);
    int wkc = ecx_SDOread(&ctx, SLAVE, idx, sub, FALSE, &len, buf
                          , EC_TIMEOUTRXM);
    while (ctx.ecaterror)
        ecx_elist2string(&ctx); // drop "not supported" aborts
    return wkc > 0 ? len : -1;
}

static uint32_t
le(const uint8_t *p, int n)
{
    uint32_t v = 0;
    while (n--)
        v = (v << 8) | p[n];
    return v;
}

// Read only diagnostics - nothing is written to the drive
static void
diagnostics(void)
{
    uint8_t buf[64];
    int len;

    printf("-- Sync manager 2 (1C32h) --\n");
    static const struct { uint8_t sub; const char *name; } sm[] = {
        { 0x01, "sync mode" }, { 0x02, "cycle time ns" },
        { 0x0b, "SM-event missed count" }, { 0x0c, "cycle time too small" },
        { 0x20, "sync error" },
    };
    int i;
    for (i=0; i<(int)(sizeof(sm)/sizeof(sm[0])); i++) {
        len = read_obj(0x1C32, sm[i].sub, buf, sizeof(buf));
        if (len > 0 && len <= 4)
            printf("  1C32h:%02Xh %-22s = %u\n", sm[i].sub, sm[i].name
                   , le(buf, len));
        else
            printf("  1C32h:%02Xh %-22s = (not available)\n", sm[i].sub
                   , sm[i].name);
    }

    printf("-- ESC error counters (cleared at power up) --\n");
    uint16_t adr = ctx.slavelist[SLAVE].configadr;
    uint8_t r[0x14];
    if (ecx_FPRD(&ctx.port, adr, 0x0300, sizeof(r), r, EC_TIMEOUTRET3) > 0) {
        for (i=0; i<4; i++)
            printf("  port %d: invalid frame=%u rx error=%u forwarded=%u"
                   " lost link=%u\n", i, r[i*2], r[i*2+1], r[8+i]
                   , r[0x10+i]);
        printf("  processing unit error=%u PDI error=%u\n", r[0x0c], r[0x0d]);
    } else {
        printf("  read 0300h failed\n");
    }
    uint8_t wd[2];
    if (ecx_FPRD(&ctx.port, adr, 0x0442, sizeof(wd), wd, EC_TIMEOUTRET3) > 0)
        printf("  watchdog expired: process data=%u PDI=%u\n", wd[0], wd[1]);
    else
        printf("  read 0442h failed\n");

    printf("-- Diagnosis history (10F3h) --\n");
    uint8_t maxmsg = 0, newest = 0;
    if (read_obj(0x10F3, 1, &maxmsg, 1) != 1) {
        printf("  10F3h not available\n");
        return;
    }
    read_obj(0x10F3, 2, &newest, 1);
    printf("  max messages=%u newest=sub %u\n", maxmsg, newest);
    for (i=0; i<maxmsg && i<64; i++) {
        uint8_t sub = 6 + i;
        len = read_obj(0x10F3, sub, buf, sizeof(buf));
        if (len < 16 || !le(buf, 4))
            continue;
        uint64_t ts = le(buf + 8, 4) | ((uint64_t)le(buf + 12, 4) << 32);
        printf("  sub %2u%s: code=0x%08x flags=0x%04x text=0x%04x"
               " time=%.3fs", sub, sub == newest ? "*" : " ", le(buf, 4)
               , le(buf + 4, 2), le(buf + 6, 2), ts / 1e9);
        int j;
        if (len > 16) {
            printf(" data=");
            for (j=16; j<len; j++)
                printf("%02x", buf[j]);
        }
        printf("\n");
    }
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
    if (argc < 3 || (strcmp(argv[2], "--read") && strcmp(argv[2], "--write")
                     && strcmp(argv[2], "--diag"))
        || (!strcmp(argv[2], "--write") && argc < 4)) {
        fprintf(stderr, "usage: %s IFNAME --read | --diag | --write N\n"
                , argv[0]);
        return 2;
    }
    int do_write = !strcmp(argv[2], "--write");
    int do_diag = !strcmp(argv[2], "--diag");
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
    if (do_diag)
        diagnostics();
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
