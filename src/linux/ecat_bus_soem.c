// EtherCAT bus backend using SOEM (Simple Open EtherCAT Master) v2
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Every slave on the bus is treated as a CiA 402 servo drive.  The PDO
// mapping is written explicitly (variable mapping objects 1600h/1A00h)
// so that the layout of struct ecat_pdo_out/ecat_pdo_in is known:
//   RxPDO 1600h: 6040h Controlword, 607Ah Target position
//   TxPDO 1A00h: 603Fh Error code, 6041h Statusword,
//                6064h Position actual, 60F4h Following error,
//                60FDh Digital inputs
// Mode of operation 6060h is set to 8 (Cyclic Synchronous Position).

#include <stdio.h> // snprintf
#include <string.h> // memcpy
#include "soem/soem.h"
#include "ecat_bus.h"

#define CSP_MODE 8

struct __attribute__((packed)) wire_out {
    uint16_t controlword;
    int32_t target_position;
};

struct __attribute__((packed)) wire_in {
    uint16_t error_code;
    uint16_t statusword;
    int32_t position_actual;
    int32_t following_error;
    uint32_t digital_inputs;
};

static struct {
    ecx_contextt ctx;
    uint8_t iomap[4096];
    struct ecat_bus_config cfg;
    int expected_wkc;
    int slave_count;
    char po2so_err[128];
} Soem;

static int
sdo_w8(uint16_t slave, uint16_t index, uint8_t sub, uint8_t val)
{
    return ecx_SDOwrite(&Soem.ctx, slave, index, sub, FALSE, sizeof(val)
                        , &val, EC_TIMEOUTRXM);
}

static int
sdo_w16(uint16_t slave, uint16_t index, uint8_t sub, uint16_t val)
{
    return ecx_SDOwrite(&Soem.ctx, slave, index, sub, FALSE, sizeof(val)
                        , &val, EC_TIMEOUTRXM);
}

static int
sdo_w32(uint16_t slave, uint16_t index, uint8_t sub, uint32_t val)
{
    return ecx_SDOwrite(&Soem.ctx, slave, index, sub, FALSE, sizeof(val)
                        , &val, EC_TIMEOUTRXM);
}

// Called by SOEM for each slave during PRE-OP -> SAFE-OP
static int
servo_po2so(ecx_contextt *ctx, uint16_t slave)
{
    static const uint32_t rx_map[] = { 0x60400010, 0x607A0020 };
    static const uint32_t tx_map[] = {
        0x603F0010, 0x60410010, 0x60640020, 0x60F40020, 0x60FD0020
    };
    int ok = 1;
    unsigned i;
    ok &= sdo_w8(slave, 0x6060, 0, CSP_MODE) > 0;
    // RxPDO
    ok &= sdo_w8(slave, 0x1C12, 0, 0) > 0;
    ok &= sdo_w8(slave, 0x1600, 0, 0) > 0;
    for (i=0; i<sizeof(rx_map)/sizeof(rx_map[0]); i++)
        ok &= sdo_w32(slave, 0x1600, i+1, rx_map[i]) > 0;
    ok &= sdo_w8(slave, 0x1600, 0, i) > 0;
    ok &= sdo_w16(slave, 0x1C12, 1, 0x1600) > 0;
    ok &= sdo_w8(slave, 0x1C12, 0, 1) > 0;
    // TxPDO
    ok &= sdo_w8(slave, 0x1C13, 0, 0) > 0;
    ok &= sdo_w8(slave, 0x1A00, 0, 0) > 0;
    for (i=0; i<sizeof(tx_map)/sizeof(tx_map[0]); i++)
        ok &= sdo_w32(slave, 0x1A00, i+1, tx_map[i]) > 0;
    ok &= sdo_w8(slave, 0x1A00, 0, i) > 0;
    ok &= sdo_w16(slave, 0x1C13, 1, 0x1A00) > 0;
    ok &= sdo_w8(slave, 0x1C13, 0, 1) > 0;
    if (!ok && !Soem.po2so_err[0])
        snprintf(Soem.po2so_err, sizeof(Soem.po2so_err)
                 , "SDO PDO/CSP setup failed on slave %d", slave);
    if (Soem.cfg.use_dc && ctx->slavelist[slave].hasdc)
        ecx_dcsync0(ctx, slave, TRUE, Soem.cfg.cycle_ns
                    , Soem.cfg.sync0_shift_ns);
    return 0;
}

static int
soem_init(const struct ecat_bus_config *cfg, char *errbuf, int errlen)
{
    memset(&Soem, 0, sizeof(Soem));
    Soem.cfg = *cfg;
    ecx_contextt *ctx = &Soem.ctx;
    if (ecx_init(ctx, cfg->ifname) <= 0) {
        snprintf(errbuf, errlen, "ecx_init(%s) failed (need root and a"
                 " valid interface)", cfg->ifname);
        return -1;
    }
    if (ecx_config_init(ctx) <= 0 || ctx->slavecount <= 0) {
        snprintf(errbuf, errlen, "no EtherCAT slaves found on %s"
                 , cfg->ifname);
        ecx_close(ctx);
        return -1;
    }
    if (ctx->slavecount > ECAT_MAX_SLAVES) {
        snprintf(errbuf, errlen, "too many slaves (%d > %d)"
                 , ctx->slavecount, ECAT_MAX_SLAVES);
        ecx_close(ctx);
        return -1;
    }
    int i;
    for (i=1; i<=ctx->slavecount; i++) {
        ec_slavet *s = &ctx->slavelist[i];
        if (!s->CoEdetails) {
            snprintf(errbuf, errlen, "slave %d (%s) has no CoE - only CiA402"
                     " drives are supported", i, s->name);
            ecx_close(ctx);
            return -1;
        }
        s->PO2SOconfig = servo_po2so;
    }
    if (cfg->use_dc)
        ecx_configdc(ctx);
    ecx_config_map_group(ctx, Soem.iomap, 0);
    if (Soem.po2so_err[0]) {
        snprintf(errbuf, errlen, "%s", Soem.po2so_err);
        ecx_close(ctx);
        return -1;
    }
    for (i=1; i<=ctx->slavecount; i++) {
        ec_slavet *s = &ctx->slavelist[i];
        if (s->Obytes != sizeof(struct wire_out)
            || s->Ibytes != sizeof(struct wire_in)) {
            snprintf(errbuf, errlen, "slave %d unexpected PDO size out=%d"
                     " in=%d (want %d/%d)", i, (int)s->Obytes, (int)s->Ibytes
                     , (int)sizeof(struct wire_out)
                     , (int)sizeof(struct wire_in));
            ecx_close(ctx);
            return -1;
        }
    }
    ec_groupt *group = &ctx->grouplist[0];
    Soem.expected_wkc = group->outputsWKC * 2 + group->inputsWKC;
    ecx_statecheck(ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
    if (ctx->slavelist[0].state != EC_STATE_SAFE_OP) {
        ecx_readstate(ctx);
        for (i=1; i<=ctx->slavecount; i++) {
            ec_slavet *s = &ctx->slavelist[i];
            if (s->state != EC_STATE_SAFE_OP) {
                snprintf(errbuf, errlen, "slave %d not SAFE-OP state=0x%x"
                         " AL=0x%04x %s", i, s->state, s->ALstatuscode
                         , ec_ALstatuscode2string(s->ALstatuscode));
                break;
            }
        }
        ecx_close(ctx);
        return -1;
    }
    Soem.slave_count = ctx->slavecount;
    return ctx->slavecount;
}

static int
soem_go_op(char *errbuf, int errlen)
{
    ecx_contextt *ctx = &Soem.ctx;
    ctx->slavelist[0].state = EC_STATE_OPERATIONAL;
    ecx_writestate(ctx, 0);
    int tries;
    for (tries=0; tries<20; tries++) {
        ecx_statecheck(ctx, 0, EC_STATE_OPERATIONAL, 100000);
        if (ctx->slavelist[0].state == EC_STATE_OPERATIONAL)
            return 0;
    }
    ecx_readstate(ctx);
    int i;
    for (i=1; i<=ctx->slavecount; i++) {
        ec_slavet *s = &ctx->slavelist[i];
        if (s->state != EC_STATE_OPERATIONAL) {
            snprintf(errbuf, errlen, "slave %d not OP state=0x%x AL=0x%04x %s"
                     , i, s->state, s->ALstatuscode
                     , ec_ALstatuscode2string(s->ALstatuscode));
            return -1;
        }
    }
    snprintf(errbuf, errlen, "bus did not reach OP");
    return -1;
}

static int
soem_exchange(const struct ecat_pdo_out *out, struct ecat_pdo_in *in
              , int count)
{
    ecx_contextt *ctx = &Soem.ctx;
    int i;
    for (i=0; i<count && i<Soem.slave_count; i++) {
        struct wire_out w = {
            .controlword = out[i].controlword,
            .target_position = out[i].target_position,
        };
        memcpy(ctx->slavelist[i+1].outputs, &w, sizeof(w));
    }
    ecx_send_processdata(ctx);
    int wkc = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
    for (i=0; i<count && i<Soem.slave_count; i++) {
        struct wire_in w;
        memcpy(&w, ctx->slavelist[i+1].inputs, sizeof(w));
        in[i].error_code = w.error_code;
        in[i].statusword = w.statusword;
        in[i].position_actual = w.position_actual;
        in[i].following_error = w.following_error;
        in[i].digital_inputs = w.digital_inputs;
    }
    return wkc == Soem.expected_wkc ? 0 : -1;
}

static int64_t
soem_dc_time(void)
{
    if (!Soem.cfg.use_dc || !Soem.ctx.slavelist[0].hasdc)
        return 0;
    return Soem.ctx.DCtime;
}

static int
soem_check_state(char *errbuf, int errlen)
{
    ecx_contextt *ctx = &Soem.ctx;
    ecx_readstate(ctx);
    int i;
    for (i=1; i<=ctx->slavecount; i++) {
        ec_slavet *s = &ctx->slavelist[i];
        if (s->state != EC_STATE_OPERATIONAL) {
            snprintf(errbuf, errlen, "slave %d left OP state=0x%x AL=0x%04x"
                     " %s", i, s->state, s->ALstatuscode
                     , ec_ALstatuscode2string(s->ALstatuscode));
            return -1;
        }
    }
    return 0;
}

static void
soem_close(void)
{
    ecx_contextt *ctx = &Soem.ctx;
    ctx->slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(ctx, 0);
    ecx_close(ctx);
}

const struct ecat_bus_ops ecat_bus_soem = {
    .name = "soem",
    .init = soem_init, .go_op = soem_go_op, .exchange = soem_exchange,
    .dc_time = soem_dc_time, .check_state = soem_check_state,
    .close = soem_close,
};
