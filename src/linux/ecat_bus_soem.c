// EtherCAT bus backend using SOEM (Simple Open EtherCAT Master) v2
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Every slave on the bus is treated as a CiA 402 servo drive using the
// drive's default fixed PDO assignment.  Verified on an Omron
// R88D-1SN04H-ECT (1C12h = 1701h, 1C13h = 1B01h):
//   RxPDO 1701h (12 bytes): 6040h Controlword, 607Ah Target position,
//                           60B8h Touch probe function, 60FEh:01 Outputs
//   TxPDO 1B01h (28 bytes): 603Fh Error code, 6041h Statusword,
//                           6064h Position actual, 6077h Torque actual,
//                           60F4h Following error, 60B9h Touch probe
//                           status, 60BAh/60BCh Touch probe positions,
//                           60FDh Digital inputs
// Lessons from the phase 1 tests (scripts in phase1/ecmove.c):
//  - SOEM v2 needs ecx_readstate() after reaching PRE-OP, otherwise the
//    first SDO transfer fails.
//  - 6060h (Modes of operation) = 8 must be written in PRE-OP.
//  - A drive left in fault (eg, error 83 after frames stopped while it
//    was enabled) is cleared with a 6040h = 0x80 pulse.

#include <stdio.h> // snprintf
#include <string.h> // memcpy
#include "soem/soem.h"
#include "ecat_bus.h"

#define CSP_MODE 8
#define OUT_BYTES 12
#define IN_BYTES 28

// Byte offsets inside the default PDOs
enum { O_CW = 0, O_TPOS = 2 };
enum { I_ERR = 0, I_SW = 2, I_POS = 4, I_TRQ = 8, I_FERR = 10, I_DI = 24 };

// Timeout of one non cyclic datagram sent from the realtime thread
#define MBX_DATAGRAM_TIMEOUT_US 300

static struct {
    ecx_contextt ctx;
    uint8_t iomap[4096];
    struct ecat_bus_config cfg;
    int expected_wkc;
    int slave_count;
} Soem;

static uint16_t
g16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}

static uint32_t
g32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void
p16(uint8_t *p, uint16_t v)
{
    p[0] = v;
    p[1] = v >> 8;
}

static void
p32(uint8_t *p, uint32_t v)
{
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

static int
sdo_read16(uint16_t slave, uint16_t index, uint8_t sub, uint16_t *val)
{
    int len = sizeof(*val);
    return ecx_SDOread(&Soem.ctx, slave, index, sub, FALSE, &len, val
                       , EC_TIMEOUTRXM);
}

static int
sdo_write16(uint16_t slave, uint16_t index, uint8_t sub, uint16_t val)
{
    return ecx_SDOwrite(&Soem.ctx, slave, index, sub, FALSE, sizeof(val)
                        , &val, EC_TIMEOUTRXM);
}

static void
clear_errors(void)
{
    while (Soem.ctx.ecaterror)
        ecx_elist2string(&Soem.ctx);
}

// Called by SOEM for each slave during PRE-OP -> SAFE-OP
static int
servo_po2so(ecx_contextt *ctx, uint16_t slave)
{
    if (Soem.cfg.use_dc && ctx->slavelist[slave].hasdc)
        ecx_dcsync0(ctx, slave, TRUE, Soem.cfg.cycle_ns
                    , Soem.cfg.sync0_shift_ns);
    return 0;
}

// PRE-OP setup of one drive: SDO probe, fault reset, CSP mode
static int
servo_preop(uint16_t slave, char *errbuf, int errlen)
{
    ec_slavet *s = &Soem.ctx.slavelist[slave];
    if (!s->CoEdetails) {
        snprintf(errbuf, errlen, "slave %d (%s) has no CoE", slave, s->name);
        return -1;
    }
    // First SDO after PRE-OP may fail - retry a harmless read
    uint16_t sw = 0;
    int i, ok = 0;
    for (i=0; i<5 && !ok; i++) {
        ok = sdo_read16(slave, 0x6041, 0, &sw) > 0;
        if (!ok)
            osal_usleep(200000);
    }
    clear_errors();
    if (!ok) {
        snprintf(errbuf, errlen, "slave %d: SDO access failed", slave);
        return -1;
    }
    if (sw & 0x08) {
        // Latched fault (eg, error 83 from an earlier abrupt stop)
        sdo_write16(slave, 0x6040, 0, 0x80);
        osal_usleep(100000);
        sdo_write16(slave, 0x6040, 0, 0x00);
        osal_usleep(200000);
        clear_errors();
    }
    int8_t mode = CSP_MODE, rmode = 0;
    int len = sizeof(rmode);
    ok = ecx_SDOwrite(&Soem.ctx, slave, 0x6060, 0, FALSE, sizeof(mode), &mode
                      , EC_TIMEOUTRXM) > 0;
    ok = ok && ecx_SDOread(&Soem.ctx, slave, 0x6060, 0, FALSE, &len, &rmode
                           , EC_TIMEOUTRXM) > 0 && rmode == CSP_MODE;
    clear_errors();
    if (!ok) {
        snprintf(errbuf, errlen, "slave %d: unable to set 6060h=8 (CSP)"
                 , slave);
        return -1;
    }
    s->PO2SOconfig = servo_po2so;
    return 0;
}

static int
soem_fail(char *errbuf, int errlen)
{
    ecx_close(&Soem.ctx);
    return -1;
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
        return soem_fail(errbuf, errlen);
    }
    if (ctx->slavecount > ECAT_MAX_SLAVES) {
        snprintf(errbuf, errlen, "too many slaves (%d > %d)"
                 , ctx->slavecount, ECAT_MAX_SLAVES);
        return soem_fail(errbuf, errlen);
    }
    ecx_statecheck(ctx, 0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE);
    ecx_readstate(ctx);
    int i;
    for (i=1; i<=ctx->slavecount; i++)
        if (servo_preop(i, errbuf, errlen))
            return soem_fail(errbuf, errlen);
    if (cfg->use_dc)
        ecx_configdc(ctx);
    ecx_config_map_group(ctx, Soem.iomap, 0);
    for (i=1; i<=ctx->slavecount; i++) {
        ec_slavet *s = &ctx->slavelist[i];
        if (s->Obytes != OUT_BYTES || s->Ibytes != IN_BYTES) {
            snprintf(errbuf, errlen, "slave %d unexpected PDO size out=%d"
                     " in=%d (want %d/%d, 1C12h=1701h 1C13h=1B01h)", i
                     , (int)s->Obytes, (int)s->Ibytes, OUT_BYTES, IN_BYTES);
            return soem_fail(errbuf, errlen);
        }
        memset(s->outputs, 0, OUT_BYTES);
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
        return soem_fail(errbuf, errlen);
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
    for (tries=0; tries<50; tries++) {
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
        uint8_t *o = ctx->slavelist[i+1].outputs;
        p16(o + O_CW, out[i].controlword);
        p32(o + O_TPOS, out[i].target_position);
    }
    ecx_send_processdata(ctx);
    int wkc = ecx_receive_processdata(ctx, EC_TIMEOUTRET);
    for (i=0; i<count && i<Soem.slave_count; i++) {
        const uint8_t *p = ctx->slavelist[i+1].inputs;
        in[i].error_code = g16(p + I_ERR);
        in[i].statusword = g16(p + I_SW);
        in[i].position_actual = g32(p + I_POS);
        in[i].torque_actual = g16(p + I_TRQ);
        in[i].following_error = g32(p + I_FERR);
        in[i].digital_inputs = g32(p + I_DI);
    }
    return wkc >= Soem.expected_wkc ? 0 : -1;
}

static int64_t
soem_dc_time(void)
{
    if (!Soem.cfg.use_dc || !Soem.ctx.slavelist[1].hasdc)
        return 0;
    return Soem.ctx.DCtime;
}

// Called from the realtime thread (about once per second, never in the
// same cycle as a mailbox datagram): one broadcast read of the AL status
// register, which returns the OR of all slaves' states.  Only when that
// shows a problem is the (slow) per slave ecx_readstate() used to build
// the error message - the bus is going down at that point anyway.
static int
soem_check_state(char *errbuf, int errlen)
{
    ecx_contextt *ctx = &Soem.ctx;
    uint16_t al = 0;
    int wkc = ecx_BRD(&ctx->port, 0, ECT_REG_ALSTAT, sizeof(al), &al
                      , MBX_DATAGRAM_TIMEOUT_US);
    if (wkc <= 0)
        return 0;   // lost datagram - a dead bus shows up as WKC errors
    al = etohs(al);
    if (wkc >= ctx->slavecount && (al & 0x1f) == EC_STATE_OPERATIONAL)
        return 0;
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
    if (wkc < ctx->slavecount) {
        snprintf(errbuf, errlen, "AL status read: %d of %d slaves answered"
                 , wkc, ctx->slavecount);
        return -1;
    }
    return 0;
}

/****************************************************************
 * Mailbox access from the realtime thread (one datagram per cycle)
 ****************************************************************/

#define MBX_MAX_TRIES 50        // failed datagrams before giving up
#define MBX_HDR 6               // mailbox header size
#define SM_MBX_FULL 0x08        // SM status bit "mailbox full"

enum { MS_START, MS_CHECK_IN, MS_FLUSH, MS_SEND, MS_WAIT, MS_READ };

static uint8_t MbxBuf[EC_MAXMBX + 1];

static int
mbx_finish(struct ecat_mbx_req *r, int ret, uint32_t abort_code)
{
    r->ret = ret;
    r->abort_code = ret ? (abort_code ? abort_code : SDO_ABORT_TIMEOUT) : 0;
    if (ret)
        r->result_size = 0;
    return 1;
}

static int
mbx_datagram_failed(struct ecat_mbx_req *r)
{
    if (++r->tries > MBX_MAX_TRIES)
        return mbx_finish(r, -1, SDO_ABORT_TIMEOUT);
    return 0;
}

// Build a CoE SDO request (expedited download or upload) in MbxBuf
static void
mbx_build_sdo(ec_slavet *s, struct ecat_mbx_req *r)
{
    memset(MbxBuf, 0, s->mbx_l);
    s->mbx_cnt = ec_nextmbxcnt(s->mbx_cnt);
    p16(&MbxBuf[0], 10);                        // length after header
    p16(&MbxBuf[2], 0);                         // address
    MbxBuf[4] = 0;                              // channel / priority
    MbxBuf[5] = ECT_MBXT_COE | (s->mbx_cnt << 4);
    p16(&MbxBuf[6], ECT_COES_SDOREQ << 12);     // CoE header
    if (r->write) {
        // Expedited download, 'size' bytes
        MbxBuf[8] = 0x23 | ((4 - r->size) << 2);
        memcpy(&MbxBuf[12], r->data, r->size);
    } else {
        MbxBuf[8] = ECT_SDO_UP_REQ;
    }
    p16(&MbxBuf[9], r->index);
    MbxBuf[11] = r->sub;
}

// Parse a mailbox read from the slave.  Returns 1 if it answered the
// request (and finished it), 0 if it was something else (eg, emergency)
static int
mbx_parse(struct ecat_mbx_req *r)
{
    uint16_t len = g16(&MbxBuf[0]);
    uint8_t type = MbxBuf[5] & 0x0f;
    if (type == ECT_MBXT_ERR)
        return mbx_finish(r, -1, SDO_ABORT_GENERAL);
    if (type != ECT_MBXT_COE || len < 10)
        return 0;
    uint16_t service = g16(&MbxBuf[6]) >> 12;
    if (service != ECT_COES_SDORES && service != ECT_COES_SDOREQ)
        return 0;   // emergency etc - keep waiting for the answer
    uint8_t cmd = MbxBuf[8];
    uint16_t index = g16(&MbxBuf[9]);
    uint8_t sub = MbxBuf[11];
    if (cmd == ECT_SDO_ABORT)
        return mbx_finish(r, -1, g32(&MbxBuf[12]));
    if (index != r->index || sub != r->sub)
        return 0;
    if (r->write) {
        if ((cmd & 0xe0) != 0x60)
            return mbx_finish(r, -1, SDO_ABORT_GENERAL);
        r->result_size = r->size;
        return mbx_finish(r, 0, 0);
    }
    if ((cmd & 0xe0) != 0x40)
        return mbx_finish(r, -1, SDO_ABORT_GENERAL);
    int size;
    const uint8_t *src;
    if (cmd & 0x02) {
        // Expedited: up to 4 bytes in the command itself
        size = (cmd & 0x01) ? 4 - ((cmd >> 2) & 0x03) : 4;
        src = &MbxBuf[12];
    } else {
        // Normal (non segmented) upload: size then data
        size = g32(&MbxBuf[12]);
        src = &MbxBuf[16];
        if (size > len - 10 || size > EC_MAXMBX - 16)
            return mbx_finish(r, -1, 0x06070012);   // segmented: unsupported
    }
    if (size > r->size)
        return mbx_finish(r, -1, 0x06070012);
    memcpy(r->data, src, size);
    r->result_size = size;
    return mbx_finish(r, 0, 0);
}

static int
soem_mbx_cycle(struct ecat_mbx_req *r)
{
    ecx_contextt *ctx = &Soem.ctx;
    if (r->slave < 0 || r->slave >= Soem.slave_count)
        return mbx_finish(r, -1, SDO_ABORT_GENERAL);
    ec_slavet *s = &ctx->slavelist[r->slave + 1];
    uint16_t adr = s->configadr;
    uint8_t smstat = 0;
    int wkc;
    if (r->type == ECAT_MBX_REG) {
        wkc = ecx_FPRD(&ctx->port, adr, r->index, r->size, r->data
                       , MBX_DATAGRAM_TIMEOUT_US);
        if (wkc <= 0)
            return mbx_datagram_failed(r);
        r->result_size = r->size;
        return mbx_finish(r, 0, 0);
    }
    if (!s->mbx_l || s->mbx_l > EC_MAXMBX || !s->mbx_rl
        || s->mbx_rl > EC_MAXMBX || !(s->mbx_proto & ECT_MBXPROT_COE))
        return mbx_finish(r, -1, 0x06010000);
    if (++r->cycles > r->timeout_cycles)
        return mbx_finish(r, -1, SDO_ABORT_TIMEOUT);
    switch (r->step) {
    case MS_START:
    case MS_CHECK_IN:
        // Discard any stale message (eg, emergency) in the input mailbox
        wkc = ecx_FPRD(&ctx->port, adr, ECT_REG_SM1STAT, 1, &smstat
                       , MBX_DATAGRAM_TIMEOUT_US);
        if (wkc <= 0)
            return mbx_datagram_failed(r);
        r->step = (smstat & SM_MBX_FULL) ? MS_FLUSH : MS_SEND;
        return 0;
    case MS_FLUSH:
        wkc = ecx_FPRD(&ctx->port, adr, s->mbx_ro, s->mbx_rl, MbxBuf
                       , MBX_DATAGRAM_TIMEOUT_US);
        if (wkc <= 0)
            return mbx_datagram_failed(r);
        r->step = MS_CHECK_IN;
        return 0;
    case MS_SEND:
        mbx_build_sdo(s, r);
        wkc = ecx_FPWR(&ctx->port, adr, s->mbx_wo, s->mbx_l, MbxBuf
                       , MBX_DATAGRAM_TIMEOUT_US);
        if (wkc <= 0)
            return mbx_datagram_failed(r);
        r->step = MS_WAIT;
        return 0;
    case MS_WAIT:
        wkc = ecx_FPRD(&ctx->port, adr, ECT_REG_SM1STAT, 1, &smstat
                       , MBX_DATAGRAM_TIMEOUT_US);
        if (wkc <= 0)
            return mbx_datagram_failed(r);
        if (smstat & SM_MBX_FULL)
            r->step = MS_READ;
        return 0;
    case MS_READ:
        wkc = ecx_FPRD(&ctx->port, adr, s->mbx_ro, s->mbx_rl, MbxBuf
                       , MBX_DATAGRAM_TIMEOUT_US);
        if (wkc <= 0)
            return mbx_datagram_failed(r);
        if (mbx_parse(r))
            return 1;
        r->step = MS_WAIT;  // not our answer - wait for the next message
        return 0;
    }
    return mbx_finish(r, -1, SDO_ABORT_GENERAL);
}

static void
soem_close(void)
{
    ecx_contextt *ctx = &Soem.ctx;
    ctx->slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(ctx, 0);
    ecx_statecheck(ctx, 0, EC_STATE_INIT, EC_TIMEOUTSTATE);
    int i;
    for (i=1; i<=ctx->slavecount; i++)
        if (Soem.cfg.use_dc && ctx->slavelist[i].hasdc)
            ecx_dcsync0(ctx, i, FALSE, 0, 0);
    ecx_close(ctx);
}

const struct ecat_bus_ops ecat_bus_soem = {
    .name = "soem",
    .init = soem_init, .go_op = soem_go_op, .exchange = soem_exchange,
    .dc_time = soem_dc_time, .check_state = soem_check_state,
    .mbx_cycle = soem_mbx_cycle, .close = soem_close,
};
