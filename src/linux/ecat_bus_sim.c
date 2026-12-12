// Simulated EtherCAT bus with CiA 402 servo drives (no hardware needed)
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Each simulated slave implements the CiA 402 power state machine, a
// small CoE object dictionary (gains, inertia ratio, load estimation,
// store parameters - indexes of the Omron 1S series) and a toy position
// loop whose tracking and stability depend on those gains (see
// sim_plant_cycle()).  The plant is only meant to exercise
// ETHERCAT_SDO_* and ETHERCAT_TUNE, not to predict real tuning results.
// It raises a fault, like a real drive would, if the commanded position jumps too far in one cycle or if
// the following error becomes too large.  This lets the whole Klipper ->
// klipper_mcu -> EtherCAT path be tested before a servo is connected.

#include <math.h> // exp
#include <stdio.h> // snprintf
#include <string.h> // memset
#include "ecat_bus.h"

// Limits used to emulate drive protection (in encoder counts, 23bit)
#define SIM_COUNTS_PER_REV      (1 << 23)
#define SIM_MAX_RPM             6000
#define SIM_FOLLOWING_LIMIT     (SIM_COUNTS_PER_REV * 2)  // 2 revolutions
#define SIM_ENABLE_DELAY_CYCLES 50   // brake release / servo-on delay
#define SIM_INITIAL_POSITION    123456789

enum {
    SW_SOD = 0x0250, SW_RTSO = 0x0231, SW_SO = 0x0233, SW_OE = 0x0237,
    SW_QSA = 0x0217, SW_FRA = 0x021f, SW_FAULT = 0x0218,
};

/****************************************************************
 * Simulated object dictionary
 ****************************************************************/

enum { OF_RO = 1, OF_WO = 2 };

struct sim_od_def {
    uint16_t index;
    uint8_t sub, size, flags;
    int32_t value, minval, maxval;
};

// Defaults copied from the R88D-1SN04H-ECT object dump (od_full.csv)
static const struct sim_od_def sim_od_defs[] = {
    { 0x1000, 0x00, 4, OF_RO, 0x000A0192, 0, 0 },
    { 0x1010, 0x01, 4, 0, 1, 0, -1 },                   // Store parameters
    { 0x2200, 0x00, 1, 0, 1, 0, 15 },                   // Comm. error setting
    { 0x3001, 0x01, 4, 0, 0, 0, 30000 },                // Inertia ratio (%)
    { 0x3001, 0x81, 4, OF_RO, 0, 0, 0 },                // Inertia ratio display
    { 0x3002, 0xF1, 4, OF_WO, 0, 0, -1 },               // Apply optimized
    { 0x3002, 0xFF, 4, OF_RO, 0, 0, 0 },
    { 0x3112, 0x01, 4, 0, 300, 0, 1000 },               // ODF vel. FF (0.1%)
    { 0x3213, 0x01, 4, 0, 66, 0, 5000 },                // Pos. gain 1 (0.1Hz)
    { 0x3214, 0x01, 4, 0, 66, 0, 5000 },                // Pos. gain 2
    { 0x3223, 0x01, 4, 0, 316, 1, 32767 },              // Vel. P gain 1 (0.1Hz)
    { 0x3223, 0x02, 4, 0, 77, 0, 32767 },               // Vel. I gain 1 (0.1Hz)
    { 0x3224, 0x01, 4, 0, 316, 1, 32767 },
    { 0x3224, 0x02, 4, 0, 77, 0, 32767 },
    { 0x3233, 0x01, 4, 0, 1, 0, 1 },                    // Torque filter enable
    { 0x3233, 0x02, 4, 0, 2212, 10, 50000 },            // Torque filter (0.1Hz)
    { 0x3234, 0x01, 4, 0, 1, 0, 1 },
    { 0x3234, 0x02, 4, 0, 2212, 10, 50000 },
    { 0x3B80, 0x01, 4, 0, 0, 0, 1 },                    // Inertia ratio update
    { 0x3B80, 0x02, 4, 0, 0, 0, 1 },
    { 0x3B80, 0x03, 4, 0, 0, 0, 1 },
    { 0x3B80, 0x04, 4, 0, 0, 0, 1 },
    { 0x3B80, 0x05, 4, 0, 100, 0, 200 },
    { 0x3B80, 0x06, 4, 0, 1, 0, 2 },
    { 0x3B80, 0xFF, 4, OF_RO, 0, 0, 0 },
    { 0x6060, 0x00, 1, 0, 8, -128, 127 },
    { 0x1C32, 0x0B, 2, OF_RO, 0, 0, 0 },                // SM-Event Missed
    { 0x1C32, 0x0C, 2, OF_RO, 0, 0, 0 },                // Cycle Time Too Small
};
#define SIM_OD_COUNT (sizeof(sim_od_defs) / sizeof(sim_od_defs[0]))

enum {
    OD_INERTIA = 3, OD_INERTIA_DISP = 4, OD_VFF = 7, OD_KP = 8, OD_KV = 10,
    OD_TF_EN = 14, OD_TF = 15, OD_EST = 18,
};

#define SIM_SAVE_SIGNATURE 0x65766173   // "save"

// Real load inertia ratio of the simulated machines (% of rotor inertia)
#define SIM_TRUE_INERTIA(slave) (300 + 100 * (slave))
// Mechanical resonance limit of the simulated velocity loop (Hz)
#define SIM_KV_LIMIT 60.

struct sim_slave {
    uint16_t statusword, error_code, last_cw;
    int32_t actual, last_target;
    // Position without vibration ripple (wrapping 32 bit counter) and
    // its sub-count part
    int32_t smooth;
    double actual_frac;
    int32_t od[SIM_OD_COUNT], od_saved[SIM_OD_COUNT];
    double inertia_est, osc_phase, last_vel;
    uint32_t delay;
    int64_t max_step;
    int16_t torque;
    uint16_t last_fault;
    volatile uint16_t inject_error;
    volatile uint32_t inputs;
};

static struct {
    struct sim_slave slaves[ECAT_MAX_SLAVES];
    uint32_t cycle_ns;
    int count;          // drives found by the last sim_init()
} Sim;

// Simulated drives that are switched off (bit per slave).  Kept across
// sim_init() so that a "switched off" drive stays missing on retries.
static volatile uint32_t sim_off_mask;

// Drives are connected in a line: everything after the first drive that
// is switched off is unreachable
static int
sim_reachable(void)
{
    int i;
    for (i=0; i<ECAT_MAX_SLAVES; i++)
        if (sim_off_mask & (1u << i))
            break;
    return i;
}

static int
sim_init(const struct ecat_bus_config *cfg, char *errbuf, int errlen)
{
    memset(&Sim, 0, sizeof(Sim));
    Sim.cycle_ns = cfg->cycle_ns;
    double cycles_per_sec = 1e9 / cfg->cycle_ns;
    int i;
    for (i=0; i<ECAT_MAX_SLAVES; i++) {
        struct sim_slave *s = &Sim.slaves[i];
        s->statusword = SW_SOD;
        // Give each simulated drive a different multi-turn position
        s->actual = s->last_target = SIM_INITIAL_POSITION + i * 1000000;
        s->actual_frac = 0.;
        s->smooth = s->actual;
        s->max_step = (int64_t)SIM_MAX_RPM * SIM_COUNTS_PER_REV
                      / 60. / cycles_per_sec;
        int j;
        for (j=0; j<SIM_OD_COUNT; j++)
            s->od[j] = s->od_saved[j] = sim_od_defs[j].value;
    }
    Sim.count = sim_reachable();
    return Sim.count;
}

static int
sim_go_op(char *errbuf, int errlen)
{
    return 0;
}

static void
sim_fault(struct sim_slave *s, uint16_t code)
{
    s->statusword = SW_FAULT;
    s->error_code = code;
    s->last_fault = code;
}

static int32_t
od_get(struct sim_slave *s, int idx)
{
    return __atomic_load_n(&s->od[idx], __ATOMIC_RELAXED);
}

static void
od_set(struct sim_slave *s, int idx, int32_t v)
{
    __atomic_store_n(&s->od[idx], v, __ATOMIC_RELAXED);
}

// Toy servo loop.  Position loop bandwidth Kp with velocity feed-forward;
// the velocity loop bandwidth seen by the machine scales with the ratio
// of the configured to the real inertia ratio.  The loop "vibrates" (the
// reported position and torque get a ripple) when the velocity gain
// exceeds the mechanical limit, when the position gain exceeds the
// velocity loop bandwidth, or when the torque filter is too slow for the
// velocity gain.
static void
sim_plant_cycle(struct sim_slave *s, int32_t target, int64_t step)
{
    int slave = s - Sim.slaves;
    double dt = Sim.cycle_ns * 1e-9;
    double j_true = SIM_TRUE_INERTIA(slave);
    // Load characteristic estimation (3B80h-01 = 1) while moving
    if (od_get(s, OD_EST)) {
        if (step > 50 || step < -50)
            s->inertia_est += (j_true - s->inertia_est) * 0.002;
        od_set(s, OD_INERTIA_DISP, (int32_t)(s->inertia_est + .5));
    } else {
        s->inertia_est = od_get(s, OD_INERTIA);
        od_set(s, OD_INERTIA_DISP, od_get(s, OD_INERTIA));
    }
    double j_set = s->inertia_est;
    double kp = od_get(s, OD_KP) * 0.1, kv = od_get(s, OD_KV) * 0.1;
    double tf = od_get(s, OD_TF_EN) ? od_get(s, OD_TF) * 0.1 : 1e5;
    double vff = od_get(s, OD_VFF) * 0.001;
    double kv_eff = kv * (100. + j_set) / (100. + j_true);
    double kp_eff = kp < kv_eff ? kp : kv_eff;
    double alpha = 1. - exp(-2. * M_PI * kp_eff * dt);
    if (alpha < 0.0005)
        alpha = 0.0005;
    // Positions are 32 bit counters that wrap around like on a real drive
    // (the extruder passes 2^31 counts after ~8 m of filament), so only
    // work with wrapped differences.
    double rel = (double)(int32_t)((uint32_t)target - (uint32_t)s->smooth)
        - s->actual_frac;
    double vel = vff * step + alpha * (rel - vff * step);
    double move = vel + s->actual_frac;
    int64_t whole = (int64_t)move;
    s->actual_frac = move - whole;
    s->smooth = (int32_t)((uint32_t)s->smooth + (uint32_t)whole);
    // Stability margin (> 1 means unstable)
    double m = kv_eff / SIM_KV_LIMIT;
    double kp_m = kp / (1.5 * (kv_eff > 0.1 ? kv_eff : 0.1));
    if (kp_m > m)
        m = kp_m;
    if (3. * kv / tf > m)
        m = 3. * kv / tf;
    double ripple = 0., tq_ripple = 0.;
    if (m > 1.) {
        s->osc_phase += 2. * M_PI * 0.37;   // aliased high frequency
        double amp = (m - 1.) * 4000.;
        if (amp > 200000.)
            amp = 200000.;
        ripple = amp * sin(s->osc_phase);
        tq_ripple = (m - 1.) * 400. * sin(s->osc_phase);
    }
    double acc = vel - s->last_vel;
    s->last_vel = vel;
    s->actual = (int32_t)((uint32_t)s->smooth + (uint32_t)(int32_t)ripple);
    // Torque in 0.1% of rated: friction + inertia * acceleration
    double tq = (vel > 1. ? 25. : vel < -1. ? -25. : 0.)
        + acc * (100. + j_true) * 0.00005 + tq_ripple;
    if (tq > 3000.) tq = 3000.;
    if (tq < -3000.) tq = -3000.;
    s->torque = (int16_t)tq;
}

static void
sim_slave_cycle(struct sim_slave *s, const struct ecat_pdo_out *o)
{
    uint16_t cw = o->controlword, last_cw = s->last_cw;
    s->last_cw = cw;
    if (s->inject_error) {
        sim_fault(s, s->inject_error);
        s->inject_error = 0;
    }
    int is_shutdown = (cw & 0x87) == 0x06;
    int is_switch_on = (cw & 0x8f) == 0x07;
    int is_enable = (cw & 0x8f) == 0x0f;
    int is_disable_voltage = (cw & 0x82) == 0x00;
    int is_quick_stop = (cw & 0x86) == 0x02;
    switch (s->statusword) {
    case SW_FAULT:
        if ((cw & 0x80) && !(last_cw & 0x80)) {
            s->statusword = SW_SOD;
            s->error_code = 0;
        }
        break;
    case SW_SOD:
        if (is_shutdown)
            s->statusword = SW_RTSO;
        break;
    case SW_RTSO:
        if (is_switch_on || is_enable)
            s->statusword = SW_SO;
        else if (is_disable_voltage || is_quick_stop)
            s->statusword = SW_SOD;
        break;
    case SW_SO:
        if (is_enable) {
            if (++s->delay >= SIM_ENABLE_DELAY_CYCLES) {
                s->delay = 0;
                s->statusword = SW_OE;
                s->last_target = o->target_position;
            }
        } else {
            s->delay = 0;
            if (is_shutdown)
                s->statusword = SW_RTSO;
            else if (is_disable_voltage || is_quick_stop)
                s->statusword = SW_SOD;
        }
        break;
    case SW_OE:
        if (is_switch_on)
            s->statusword = SW_SO;
        else if (is_shutdown)
            s->statusword = SW_RTSO;
        else if (is_quick_stop)
            s->statusword = SW_QSA;
        else if (is_disable_voltage)
            s->statusword = SW_SOD;
        break;
    case SW_QSA:
        if (is_disable_voltage)
            s->statusword = SW_SOD;
        break;
    }

    if (s->statusword == SW_OE) {
        // Cyclic synchronous position mode
        int32_t target = o->target_position;
        int64_t step = (int64_t)(int32_t)(target - s->last_target);
        s->last_target = target;
        if (step > s->max_step || step < -s->max_step) {
            // Real drives report an overspeed / command error here
            sim_fault(s, 0x8611);
            return;
        }
        sim_plant_cycle(s, target, step);
        int32_t ferr = (int32_t)((uint32_t)target - (uint32_t)s->actual);
        if (ferr > SIM_FOLLOWING_LIMIT || ferr < -SIM_FOLLOWING_LIMIT)
            sim_fault(s, 0x8611);
    } else {
        s->smooth = s->actual;
        s->actual_frac = 0.;
        s->torque = 0;
        s->last_vel = 0.;
    }
}

static int
sim_exchange(const struct ecat_pdo_out *out, struct ecat_pdo_in *in, int count)
{
    int i;
    if (sim_reachable() < Sim.count)
        // A drive was switched off - frames no longer come back
        return -1;
    for (i=0; i<count && i<ECAT_MAX_SLAVES; i++) {
        struct sim_slave *s = &Sim.slaves[i];
        sim_slave_cycle(s, &out[i]);
        in[i].statusword = s->statusword;
        in[i].error_code = s->error_code;
        in[i].position_actual = s->actual;
        in[i].following_error = (int32_t)((uint32_t)s->last_target
                                             - (uint32_t)s->actual);
        in[i].torque_actual = s->torque;
        in[i].digital_inputs = s->inputs;
    }
    return 0;
}

static int64_t
sim_dc_time(void)
{
    // The simulator follows the Linux clock - no DC phase correction
    return 0;
}

static int
sim_check_state(char *errbuf, int errlen)
{
    int n = sim_reachable();
    if (n < Sim.count) {
        snprintf(errbuf, errlen, "simulated slave %d switched off", n);
        return -1;
    }
    return 0;
}

// Diagnosis history (10F3h): 20 message slots, one message stored in
// sub 06h describing the last simulated fault (ETG.1020 layout)
static int
sim_diag_history(struct sim_slave *s, uint8_t sub, uint8_t *data, int *size
                 , uint32_t *abort_code)
{
    uint8_t msg[30];
    memset(msg, 0, sizeof(msg));
    int len = 1;
    uint32_t v = 0;
    switch (sub) {
    case 0x00: v = 0x19; break;
    case 0x01: v = 20; break;                           // max messages
    case 0x02: v = s->last_fault ? 0x06 : 0x00; break;  // newest message
    case 0x03: v = 0; break;
    case 0x04: v = s->last_fault ? 1 : 0; break;
    case 0x05: v = 0x20; len = 2; break;
    default:
        if (sub < 0x06 || sub > 0x19) {
            *abort_code = 0x06090011;
            return -1;
        }
        if (sub == 0x06 && s->last_fault) {
            uint32_t code = 0xE0000000 | s->last_fault;
            memcpy(&msg[0], &code, 4);
            msg[4] = 0x02;                              // error
            memcpy(&msg[6], &s->last_fault, 2);         // text id
        }
        len = sizeof(msg);
    }
    if (*size < len) {
        *abort_code = SDO_ABORT_SIZE;
        return -1;
    }
    if (len == sizeof(msg))
        memcpy(data, msg, len);
    else
        memcpy(data, &v, len);
    *size = len;
    return 0;
}

static int
sim_sdo(int slave, int write, uint16_t index, uint8_t sub, uint8_t *data
        , int *size, int unused, uint32_t *abort_code)
{
    *abort_code = 0;
    if (slave < 0 || slave >= ECAT_MAX_SLAVES) {
        *abort_code = SDO_ABORT_GENERAL;
        return -1;
    }
    struct sim_slave *s = &Sim.slaves[slave];
    if (index == 0x10F3 && !write)
        return sim_diag_history(s, sub, data, size, abort_code);
    int j;
    for (j=0; j<SIM_OD_COUNT; j++)
        if (sim_od_defs[j].index == index && sim_od_defs[j].sub == sub)
            break;
    if (j >= SIM_OD_COUNT) {
        *abort_code = SDO_ABORT_NO_OBJECT;
        return -1;
    }
    const struct sim_od_def *d = &sim_od_defs[j];
    if (!write) {
        if (d->flags & OF_WO) {
            *abort_code = 0x06010001;   // write only
            return -1;
        }
        if (*size < d->size) {
            *abort_code = SDO_ABORT_SIZE;
            return -1;
        }
        int32_t v = od_get(s, j);
        memcpy(data, &v, d->size);    // little endian host
        *size = d->size;
        return 0;
    }
    if (d->flags & OF_RO) {
        *abort_code = SDO_ABORT_READ_ONLY;
        return -1;
    }
    if (*size != d->size) {
        *abort_code = SDO_ABORT_SIZE;
        return -1;
    }
    int32_t v = 0;
    memcpy(&v, data, d->size);
    if (d->size == 1)
        v = (index == 0x6060) ? (int8_t)v : (uint8_t)v;
    else if (d->size == 2)
        v = (int16_t)v;
    if (index == 0x1010) {
        if ((uint32_t)v != SIM_SAVE_SIGNATURE) {
            *abort_code = 0x08000020;   // cannot store
            return -1;
        }
        for (j=0; j<SIM_OD_COUNT; j++)
            s->od_saved[j] = od_get(s, j);
        return 0;
    }
    if (d->maxval >= d->minval && (v < d->minval || v > d->maxval)) {
        *abort_code = SDO_ABORT_RANGE;
        return -1;
    }
    if (index == 0x3002)
        return 0;   // "apply optimized parameters" - nothing to do
    od_set(s, j, v);
    return 0;
}

// Simulated ESC registers: all error counters stay at zero
static int
sim_reg_read(int slave, uint16_t addr, uint8_t *data, int size)
{
    if (slave < 0 || slave >= ECAT_MAX_SLAVES)
        return -1;
    memset(data, 0, size);
    return 0;
}

static int
sim_mbx_cycle(struct ecat_mbx_req *r)
{
    int size = r->size;
    uint32_t abort_code = 0;
    if (r->type == ECAT_MBX_REG)
        r->ret = sim_reg_read(r->slave, r->index, r->data, size);
    else
        r->ret = sim_sdo(r->slave, r->write, r->index, r->sub, r->data
                         , &size, 0, &abort_code);
    r->abort_code = abort_code;
    r->result_size = r->ret ? 0 : size;
    return 1;
}

static void
sim_close(void)
{
}

void
ecat_sim_inject_fault(int slave, uint16_t error_code)
{
    if (slave >= 0 && slave < ECAT_MAX_SLAVES)
        Sim.slaves[slave].inject_error = error_code;
}

void
ecat_sim_set_inputs(int slave, uint32_t digital_inputs)
{
    if (slave >= 0 && slave < ECAT_MAX_SLAVES)
        Sim.slaves[slave].inputs = digital_inputs;
}

void
ecat_sim_set_power(int slave, int on)
{
    if (slave < 0 || slave >= ECAT_MAX_SLAVES)
        return;
    if (on)
        sim_off_mask &= ~(1u << slave);
    else
        sim_off_mask |= 1u << slave;
}

const struct ecat_bus_ops ecat_bus_sim = {
    .name = "sim",
    .init = sim_init, .go_op = sim_go_op, .exchange = sim_exchange,
    .dc_time = sim_dc_time, .check_state = sim_check_state,
    .mbx_cycle = sim_mbx_cycle, .close = sim_close,
};
