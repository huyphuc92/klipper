// Simulated EtherCAT bus with CiA 402 servo drives (no hardware needed)
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Each simulated slave implements the CiA 402 power state machine and a
// simple position loop (first order lag).  It raises a fault, like a real
// drive would, if the commanded position jumps too far in one cycle or if
// the following error becomes too large.  This lets the whole Klipper ->
// klipper_mcu -> EtherCAT path be tested before a servo is connected.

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

struct sim_slave {
    uint16_t statusword, error_code, last_cw;
    int32_t actual, last_target;
    double actual_frac; // sub-count part of the simulated position
    uint32_t delay;
    int64_t max_step;
    volatile uint16_t inject_error;
    volatile uint32_t inputs;
};

static struct {
    struct sim_slave slaves[ECAT_MAX_SLAVES];
    uint32_t cycle_ns;
} Sim;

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
        s->max_step = (int64_t)SIM_MAX_RPM * SIM_COUNTS_PER_REV
                      / 60. / cycles_per_sec;
    }
    return ECAT_MAX_SLAVES;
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
        // Positions are 32 bit counters that wrap around like on a real
        // drive (the extruder passes 2^31 counts after ~8 m of filament),
        // so only work with wrapped differences.
        int32_t diff = (int32_t)((uint32_t)target - (uint32_t)s->actual);
        double move = diff * 0.5 + s->actual_frac;
        int64_t whole = (int64_t)move;
        s->actual_frac = move - whole;
        s->actual = (int32_t)((uint32_t)s->actual + (uint32_t)whole);
        int32_t ferr = (int32_t)((uint32_t)target - (uint32_t)s->actual);
        if (ferr > SIM_FOLLOWING_LIMIT || ferr < -SIM_FOLLOWING_LIMIT)
            sim_fault(s, 0x8611);
    } else {
        s->actual_frac = 0.;
    }
}

static int
sim_exchange(const struct ecat_pdo_out *out, struct ecat_pdo_in *in, int count)
{
    int i;
    for (i=0; i<count && i<ECAT_MAX_SLAVES; i++) {
        struct sim_slave *s = &Sim.slaves[i];
        sim_slave_cycle(s, &out[i]);
        in[i].statusword = s->statusword;
        in[i].error_code = s->error_code;
        in[i].position_actual = s->actual;
        in[i].following_error = (int32_t)((uint32_t)s->last_target
                                             - (uint32_t)s->actual);
        in[i].torque_actual = s->statusword == SW_OE ? 25 : 0;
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
    return 0;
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

const struct ecat_bus_ops ecat_bus_sim = {
    .name = "sim",
    .init = sim_init, .go_op = sim_go_op, .exchange = sim_exchange,
    .dc_time = sim_dc_time, .check_state = sim_check_state, .close = sim_close,
};
