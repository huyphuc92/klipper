#ifndef __LINUX_ECAT_BUS_H
#define __LINUX_ECAT_BUS_H
// EtherCAT bus abstraction (real SOEM backend or built-in simulator)
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// This header (and ecat_bus_soem.c / ecat_bus_sim.c) does not depend on
// any Klipper headers so that it can also be used by the standalone
// test program in scripts/ethercat/ecat_test.c.

#include <stdint.h> // uint16_t

#define ECAT_MAX_SLAVES 8
// Largest SDO upload / register read handled (10F3h messages are 30 bytes)
#define ECAT_SDO_MAX 32

// Process data written to each CiA 402 drive every cycle (RxPDO)
struct ecat_pdo_out {
    uint16_t controlword;       // 6040h
    int32_t target_position;    // 607Ah
};

// Process data read from each CiA 402 drive every cycle (TxPDO)
struct ecat_pdo_in {
    uint16_t error_code;        // 603Fh
    uint16_t statusword;        // 6041h
    int32_t position_actual;    // 6064h
    int16_t torque_actual;      // 6077h (0.1% of rated torque)
    int32_t following_error;    // 60F4h
    uint32_t digital_inputs;    // 60FDh
};

// Mailbox (CoE SDO) or ESC register request handled by mbx_cycle()
enum { ECAT_MBX_SDO, ECAT_MBX_REG };
struct ecat_mbx_req {
    // Request
    int type, slave, write;             // slave is 0 based
    uint16_t index;                     // SDO index or ESC register address
    uint8_t sub;
    int size;                           // write size / read buffer size
    uint8_t data[ECAT_SDO_MAX];
    uint32_t timeout_cycles;
    // Result
    int ret;                            // 0 ok, -1 failed
    uint32_t abort_code;
    int result_size;
    // Backend state
    int step;
    uint32_t cycles, tries;
};

struct ecat_bus_config {
    const char *ifname;         // network interface ("eth0") or "sim"
    uint32_t cycle_ns;          // cycle time in nanoseconds
    int use_dc;                 // enable Distributed Clocks SYNC0
    int32_t sync0_shift_ns;     // SYNC0 shift
};

struct ecat_bus_ops {
    const char *name;
    // Scan the bus, configure PDO mapping and CSP mode, enter SAFE-OP.
    // Returns number of slaves found or negative on error (errbuf
    // contains a human readable reason).
    int (*init)(const struct ecat_bus_config *cfg, char *errbuf, int errlen);
    // Request OPERATIONAL state.  Cyclic exchange must already be
    // running in another thread.  Returns 0 on success.
    int (*go_op)(char *errbuf, int errlen);
    // Write outputs, send/receive one process data frame and read inputs.
    // Returns 0 on success, -1 if the working counter was wrong.
    int (*exchange)(const struct ecat_pdo_out *out, struct ecat_pdo_in *in
                    , int count);
    // Return the last DC reference time (ns) or 0 if no DC
    int64_t (*dc_time)(void);
    // Check that all slaves are still OPERATIONAL.  Called by the realtime
    // thread about once per second right after exchange(); must cost no
    // more than one short datagram in the normal case.  Returns 0 if ok.
    int (*check_state)(char *errbuf, int errlen);
    // Non-realtime mailbox / register access, called by the realtime
    // thread once per cycle right after exchange() while a request is
    // active.  Each call issues at most one short datagram so the cyclic
    // frame is never delayed and only one thread ever uses the network
    // card (SDO from another thread blocked the cyclic exchange for ~8 ms
    // and caused Omron error 83.03).  Returns 1 when the request is
    // finished (result fields filled), 0 while still in progress.
    int (*mbx_cycle)(struct ecat_mbx_req *req);
    // Return bus to INIT and close the socket.  Callers should first
    // disable the drives (see ecat_master.c) - stopping the frames while
    // a drive is enabled raises a drive error (Omron error 83).
    void (*close)(void);
};

extern const struct ecat_bus_ops ecat_bus_sim;
extern const struct ecat_bus_ops ecat_bus_soem;

// Simulator test hooks (only meaningful for ecat_bus_sim)
void ecat_sim_inject_fault(int slave, uint16_t error_code);
void ecat_sim_set_inputs(int slave, uint32_t digital_inputs);
void ecat_sim_set_power(int slave, int on);

// SDO abort codes used by the backends (CiA 301)
#define SDO_ABORT_TIMEOUT       0x05040000
#define SDO_ABORT_NO_OBJECT     0x06020000
#define SDO_ABORT_READ_ONLY     0x06010002
#define SDO_ABORT_SIZE          0x06070010
#define SDO_ABORT_RANGE         0x06090030
#define SDO_ABORT_GENERAL       0x08000000

// CiA 402 helpers (shared by klipper_mcu and the standalone test program)
enum {
    CIA402_NOT_READY, CIA402_SWITCH_ON_DISABLED, CIA402_READY_TO_SWITCH_ON,
    CIA402_SWITCHED_ON, CIA402_OPERATION_ENABLED, CIA402_QUICK_STOP_ACTIVE,
    CIA402_FAULT_REACTION_ACTIVE, CIA402_FAULT,
};

enum {
    CW_DISABLE_VOLTAGE = 0x0000, CW_QUICK_STOP = 0x0002,
    CW_SHUTDOWN = 0x0006, CW_SWITCH_ON = 0x0007, CW_ENABLE_OPERATION = 0x000f,
    CW_FAULT_RESET = 0x0080,
};

static inline int
cia402_state(uint16_t sw)
{
    if ((sw & 0x4f) == 0x00) return CIA402_NOT_READY;
    if ((sw & 0x4f) == 0x40) return CIA402_SWITCH_ON_DISABLED;
    if ((sw & 0x6f) == 0x21) return CIA402_READY_TO_SWITCH_ON;
    if ((sw & 0x6f) == 0x23) return CIA402_SWITCHED_ON;
    if ((sw & 0x6f) == 0x27) return CIA402_OPERATION_ENABLED;
    if ((sw & 0x6f) == 0x07) return CIA402_QUICK_STOP_ACTIVE;
    if ((sw & 0x4f) == 0x0f) return CIA402_FAULT_REACTION_ACTIVE;
    if ((sw & 0x4f) == 0x08) return CIA402_FAULT;
    return CIA402_NOT_READY;
}

// Return the controlword needed to move one step closer to the
// requested state ("enable" true = Operation enabled, false = Ready to
// switch on).  'cycle' is used to toggle the fault reset bit.
static inline uint16_t
cia402_next_controlword(uint16_t sw, int enable, uint32_t cycle)
{
    switch (cia402_state(sw)) {
    case CIA402_FAULT:
        // Fault reset is triggered on a rising edge of bit 7 (100ms
        // pulses, as verified on the Omron 1S for error 83)
        return (cycle % 200) < 100 ? CW_FAULT_RESET : CW_DISABLE_VOLTAGE;
    case CIA402_SWITCH_ON_DISABLED:
        return CW_SHUTDOWN;
    case CIA402_READY_TO_SWITCH_ON:
        return enable ? CW_SWITCH_ON : CW_SHUTDOWN;
    case CIA402_SWITCHED_ON:
        return enable ? CW_ENABLE_OPERATION : CW_SHUTDOWN;
    case CIA402_OPERATION_ENABLED:
        return enable ? CW_ENABLE_OPERATION : CW_SHUTDOWN;
    case CIA402_QUICK_STOP_ACTIVE:
        return CW_DISABLE_VOLTAGE;
    default:
        return CW_DISABLE_VOLTAGE;
    }
}

// Phase controller keeping the Linux cycle aligned with the DC SYNC0
// event (same algorithm as the verified phase 1 test, ecmove.c): the
// cyclic frame is sent 'sync_offset' ns after SYNC0.  Returns the time
// correction to add to the next cycle.
static inline int64_t
ecat_dc_sync(int64_t dc_time, int64_t cycle_ns, int64_t sync_offset
             , int64_t *integral, int64_t *phase_error)
{
    int64_t delta = (dc_time - sync_offset) % cycle_ns;
    if (delta > cycle_ns / 2)
        delta -= cycle_ns;
    if (delta > 0)
        (*integral)++;
    if (delta < 0)
        (*integral)--;
    *phase_error = delta;
    return -(delta / 100) - (*integral / 20);
}

#define ECAT_DC_SYNC_OFFSET_NS 50000

#endif // ecat_bus.h
