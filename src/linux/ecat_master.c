// EtherCAT master running inside klipper_mcu (realtime cyclic thread)
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Threads:
//  - Klipper command thread (the normal klipper_mcu main loop): receives
//    queue_step etc. and pushes them into per-axis lock free rings
//    (ecat_stepper.c).  A periodic timer polls the realtime thread for
//    errors and turns them into a Klipper shutdown.
//  - "ecat-mgmt" thread: brings the bus up (scan, PDO mapping, CSP mode,
//    DC, SAFE-OP -> OP) and then exits.  Not realtime.
//  - "ecat-rt" thread: SCHED_FIFO, pinned to one CPU.  Every cycle it
//    converts the queued step sequence into an absolute position for each
//    drive (607Ah), runs the CiA 402 state machine and exchanges process
//    data with the drives.  Once the bus is OP it also does all non
//    cyclic traffic (SDO, ESC registers, slave state check), one short
//    datagram per cycle after the cyclic frame.

#define _GNU_SOURCE
#include <errno.h> // EINTR
#include <pthread.h> // pthread_create
#include <sched.h> // cpu_set_t
#include <signal.h> // sigfillset
#include <stdio.h> // snprintf
#include <string.h> // memset
#include <time.h> // clock_nanosleep
#include <unistd.h> // _exit
#include "autoconf.h" // CONFIG_CLOCK_FREQ
#include "basecmd.h" // oid_alloc
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "sched.h" // DECL_TASK
#include "ecat.h" // struct ecat_axis
#include "ecat_bus.h" // ecat_bus_sim
#include "internal.h" // NSECS

enum {
    BS_IDLE, BS_STARTING, BS_SAFEOP, BS_OP, BS_ERROR,
};

enum {
    EE_NONE, EE_BUS_INIT, EE_BUS_OP, EE_BUS_LOST, EE_SLAVE_STATE,
    EE_NO_SLAVE, EE_SERVO_FAULT, EE_ENABLE_TIMEOUT, EE_MOVE_DISABLED,
    EE_TOO_FAR_PAST, EE_RT_SETUP, EE_HOST_TIMEOUT,
};

#define WKC_ERROR_LIMIT 3
#define ENABLE_TIMEOUT_NS 3000000000LL
#define PAST_LIMIT_US 5000
// Cycles of "disable operation" before "disable voltage" when stopping
#define DISABLE_HOLD_CYCLES 50
#define STOP_TIMEOUT_MS 500

static struct {
    // Configuration (written once by command thread before threads start)
    char ifname[64];
    struct ecat_bus_config cfg;
    const struct ecat_bus_ops *bus, *real;
    int real_count, sim_count;
    int cpu, priority;
    int configured;
    int64_t host_timeout_ns;
    // Axes
    struct ecat_axis *axes[ECAT_MAX_SLAVES];
    atomic_int axis_count;
    // Thread state
    pthread_t rt_thread, mgmt_thread;
    atomic_int bus_state, slave_count, rt_running, rt_is_realtime;
    atomic_int bus_inited, mgmt_started, sdo_ready;
    atomic_int mcu_shutdown, stopping, drives_off, exit_requested;
    atomic_llong last_host_ns;
    // Error reporting (first error wins)
    atomic_int error, error_reported;
    int error_slave;
    uint32_t error_value;
    char error_msg[96];
    // Statistics
    atomic_uint cycles, wkc_errors, max_latency_ns, last_latency_ns;
    atomic_int dc_error_ns;
    // Frame timing: a frame is "late" when it is sent after the drives'
    // next SYNC0 event (cycle - ECAT_DC_SYNC_OFFSET_NS after the planned
    // send time).  The drive then misses one set of outputs; it tolerates
    // a few in a row (Omron 1S: 2200h) before raising error 83.03.
    atomic_uint over_half, over_3q, late_frames, late_run, late_run_max;
    atomic_uint max_send_ns, max_exchange_ns;
    // Command thread polling
    struct timer poll_timer;
    // SDO request handed from the command thread to the rt thread.
    // sdo_state: SDO_IDLE -> SDO_PENDING (command thread) -> SDO_DONE
    // (rt thread) -> SDO_IDLE (command thread, after reporting)
    atomic_int sdo_state;
    struct {
        uint8_t seq, slave, type, write, sub, size;
        uint16_t index;
        uint32_t value, timeout_us;
        // Result
        int32_t status;
        uint32_t abort_code;
        uint8_t result_size;
        uint8_t data[ECAT_SDO_MAX];
    } sdo;
} Ecat;

enum { MBX_SDO, MBX_REG };

enum { SDO_IDLE, SDO_PENDING, SDO_DONE };
// Result status of an SDO request
enum { SDO_ST_OK = 0, SDO_ST_PENDING = 1, SDO_ST_ABORT = -1, SDO_ST_BUSY = -2,
       SDO_ST_NOBUS = -3 };

static struct task_wake ecat_wake;

/****************************************************************
 * Error handling
 ****************************************************************/

static void
ecat_set_error(int code, int slave, uint32_t value, const char *msg)
{
    int expected = EE_NONE;
    if (atomic_load(&Ecat.error))
        return;
    Ecat.error_slave = slave;
    Ecat.error_value = value;
    snprintf(Ecat.error_msg, sizeof(Ecat.error_msg), "%s", msg ? msg : "");
    atomic_compare_exchange_strong(&Ecat.error, &expected, code);
    atomic_store(&Ecat.bus_state, BS_ERROR);
}

/****************************************************************
 * Step sequence evaluation (realtime thread)
 ****************************************************************/

static void
axis_discard_queue(struct ecat_axis *a, uint32_t until_head)
{
    atomic_store_explicit(&a->ring_tail, until_head, memory_order_release);
    a->active = 0;
    a->count = 0;
}

// Advance the virtual stepper of an axis up to 'clock'
static void
axis_advance(struct ecat_axis *a, uint32_t clock, uint32_t past_ticks)
{
    // Handle stop (homing trigger / shutdown) requests
    uint32_t seq = atomic_load_explicit(&a->stop_seq, memory_order_acquire);
    if (seq != a->rt_stop_seq) {
        a->rt_stop_seq = seq;
        axis_discard_queue(a, atomic_load(&a->stop_head));
    }
    for (;;) {
        if (!a->active) {
            uint32_t tail = atomic_load_explicit(&a->ring_tail
                                                 , memory_order_relaxed);
            uint32_t head = atomic_load_explicit(&a->ring_head
                                                 , memory_order_acquire);
            if (tail == head)
                return;
            struct ecat_move *m = &a->ring[tail & (ECAT_RING_SIZE-1)];
            if (m->type == EM_RESET) {
                a->next_step_time = m->interval;
            } else {
                a->next_step_time += m->interval;
                a->interval = m->interval + m->add;
                a->add = m->add;
                a->count = m->count;
                a->dir = m->dir;
                a->active = 1;
            }
            atomic_store_explicit(&a->ring_tail, tail + 1
                                  , memory_order_release);
            continue;
        }
        // Take all steps due at or before 'clock'
        if ((int32_t)(a->next_step_time - clock) > 0)
            return;
        if ((int32_t)(clock - a->next_step_time) > (int32_t)past_ticks)
            ecat_set_error(EE_TOO_FAR_PAST, a->slave, 0, NULL);
        a->step_pos += a->dir ? 1 : -1;
        if (--a->count) {
            a->next_step_time += a->interval;
            a->interval += a->add;
        } else {
            a->active = 0;
        }
    }
}

static int32_t
axis_counts(struct ecat_axis *a)
{
    int64_t v = a->step_pos * a->num;
    // Round to nearest
    if (v >= 0)
        v = (v + a->den / 2) / a->den;
    else
        v = -((-v + a->den / 2) / a->den);
    return (int32_t)v;
}

/****************************************************************
 * Realtime thread
 ****************************************************************/

// Accumulate following error / torque statistics (used by ETHERCAT_TUNE)
static void
axis_update_stats(struct ecat_axis *a, const struct ecat_pdo_in *in)
{
    struct ecat_axis_stats *st = &a->stats;
    uint32_t r = atomic_load_explicit(&a->stats_reset, memory_order_acquire);
    atomic_fetch_add_explicit(&a->stats_seq, 1, memory_order_acq_rel);
    if (r != a->rt_stats_reset) {
        a->rt_stats_reset = r;
        memset(st, 0, sizeof(*st));
    }
    if (a->enabled_rt) {
        int32_t fe = in->following_error;
        int16_t tq = in->torque_actual;
        if (!st->count) {
            st->ferr_min = st->ferr_max = fe;
            st->torque_min = st->torque_max = tq;
        }
        st->count++;
        st->ferr_sum += fe;
        st->ferr_sq += (uint64_t)((int64_t)fe * fe);
        st->torque_sum += tq;
        st->torque_sq += (uint64_t)((int32_t)tq * tq);
        if (fe < st->ferr_min) st->ferr_min = fe;
        if (fe > st->ferr_max) st->ferr_max = fe;
        if (tq < st->torque_min) st->torque_min = tq;
        if (tq > st->torque_max) st->torque_max = tq;
    }
    atomic_fetch_add_explicit(&a->stats_seq, 1, memory_order_release);
}

static void
ts_add_ns(struct timespec *ts, int64_t ns)
{
    int64_t t = (int64_t)ts->tv_nsec + ns;
    while (t >= NSECS) {
        t -= NSECS;
        ts->tv_sec++;
    }
    while (t < 0) {
        t += NSECS;
        ts->tv_sec--;
    }
    ts->tv_nsec = t;
}

static int64_t
ts_diff_ns(const struct timespec *a, const struct timespec *b)
{
    return ((int64_t)a->tv_sec - b->tv_sec) * NSECS
        + (a->tv_nsec - b->tv_nsec);
}

static int64_t
ts_to_ns(const struct timespec *ts)
{
    return (int64_t)ts->tv_sec * NSECS + ts->tv_nsec;
}

// Disable the drives if klippy stops talking to us while they are enabled
static void
check_host_timeout(const struct timespec *now)
{
    int64_t last = atomic_load(&Ecat.last_host_ns);
    if (!Ecat.host_timeout_ns || !last)
        return;
    if (ts_to_ns(now) - last < Ecat.host_timeout_ns)
        return;
    int i, naxes = atomic_load(&Ecat.axis_count), any = 0;
    for (i=0; i<naxes; i++)
        any |= atomic_load(&Ecat.axes[i]->enable_req);
    if (any)
        ecat_set_error(EE_HOST_TIMEOUT, 0, 0, NULL);
}

static void
atomic_max(atomic_uint *v, uint32_t val)
{
    if (val > atomic_load(v))
        atomic_store(v, val);
}

// Track how close each frame came to missing the drives' SYNC0 deadline
static void
update_frame_timing(int64_t send_ns, int64_t exchange_ns, int64_t cycle_ns)
{
    if (send_ns < 0)
        send_ns = 0;
    if (exchange_ns < 0)
        exchange_ns = 0;
    atomic_max(&Ecat.max_send_ns, send_ns);
    atomic_max(&Ecat.max_exchange_ns, exchange_ns);
    if (send_ns > cycle_ns / 2)
        atomic_fetch_add(&Ecat.over_half, 1);
    if (send_ns > cycle_ns * 3 / 4)
        atomic_fetch_add(&Ecat.over_3q, 1);
    if (send_ns >= cycle_ns - ECAT_DC_SYNC_OFFSET_NS) {
        atomic_fetch_add(&Ecat.late_frames, 1);
        uint32_t run = atomic_load(&Ecat.late_run) + 1;
        atomic_store(&Ecat.late_run, run);
        atomic_max(&Ecat.late_run_max, run);
    } else {
        atomic_store(&Ecat.late_run, 0);
    }
}

// Non cyclic bus traffic, done by the realtime thread right after the
// cyclic exchange so that only one thread ever uses the network card:
// a pending SDO / register request advances by one datagram per cycle,
// otherwise the slave states are checked about once per second.
#define STATE_CHECK_NS 1000000000LL
#define REG_TIMEOUT_US 50000

static void
rt_service_mailbox(int64_t cycle_ns)
{
    static struct ecat_mbx_req req;
    static int active;
    static uint32_t check_cycles;
    if (!atomic_load(&Ecat.sdo_ready))
        return;
    if (!active && atomic_load_explicit(&Ecat.sdo_state, memory_order_acquire)
        == SDO_PENDING) {
        memset(&req, 0, sizeof(req));
        req.type = Ecat.sdo.type == MBX_REG ? ECAT_MBX_REG : ECAT_MBX_SDO;
        req.slave = Ecat.sdo.slave;
        req.write = Ecat.sdo.write;
        req.index = Ecat.sdo.index;
        req.sub = Ecat.sdo.sub;
        req.size = Ecat.sdo.size;
        if (req.size > ECAT_SDO_MAX)
            req.size = ECAT_SDO_MAX;
        if (req.write)
            memcpy(req.data, &Ecat.sdo.value, sizeof(Ecat.sdo.value));
        uint32_t timeout_us = Ecat.sdo.timeout_us;
        if (!timeout_us || req.type == ECAT_MBX_REG)
            timeout_us = REG_TIMEOUT_US;
        req.timeout_cycles = (uint64_t)timeout_us * 1000 / cycle_ns + 10;
        active = 1;
    }
    if (active) {
        if (!Ecat.bus->mbx_cycle(&req))
            return;
        active = 0;
        int size = req.result_size;
        if (req.ret || size < 0 || size > ECAT_SDO_MAX)
            size = 0;
        if (!Ecat.sdo.write) {
            uint32_t value = 0;
            memcpy(&value, req.data, size < 4 ? size : 4);
            Ecat.sdo.value = value;
            memcpy(Ecat.sdo.data, req.data, sizeof(Ecat.sdo.data));
        }
        Ecat.sdo.result_size = size;
        Ecat.sdo.abort_code = req.abort_code;
        Ecat.sdo.status = req.ret ? SDO_ST_ABORT : SDO_ST_OK;
        atomic_store_explicit(&Ecat.sdo_state, SDO_DONE
                              , memory_order_release);
        return;
    }
    if (++check_cycles < STATE_CHECK_NS / cycle_ns || atomic_load(&Ecat.error)
        || atomic_load(&Ecat.stopping))
        return;
    check_cycles = 0;
    char err[96];
    err[0] = '\0';
    if (Ecat.bus->check_state(err, sizeof(err)))
        ecat_set_error(EE_SLAVE_STATE, 0, 0, err);
}

static void *
ecat_rt_thread(void *arg)
{
    struct ecat_pdo_out out[ECAT_MAX_SLAVES];
    struct ecat_pdo_in in[ECAT_MAX_SLAVES];
    memset(out, 0, sizeof(out));
    memset(in, 0, sizeof(in));
    int nslaves = atomic_load(&Ecat.slave_count);
    int64_t cycle_ns = Ecat.cfg.cycle_ns, toff = 0, dc_integral = 0;
    uint32_t past_ticks = PAST_LIMIT_US * (CONFIG_CLOCK_FREQ / 1000000);
    uint32_t enable_timeout = ENABLE_TIMEOUT_NS / cycle_ns;
    int wkc_bad = 0, have_inputs = 0;
    uint32_t cycle = 0;

    struct timespec wake;
    clock_gettime(CLOCK_MONOTONIC, &wake);
    // Start on a whole millisecond
    wake.tv_nsec = (wake.tv_nsec / 1000000 + 1) * 1000000;
    ts_add_ns(&wake, 0);

    while (atomic_load(&Ecat.rt_running)) {
        ts_add_ns(&wake, cycle_ns + toff);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, NULL)
               == EINTR)
            ;
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t lat = ts_diff_ns(&now, &wake);
        if (lat < 0)
            lat = 0;
        atomic_store(&Ecat.last_latency_ns, lat);
        if (cycle > 100 && lat > atomic_load(&Ecat.max_latency_ns))
            atomic_store(&Ecat.max_latency_ns, lat);
        cycle++;
        atomic_store(&Ecat.cycles, cycle);

        uint32_t clock = linux_timespec_to_clock(&wake);
        int is_op = atomic_load(&Ecat.bus_state) == BS_OP;
        int in_shutdown = (atomic_load(&Ecat.mcu_shutdown)
                           || atomic_load(&Ecat.error)
                           || atomic_load(&Ecat.stopping));
        check_host_timeout(&now);

        // Compute outputs for every axis
        int i, naxes = atomic_load(&Ecat.axis_count), all_off = 1;
        for (i=0; i<naxes; i++) {
            struct ecat_axis *a = Ecat.axes[i];
            int s = a->slave;
            if (s >= nslaves)
                continue;
            int64_t prev_pos = a->step_pos;
            if (!in_shutdown)
                axis_advance(a, clock, past_ticks);
            if (!have_inputs) {
                out[s].controlword = CW_DISABLE_VOLTAGE;
                out[s].target_position = 0;
                continue;
            }
            uint16_t sw = in[s].statusword;
            int state = cia402_state(sw);
            int want = atomic_load(&a->enable_req) && is_op && !in_shutdown;
            int32_t actual = in[s].position_actual;
            if (a->enabled_rt) {
                if (state != CIA402_OPERATION_ENABLED) {
                    // Drive dropped out of Operation enabled by itself
                    if (!in_shutdown)
                        ecat_set_error(EE_SERVO_FAULT, s, in[s].error_code
                                       , NULL);
                    a->enabled_rt = 0;
                    a->disable_cycles = 0;
                } else if (!want) {
                    a->enabled_rt = 0;
                    a->disable_cycles = 0;
                } else {
                    // Normal cyclic synchronous position operation
                    out[s].controlword = CW_ENABLE_OPERATION;
                    out[s].target_position = (int32_t)(a->offset
                                                       + axis_counts(a));
                }
            }
            if (!a->enabled_rt) {
                out[s].target_position = actual;
                if (a->step_pos != prev_pos)
                    ecat_set_error(EE_MOVE_DISABLED, s, 0, NULL);
                if (want) {
                    a->disable_cycles = 0;
                    if (state == CIA402_OPERATION_ENABLED) {
                        // Just enabled - start from the actual position
                        a->offset = (int64_t)actual - axis_counts(a);
                        a->enabled_rt = 1;
                        a->enable_cycles = 0;
                        out[s].controlword = CW_ENABLE_OPERATION;
                    } else {
                        if (++a->enable_cycles > enable_timeout)
                            ecat_set_error(EE_ENABLE_TIMEOUT, s
                                           , in[s].error_code, NULL);
                        out[s].controlword = cia402_next_controlword(
                            sw, 1, a->enable_cycles);
                    }
                } else {
                    // Verified stop sequence: "disable operation" (0x07,
                    // drive brakes and engages the holding brake) for
                    // DISABLE_HOLD_CYCLES, then "disable voltage" (0x00)
                    a->enable_cycles = 0;
                    int powered = (state == CIA402_OPERATION_ENABLED
                                   || state == CIA402_SWITCHED_ON
                                   || state == CIA402_QUICK_STOP_ACTIVE);
                    if (a->disable_cycles < DISABLE_HOLD_CYCLES) {
                        a->disable_cycles++;
                        out[s].controlword = (powered ? CW_SWITCH_ON
                                              : CW_DISABLE_VOLTAGE);
                    } else {
                        out[s].controlword = CW_DISABLE_VOLTAGE;
                    }
                    if (powered)
                        all_off = 0;
                }
            }
            if (a->enabled_rt)
                all_off = 0;
            atomic_store(&a->target_position, out[s].target_position);
        }
        atomic_store(&Ecat.drives_off, all_off && have_inputs);

        // Exchange process data
        struct timespec t_send, t_done;
        clock_gettime(CLOCK_MONOTONIC, &t_send);
        int ret = Ecat.bus->exchange(out, in, nslaves);
        clock_gettime(CLOCK_MONOTONIC, &t_done);
        if (cycle > 100)
            update_frame_timing(ts_diff_ns(&t_send, &wake)
                                , ts_diff_ns(&t_done, &t_send), cycle_ns);
        if (ret) {
            atomic_fetch_add(&Ecat.wkc_errors, 1);
            if (++wkc_bad >= WKC_ERROR_LIMIT && is_op)
                ecat_set_error(EE_BUS_LOST, 0, wkc_bad, NULL);
        } else {
            wkc_bad = 0;
            have_inputs = 1;
        }

        // Publish feedback and check for drive faults
        for (i=0; i<naxes; i++) {
            struct ecat_axis *a = Ecat.axes[i];
            int s = a->slave;
            if (s >= nslaves)
                continue;
            atomic_store(&a->pos_pub, (int32_t)a->step_pos);
            atomic_store(&a->statusword, in[s].statusword);
            atomic_store(&a->error_code, in[s].error_code);
            atomic_store(&a->position_actual, in[s].position_actual);
            atomic_store(&a->following_error, in[s].following_error);
            atomic_store(&a->torque, in[s].torque_actual);
            atomic_store(&a->digital_inputs, in[s].digital_inputs);
            atomic_store(&a->is_enabled, a->enabled_rt);
            if (a->enabled_rt) {
                int32_t fe = in[s].following_error;
                uint32_t afe = fe < 0 ? -(uint32_t)fe : (uint32_t)fe;
                if (afe > atomic_load(&a->ferr_peak))
                    atomic_store(&a->ferr_peak, afe);
                int tq = in[s].torque_actual;
                uint32_t atq = tq < 0 ? -tq : tq;
                if (atq > atomic_load(&a->torque_peak))
                    atomic_store(&a->torque_peak, atq);
            }
            axis_update_stats(a, &in[s]);
            int state = cia402_state(in[s].statusword);
            if (a->enabled_rt && !in_shutdown
                && (state == CIA402_FAULT
                    || state == CIA402_FAULT_REACTION_ACTIVE))
                ecat_set_error(EE_SERVO_FAULT, s, in[s].error_code, NULL);
        }

        // Keep the Linux cycle aligned with the drives' DC clock
        int64_t dct = Ecat.bus->dc_time();
        if (dct && !ret) {
            int64_t phase;
            toff = ecat_dc_sync(dct, cycle_ns, ECAT_DC_SYNC_OFFSET_NS
                                , &dc_integral, &phase);
            atomic_store(&Ecat.dc_error_ns, (int)phase);
        }

        rt_service_mailbox(cycle_ns);
    }
    return NULL;
}

/****************************************************************
 * Management thread (bus bringup and supervision)
 ****************************************************************/

static int
start_rt_thread(void)
{
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    if (Ecat.priority > 0) {
        struct sched_param sp = { .sched_priority = Ecat.priority };
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        pthread_attr_setschedparam(&attr, &sp);
    }
    if (Ecat.cpu >= 0) {
        cpu_set_t cs;
        CPU_ZERO(&cs);
        CPU_SET(Ecat.cpu, &cs);
        pthread_attr_setaffinity_np(&attr, sizeof(cs), &cs);
    }
    atomic_store(&Ecat.rt_running, 1);
    int ret = pthread_create(&Ecat.rt_thread, &attr, ecat_rt_thread, NULL);
    if (ret && Ecat.priority > 0) {
        // Not permitted (not root?) - fall back to normal scheduling
        pthread_attr_setinheritsched(&attr, PTHREAD_INHERIT_SCHED);
        ret = pthread_create(&Ecat.rt_thread, &attr, ecat_rt_thread, NULL);
    } else if (!ret && Ecat.priority > 0) {
        atomic_store(&Ecat.rt_is_realtime, 1);
    }
    pthread_attr_destroy(&attr);
    if (ret)
        atomic_store(&Ecat.rt_running, 0);
    pthread_setname_np(Ecat.rt_thread, "ecat-rt");
    return ret;
}

static void *
ecat_mgmt_thread(void *arg)
{
    char err[96];
    err[0] = '\0';
    int n = Ecat.bus->init(&Ecat.cfg, err, sizeof(err));
    if (n <= 0) {
        ecat_set_error(EE_BUS_INIT, 0, 0, err);
        return NULL;
    }
    atomic_store(&Ecat.slave_count, n);
    atomic_store(&Ecat.bus_inited, 1);
    atomic_store(&Ecat.bus_state, BS_SAFEOP);
    if (start_rt_thread()) {
        ecat_set_error(EE_RT_SETUP, 0, 0, "pthread_create failed");
        return NULL;
    }
    // Let the DC loop settle before requesting OP
    struct timespec ts = { .tv_sec = 0, .tv_nsec = 500000000 };
    nanosleep(&ts, NULL);
    if (Ecat.bus->go_op(err, sizeof(err))) {
        ecat_set_error(EE_BUS_OP, 0, 0, err);
        return NULL;
    }
    // Check that every configured axis has a drive
    int i, naxes = atomic_load(&Ecat.axis_count);
    for (i=0; i<naxes; i++) {
        if (Ecat.axes[i]->slave >= n) {
            ecat_set_error(EE_NO_SLAVE, Ecat.axes[i]->slave, n, NULL);
            return NULL;
        }
    }
    atomic_store(&Ecat.bus_state, BS_OP);
    // From here on the realtime thread also serves SDO / register
    // requests and checks the slave states (see rt_service_mailbox()):
    // only that thread touches the network card.  SDO access stays
    // available after an error (to read drive diagnostics) as long as the
    // bus was brought up.
    atomic_store(&Ecat.sdo_ready, 1);
    return NULL;
}

/****************************************************************
 * Bus composed of real drives (SOEM) followed by simulated drives
 ****************************************************************/

// Slaves 0..real_count-1 are the drives found on the network, slaves
// real_count.. are simulated.  This allows testing a full machine with
// a single real servo (option "sim_slaves" of [ethercat]).

static int
hybrid_init(const struct ecat_bus_config *cfg, char *errbuf, int errlen)
{
    int n = 0;
    if (Ecat.real) {
        n = Ecat.real->init(cfg, errbuf, errlen);
        if (n <= 0)
            return n;
    }
    if (n + Ecat.sim_count > ECAT_MAX_SLAVES) {
        snprintf(errbuf, errlen, "too many slaves (%d real + %d simulated)"
                 , n, Ecat.sim_count);
        if (Ecat.real)
            Ecat.real->close();
        return -1;
    }
    Ecat.real_count = n;
    if (Ecat.sim_count)
        ecat_bus_sim.init(cfg, errbuf, errlen);
    return n + Ecat.sim_count;
}

static int
hybrid_go_op(char *errbuf, int errlen)
{
    return Ecat.real ? Ecat.real->go_op(errbuf, errlen) : 0;
}

static int
hybrid_exchange(const struct ecat_pdo_out *out, struct ecat_pdo_in *in
                , int count)
{
    int n = Ecat.real_count, ret = 0;
    if (Ecat.real)
        ret = Ecat.real->exchange(out, in, n);
    if (count > n)
        ecat_bus_sim.exchange(out + n, in + n, count - n);
    return ret;
}

static int64_t
hybrid_dc_time(void)
{
    return Ecat.real ? Ecat.real->dc_time() : 0;
}

static int
hybrid_check_state(char *errbuf, int errlen)
{
    return Ecat.real ? Ecat.real->check_state(errbuf, errlen) : 0;
}

static int
hybrid_mbx_cycle(struct ecat_mbx_req *req)
{
    int n = Ecat.real_count;
    if (req->slave < n)
        return Ecat.real->mbx_cycle(req);
    req->slave -= n;
    int ret = ecat_bus_sim.mbx_cycle(req);
    req->slave += n;
    return ret;
}

static void
hybrid_close(void)
{
    if (Ecat.real)
        Ecat.real->close();
}

static const struct ecat_bus_ops hybrid_bus = {
    .name = "hybrid",
    .init = hybrid_init, .go_op = hybrid_go_op, .exchange = hybrid_exchange,
    .dc_time = hybrid_dc_time, .check_state = hybrid_check_state,
    .mbx_cycle = hybrid_mbx_cycle, .close = hybrid_close,
};


/****************************************************************
 * Command thread interface
 ****************************************************************/

int
ecat_master_is_configured(void)
{
    return Ecat.configured;
}

// Disable all drives and take the bus to INIT before the process exits
// or restarts (FIRMWARE_RESTART).  Stopping the frames while a drive is
// enabled would latch a drive error (Omron error 83).
void
ecat_prepare_exit(void)
{
    if (!Ecat.configured)
        return;
    atomic_store(&Ecat.stopping, 1);
    struct timespec ts = { .tv_sec = 0, .tv_nsec = 5000000 };
    int i;
    if (atomic_load(&Ecat.rt_running)) {
        for (i=0; i<STOP_TIMEOUT_MS/5 && !atomic_load(&Ecat.drives_off); i++)
            nanosleep(&ts, NULL);
        // A few more cycles of "disable voltage"
        ts.tv_nsec = 20000000;
        nanosleep(&ts, NULL);
    }
    if (atomic_load(&Ecat.mgmt_started))
        pthread_join(Ecat.mgmt_thread, NULL);
    if (atomic_load(&Ecat.rt_running)) {
        atomic_store(&Ecat.rt_running, 0);
        pthread_join(Ecat.rt_thread, NULL);
    }
    if (atomic_load(&Ecat.bus_inited)) {
        atomic_store(&Ecat.bus_inited, 0);
        Ecat.bus->close();
    }
}

int
ecat_register_axis(struct ecat_axis *a)
{
    int n = atomic_load(&Ecat.axis_count);
    if (n >= ECAT_MAX_SLAVES)
        return -1;
    Ecat.axes[n] = a;
    atomic_store(&Ecat.axis_count, n + 1);
    return 0;
}

static void
ecat_sigterm(int sig)
{
    atomic_store(&Ecat.exit_requested, 1);
}

static uint_fast8_t
ecat_poll_event(struct timer *t)
{
    if (atomic_load(&Ecat.exit_requested)) {
        ecat_prepare_exit();
        _exit(0);
    }
    if (atomic_load(&Ecat.error) && !atomic_load(&Ecat.error_reported))
        sched_wake_task(&ecat_wake);
    t->waketime += timer_from_us(10000);
    return SF_RESCHEDULE;
}

static int
start_thread_nosig(pthread_t *th, void *(*func)(void *), const char *name)
{
    // New threads must not receive the SIGALRM used by the command thread
    sigset_t all, old;
    sigfillset(&all);
    pthread_sigmask(SIG_BLOCK, &all, &old);
    int ret = pthread_create(th, NULL, func, NULL);
    pthread_sigmask(SIG_SETMASK, &old, NULL);
    if (!ret)
        pthread_setname_np(*th, name);
    return ret;
}

void
command_config_ecat_master(uint32_t *args)
{
    if (Ecat.configured)
        shutdown("ecat master already configured");
    uint8_t len = args[0];
    char *name = command_decode_ptr(args[1]);
    if (len >= sizeof(Ecat.ifname))
        shutdown("ecat interface name too long");
    memcpy(Ecat.ifname, name, len);
    Ecat.ifname[len] = '\0';
    Ecat.cfg.ifname = Ecat.ifname;
    Ecat.cfg.cycle_ns = args[2] * 1000;
    if (Ecat.cfg.cycle_ns < 125000)
        shutdown("ecat cycle time too small");
    Ecat.cpu = (int8_t)args[3];
    Ecat.priority = args[4];
    Ecat.cfg.use_dc = args[5];
    Ecat.cfg.sync0_shift_ns = (int32_t)args[6] * 1000;
    Ecat.host_timeout_ns = (int64_t)args[7] * 1000000;
    Ecat.sim_count = args[8];
    if (strcmp(Ecat.ifname, "sim") == 0) {
        Ecat.real = NULL;
        if (!Ecat.sim_count)
            Ecat.sim_count = ECAT_MAX_SLAVES;
    } else {
#if CONFIG_ETHERCAT_SOEM
        Ecat.real = &ecat_bus_soem;
#else
        shutdown("klipper_mcu built without SOEM - only interface=sim");
#endif
    }
    if (Ecat.sim_count > ECAT_MAX_SLAVES)
        shutdown("ecat: too many simulated slaves");
    Ecat.bus = &hybrid_bus;
    Ecat.configured = 1;
    // Stop the drives cleanly on "systemctl stop" (SIGTERM)
    struct sigaction act = { .sa_handler = ecat_sigterm };
    sigaction(SIGTERM, &act, NULL);
    Ecat.poll_timer.func = ecat_poll_event;
    Ecat.poll_timer.waketime = timer_read_time() + timer_from_us(10000);
    sched_add_timer(&Ecat.poll_timer);
}
DECL_COMMAND(command_config_ecat_master,
             "config_ecat_master interface=%*s cycle_us=%u cpu=%c"
             " priority=%c use_dc=%c sync0_shift_us=%i host_timeout_ms=%u"
             " sim_slaves=%c");

// Bus bringup is started at the end of configuration so that all axes
// are known.
void
command_ecat_master_start(uint32_t *args)
{
    if (!Ecat.configured)
        shutdown("ecat master not configured");
    if (atomic_load(&Ecat.bus_state) != BS_IDLE)
        return;
    atomic_store(&Ecat.bus_state, BS_STARTING);
    if (start_thread_nosig(&Ecat.mgmt_thread, ecat_mgmt_thread, "ecat-mgmt"))
        shutdown("ecat: unable to start thread");
    atomic_store(&Ecat.mgmt_started, 1);
}
DECL_COMMAND(command_ecat_master_start, "ecat_master_start");

void
command_ecat_master_query(uint32_t *args)
{
    // The host polls this regularly - use it as a heartbeat
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    atomic_store(&Ecat.last_host_ns, ts_to_ns(&ts));
    sendf("ecat_master_status state=%c slaves=%c realtime=%c cycles=%u"
          " max_latency_us=%u last_latency_us=%u wkc_errors=%u dc_error_ns=%i"
          , atomic_load(&Ecat.bus_state), atomic_load(&Ecat.slave_count)
          , atomic_load(&Ecat.rt_is_realtime), atomic_load(&Ecat.cycles)
          , atomic_load(&Ecat.max_latency_ns) / 1000
          , atomic_load(&Ecat.last_latency_ns) / 1000
          , atomic_load(&Ecat.wkc_errors), atomic_load(&Ecat.dc_error_ns));
}
DECL_COMMAND_FLAGS(command_ecat_master_query, HF_IN_SHUTDOWN,
                   "ecat_master_query");

void
command_ecat_master_timing_query(uint32_t *args)
{
    sendf("ecat_master_timing over_half=%u over_3q=%u late=%u late_run_max=%u"
          " max_send_us=%u max_exchange_us=%u deadline_us=%u"
          , atomic_load(&Ecat.over_half), atomic_load(&Ecat.over_3q)
          , atomic_load(&Ecat.late_frames), atomic_load(&Ecat.late_run_max)
          , atomic_load(&Ecat.max_send_ns) / 1000
          , atomic_load(&Ecat.max_exchange_ns) / 1000
          , (Ecat.cfg.cycle_ns - ECAT_DC_SYNC_OFFSET_NS) / 1000);
}
DECL_COMMAND_FLAGS(command_ecat_master_timing_query, HF_IN_SHUTDOWN,
                   "ecat_master_timing_query");

void
command_ecat_master_reset_stats(uint32_t *args)
{
    atomic_store(&Ecat.max_latency_ns, 0);
    atomic_store(&Ecat.wkc_errors, 0);
    atomic_store(&Ecat.over_half, 0);
    atomic_store(&Ecat.over_3q, 0);
    atomic_store(&Ecat.late_frames, 0);
    atomic_store(&Ecat.late_run, 0);
    atomic_store(&Ecat.late_run_max, 0);
    atomic_store(&Ecat.max_send_ns, 0);
    atomic_store(&Ecat.max_exchange_ns, 0);
}
DECL_COMMAND_FLAGS(command_ecat_master_reset_stats, HF_IN_SHUTDOWN,
                   "ecat_master_reset_stats");

static void
sdo_send_result(uint8_t seq, int32_t status, uint32_t value, uint8_t size
                , uint32_t abort_code, const uint8_t *data)
{
    sendf("ecat_sdo_result seq=%c status=%i value=%u size=%c abort=%u"
          " data=%*s", seq, status, value, size, abort_code
          , data ? size : 0, data);
}

// Queue a mailbox (SDO) or register request for the mgmt thread
static void
sdo_start(uint8_t seq, uint8_t type, uint8_t slave, uint8_t write
          , uint16_t index, uint8_t sub, uint8_t size, uint32_t value
          , uint32_t timeout_ms)
{
    int state = atomic_load(&Ecat.sdo_state);
    if (state == SDO_DONE)
        // Previous result not collected - drop it
        atomic_store(&Ecat.sdo_state, state = SDO_IDLE);
    int bs = atomic_load(&Ecat.bus_state);
    int32_t status = SDO_ST_PENDING;
    if (state != SDO_IDLE)
        status = SDO_ST_BUSY;
    else if (!Ecat.configured || (bs != BS_OP && bs != BS_ERROR)
             || !atomic_load(&Ecat.sdo_ready)
             || slave >= atomic_load(&Ecat.slave_count))
        status = SDO_ST_NOBUS;
    else if (size < 1 || size > ECAT_SDO_MAX || (write && size > 4))
        status = SDO_ST_ABORT;
    if (status != SDO_ST_PENDING) {
        sdo_send_result(seq, status, 0, 0, 0, NULL);
        return;
    }
    Ecat.sdo.seq = seq;
    Ecat.sdo.type = type;
    Ecat.sdo.slave = slave;
    Ecat.sdo.write = write;
    Ecat.sdo.index = index;
    Ecat.sdo.sub = sub;
    Ecat.sdo.size = size;
    Ecat.sdo.value = value;
    Ecat.sdo.timeout_us = timeout_ms * 1000;
    Ecat.sdo.status = SDO_ST_PENDING;
    atomic_store_explicit(&Ecat.sdo_state, SDO_PENDING, memory_order_release);
    sdo_send_result(seq, SDO_ST_PENDING, 0, 0, 0, NULL);
}

// Start a (non realtime) SDO transfer.  The result is polled with
// ecat_sdo_query.  Only one transfer may be in progress.  Writes carry
// up to 4 bytes in 'value'; reads return up to ECAT_SDO_MAX bytes ('size'
// is the buffer size).
void
command_ecat_sdo_request(uint32_t *args)
{
    sdo_start(args[0], MBX_SDO, args[1], args[2], args[3], args[4], args[5]
              , args[6], args[7]);
}
DECL_COMMAND_FLAGS(command_ecat_sdo_request, HF_IN_SHUTDOWN,
                   "ecat_sdo_request seq=%c slave=%c write=%c index=%hu"
                   " sub=%c size=%c value=%u timeout_ms=%u");

// Read ESC registers of a slave (eg, error counters 0300h-0313h)
void
command_ecat_reg_request(uint32_t *args)
{
    sdo_start(args[0], MBX_REG, args[1], 0, args[2], 0, args[3], 0, 0);
}
DECL_COMMAND_FLAGS(command_ecat_reg_request, HF_IN_SHUTDOWN,
                   "ecat_reg_request seq=%c slave=%c addr=%hu size=%c");

void
command_ecat_sdo_query(uint32_t *args)
{
    uint8_t seq = args[0];
    int state = atomic_load_explicit(&Ecat.sdo_state, memory_order_acquire);
    if (state == SDO_PENDING && Ecat.sdo.seq == seq) {
        sdo_send_result(seq, SDO_ST_PENDING, 0, 0, 0, NULL);
        return;
    }
    if (state != SDO_DONE || Ecat.sdo.seq != seq) {
        sdo_send_result(seq, SDO_ST_BUSY, 0, 0, 0, NULL);
        return;
    }
    sdo_send_result(seq, Ecat.sdo.status, Ecat.sdo.value
                    , Ecat.sdo.result_size, Ecat.sdo.abort_code
                    , Ecat.sdo.write ? NULL : Ecat.sdo.data);
    atomic_store(&Ecat.sdo_state, SDO_IDLE);
}
DECL_COMMAND_FLAGS(command_ecat_sdo_query, HF_IN_SHUTDOWN,
                   "ecat_sdo_query seq=%c");

void
command_ecat_sim_fault(uint32_t *args)
{
    int s = (int)args[0] - Ecat.real_count;
    if (!Ecat.sim_count || s < 0)
        shutdown("ecat_sim_fault: slave is not simulated");
    ecat_sim_inject_fault(s, args[1]);
}
DECL_COMMAND(command_ecat_sim_fault, "ecat_sim_fault slave=%c error_code=%hu");

void
command_ecat_sim_inputs(uint32_t *args)
{
    int s = (int)args[0] - Ecat.real_count;
    if (!Ecat.sim_count || s < 0)
        shutdown("ecat_sim_inputs: slave is not simulated");
    ecat_sim_set_inputs(s, args[1]);
}
DECL_COMMAND(command_ecat_sim_inputs, "ecat_sim_inputs slave=%c inputs=%u");

// Report errors from the realtime/mgmt threads as a Klipper shutdown
void
ecat_task(void)
{
    if (!sched_check_wake(&ecat_wake) || sched_is_shutdown())
        return;
    int err = atomic_load(&Ecat.error);
    if (!err || atomic_load(&Ecat.error_reported))
        return;
    atomic_store(&Ecat.error_reported, 1);
    fprintf(stderr, "ecat error %d slave %d value 0x%x: %s\n", err
            , Ecat.error_slave, Ecat.error_value, Ecat.error_msg);
    // Keep the message within MESSAGE_MAX (full text is printed to stderr)
    uint8_t len = strlen(Ecat.error_msg);
    if (len > 40)
        len = 40;
    sendf("ecat_error code=%c slave=%c value=%u msg=%*s"
          , err, Ecat.error_slave, Ecat.error_value, len, Ecat.error_msg);
    switch (err) {
    case EE_BUS_INIT: shutdown("ecat: EtherCAT bus init failed");
    case EE_BUS_OP: shutdown("ecat: EtherCAT bus did not reach OP");
    case EE_BUS_LOST: shutdown("ecat: EtherCAT frames lost");
    case EE_SLAVE_STATE: shutdown("ecat: EtherCAT slave left OP");
    case EE_NO_SLAVE: shutdown("ecat: configured servo not found on bus");
    case EE_SERVO_FAULT: shutdown("ecat: servo fault");
    case EE_ENABLE_TIMEOUT: shutdown("ecat: servo enable timeout");
    case EE_MOVE_DISABLED: shutdown("ecat: move while servo disabled");
    case EE_TOO_FAR_PAST: shutdown("ecat: stepper too far in past");
    case EE_HOST_TIMEOUT: shutdown("ecat: lost contact with klippy");
    default: shutdown("ecat: internal error");
    }
}
DECL_TASK(ecat_task);

void
ecat_shutdown(void)
{
    // The rt thread performs a quick stop of all enabled drives
    atomic_store(&Ecat.mcu_shutdown, 1);
    if (Ecat.configured) {
        // Timers were cleared - keep polling for SIGTERM
        Ecat.poll_timer.waketime = timer_read_time() + timer_from_us(10000);
        sched_add_timer(&Ecat.poll_timer);
    }
}
DECL_SHUTDOWN(ecat_shutdown);
