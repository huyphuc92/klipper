// Klipper stepper commands for EtherCAT servo drives ("virtual steps")
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// The host sends the normal queue_step / set_next_step_dir /
// reset_step_clock commands.  Instead of generating step pulses they are
// pushed to a lock free ring that the realtime EtherCAT thread
// (ecat_master.c) consumes every cycle, turning the step count reached at
// that time into an absolute target position for the drive.  This file
// replaces src/stepper.c in klipper_mcu builds with CONFIG_WANT_ETHERCAT.

#include <math.h> // sqrt
#include <stdlib.h> // calloc
#include <string.h> // memcpy
#include "basecmd.h" // oid_alloc
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "sched.h" // struct timer
#include "trsync.h" // trsync_add_signal
#include "ecat.h" // struct ecat_axis

struct ecat_stepper {
    struct ecat_axis *axis;
    struct timer enable_timer;
    uint8_t pending_enable, has_pending;
};

void
command_config_ecat_stepper(uint32_t *args)
{
    struct ecat_stepper *es = oid_alloc(args[0], command_config_ecat_stepper
                                        , sizeof(*es));
    if (!ecat_master_is_configured())
        shutdown("config_ecat_master must be sent before config_ecat_stepper");
    if (!args[2] || !args[3])
        shutdown("Invalid ecat counts ratio");
    struct ecat_axis *a = calloc(1, sizeof(*a));
    if (!a)
        shutdown("ecat: out of memory");
    a->oid = args[0];
    a->slave = args[1];
    a->num = args[2];
    a->den = args[3];
    es->axis = a;
    if (ecat_register_axis(a))
        shutdown("ecat: too many servo axes");
}
DECL_COMMAND(command_config_ecat_stepper,
             "config_ecat_stepper oid=%c slave=%c counts_num=%u counts_den=%u");

static struct ecat_stepper *
ecat_stepper_oid_lookup(uint8_t oid)
{
    return oid_lookup(oid, command_config_ecat_stepper);
}

static void
ring_push(struct ecat_axis *a, uint32_t interval, uint16_t count, int16_t add
          , uint8_t type)
{
    uint32_t head = atomic_load_explicit(&a->ring_head, memory_order_relaxed);
    uint32_t tail = atomic_load_explicit(&a->ring_tail, memory_order_acquire);
    if (head - tail >= ECAT_RING_SIZE)
        shutdown("ecat: step queue overflow");
    struct ecat_move *m = &a->ring[head & (ECAT_RING_SIZE-1)];
    m->interval = interval;
    m->count = count;
    m->add = add;
    m->type = type;
    m->dir = a->next_dir;
    atomic_store_explicit(&a->ring_head, head + 1, memory_order_release);
}

// Schedule a set of steps with a given timing
void
command_queue_step(uint32_t *args)
{
    struct ecat_axis *a = ecat_stepper_oid_lookup(args[0])->axis;
    if (!args[2])
        shutdown("Invalid count parameter");
    if (a->need_reset)
        return;
    // klippy refuses to move servos while the bus is offline (drive not
    // connected / not powered) - getting here means it was bypassed
    if (!ecat_master_is_op())
        shutdown("ecat: move on EtherCAT servo that is not connected");
    ring_push(a, args[1], args[2], args[3], EM_MOVE);
}
DECL_COMMAND(command_queue_step,
             "queue_step oid=%c interval=%u count=%hu add=%hi");

// Set the direction of the next queued step
void
command_set_next_step_dir(uint32_t *args)
{
    struct ecat_axis *a = ecat_stepper_oid_lookup(args[0])->axis;
    a->next_dir = !!args[1];
}
DECL_COMMAND(command_set_next_step_dir, "set_next_step_dir oid=%c dir=%c");

// Set an absolute time that the next step will be relative to
void
command_reset_step_clock(uint32_t *args)
{
    struct ecat_axis *a = ecat_stepper_oid_lookup(args[0])->axis;
    a->need_reset = 0;
    ring_push(a, args[1], 0, 0, EM_RESET);
}
DECL_COMMAND(command_reset_step_clock, "reset_step_clock oid=%c clock=%u");

// Report the current stepper position
void
command_stepper_get_position(uint32_t *args)
{
    uint8_t oid = args[0];
    struct ecat_axis *a = ecat_stepper_oid_lookup(oid)->axis;
    sendf("stepper_position oid=%c pos=%i", oid, atomic_load(&a->pos_pub));
}
DECL_COMMAND(command_stepper_get_position, "stepper_get_position oid=%c");

// Discard all queued moves (homing trigger or shutdown)
static void
ecat_stepper_stop(struct trsync_signal *tss, uint8_t reason)
{
    struct ecat_axis *a = container_of(tss, struct ecat_axis, stop_signal);
    a->need_reset = 1;
    atomic_store(&a->stop_head, atomic_load(&a->ring_head));
    atomic_fetch_add_explicit(&a->stop_seq, 1, memory_order_release);
}

// Set the stepper to stop on a "trigger event" (used in homing)
void
command_stepper_stop_on_trigger(uint32_t *args)
{
    struct ecat_axis *a = ecat_stepper_oid_lookup(args[0])->axis;
    struct trsync *ts = trsync_oid_lookup(args[1]);
    trsync_add_signal(ts, &a->stop_signal, ecat_stepper_stop);
}
DECL_COMMAND(command_stepper_stop_on_trigger,
             "stepper_stop_on_trigger oid=%c trsync_oid=%c");

static uint_fast8_t
ecat_enable_event(struct timer *t)
{
    struct ecat_stepper *es = container_of(t, struct ecat_stepper
                                           , enable_timer);
    atomic_store(&es->axis->enable_req, es->pending_enable);
    es->has_pending = 0;
    return SF_DONE;
}

// Enable or disable the drive (CiA 402 Operation enabled) at 'clock'
void
command_ecat_servo_set_enable(uint32_t *args)
{
    struct ecat_stepper *es = ecat_stepper_oid_lookup(args[0]);
    irq_disable();
    if (es->has_pending) {
        sched_del_timer(&es->enable_timer);
        atomic_store(&es->axis->enable_req, es->pending_enable);
    }
    es->pending_enable = !!args[2];
    es->has_pending = 1;
    es->enable_timer.func = ecat_enable_event;
    es->enable_timer.waketime = args[1];
    sched_add_timer(&es->enable_timer);
    irq_enable();
}
DECL_COMMAND(command_ecat_servo_set_enable,
             "ecat_servo_set_enable oid=%c clock=%u enable=%c");

void
command_ecat_servo_query(uint32_t *args)
{
    uint8_t oid = args[0];
    struct ecat_axis *a = ecat_stepper_oid_lookup(oid)->axis;
    sendf("ecat_servo_status oid=%c enabled=%c statusword=%hu error_code=%hu"
          " position=%i following_error=%i target=%i inputs=%u steps=%i"
          " torque=%hi ferr_peak=%u torque_peak=%hu"
          , oid, atomic_load(&a->is_enabled), atomic_load(&a->statusword)
          , atomic_load(&a->error_code), atomic_load(&a->position_actual)
          , atomic_load(&a->following_error)
          , atomic_load(&a->target_position)
          , atomic_load(&a->digital_inputs), atomic_load(&a->pos_pub)
          , (int16_t)atomic_load(&a->torque)
          , atomic_exchange(&a->ferr_peak, 0)
          , (uint16_t)atomic_exchange(&a->torque_peak, 0));
}
DECL_COMMAND_FLAGS(command_ecat_servo_query, HF_IN_SHUTDOWN,
                   "ecat_servo_query oid=%c");

// Report following error / torque statistics accumulated by the realtime
// thread since the previous call (while the servo was enabled) and start
// a new window.  Units: encoder counts and 0.1% of rated torque.
void
command_ecat_servo_stats(uint32_t *args)
{
    uint8_t oid = args[0];
    struct ecat_axis *a = ecat_stepper_oid_lookup(oid)->axis;
    struct ecat_axis_stats st;
    uint32_t seq1, seq2;
    int tries = 0;
    do {
        seq1 = atomic_load_explicit(&a->stats_seq, memory_order_acquire);
        memcpy(&st, &a->stats, sizeof(st));
        atomic_thread_fence(memory_order_acquire);
        seq2 = atomic_load_explicit(&a->stats_seq, memory_order_relaxed);
    } while ((seq1 != seq2 || (seq1 & 1)) && ++tries < 1000);
    atomic_fetch_add_explicit(&a->stats_reset, 1, memory_order_release);
    int32_t ferr_mean = 0, torque_mean = 0;
    uint32_t ferr_rms = 0, torque_rms = 0;
    if (st.count) {
        ferr_mean = st.ferr_sum / (int64_t)st.count;
        torque_mean = st.torque_sum / (int64_t)st.count;
        double fr = sqrt((double)st.ferr_sq / st.count);
        ferr_rms = fr > 4e9 ? 4000000000u : (uint32_t)fr;
        torque_rms = sqrt((double)st.torque_sq / st.count);
    }
    sendf("ecat_servo_stats_result oid=%c count=%u ferr_mean=%i ferr_rms=%u"
          " ferr_min=%i ferr_max=%i torque_mean=%i torque_rms=%u"
          " torque_min=%hi torque_max=%hi"
          , oid, st.count, ferr_mean, ferr_rms, st.ferr_min, st.ferr_max
          , torque_mean, torque_rms, st.torque_min, st.torque_max);
}
DECL_COMMAND_FLAGS(command_ecat_servo_stats, HF_IN_SHUTDOWN,
                   "ecat_servo_stats oid=%c");

void
ecat_stepper_shutdown(void)
{
    uint8_t i;
    struct ecat_stepper *es;
    foreach_oid(i, es, command_config_ecat_stepper) {
        es->has_pending = 0;
        atomic_store(&es->axis->enable_req, 0);
        ecat_stepper_stop(&es->axis->stop_signal, 0);
    }
}
DECL_SHUTDOWN(ecat_stepper_shutdown);
