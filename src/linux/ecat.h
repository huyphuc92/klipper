#ifndef __LINUX_ECAT_H
#define __LINUX_ECAT_H
// Shared definitions for the EtherCAT "virtual MCU" (klipper_mcu + SOEM)
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdatomic.h> // atomic_uint
#include <stdint.h> // uint32_t
#include <time.h> // struct timespec
#include "trsync.h" // struct trsync_signal

// Entries passed from the command thread to the realtime thread
enum { EM_MOVE, EM_RESET };
struct ecat_move {
    uint32_t interval;          // EM_MOVE: interval, EM_RESET: clock
    uint16_t count;
    int16_t add;
    uint8_t type, dir;
};

#define ECAT_RING_SIZE 8192     // must be a power of two

struct ecat_axis {
    uint8_t oid, slave;
    // Conversion of virtual steps to drive counts: counts = steps*num/den
    int64_t num, den;
    // Single producer (command thread) / single consumer (rt thread) ring
    struct ecat_move ring[ECAT_RING_SIZE];
    atomic_uint ring_head, ring_tail;
    // Stop requests (homing / shutdown) from command thread
    atomic_uint stop_seq, stop_head;
    // Enable request from command thread (0=disable, 1=enable)
    atomic_int enable_req;
    // Command thread only state
    uint8_t next_dir, need_reset;
    struct trsync_signal stop_signal;

    // Realtime thread only state
    uint32_t rt_stop_seq;
    uint32_t next_step_time, interval, count;
    int16_t add;
    uint8_t dir, active;
    int64_t step_pos, offset;
    int enabled_rt;
    uint32_t enable_cycles, disable_cycles;

    // Values published by the realtime thread
    atomic_int pos_pub;
    atomic_uint statusword, error_code, digital_inputs;
    atomic_int position_actual, following_error, target_position, torque;
    atomic_int is_enabled;
    // Peak |following error| and |torque| while enabled (reset on query)
    atomic_uint ferr_peak, torque_peak;
    // Window statistics of following error and torque for servo tuning.
    // Written by the realtime thread under a sequence lock (stats_seq is
    // odd while updating), read and restarted (stats_reset) by the
    // ecat_servo_stats command.
    atomic_uint stats_seq, stats_reset;
    uint32_t rt_stats_reset;
    struct ecat_axis_stats {
        uint32_t count;
        int64_t ferr_sum, torque_sum;
        uint64_t ferr_sq, torque_sq;
        int32_t ferr_min, ferr_max;
        int16_t torque_min, torque_max;
    } stats;
};

// ecat_master.c
int ecat_register_axis(struct ecat_axis *a);
int ecat_master_is_configured(void);
int ecat_master_is_op(void);
void ecat_prepare_exit(void);

// timer.c
uint32_t linux_timespec_to_clock(const struct timespec *ts);

#endif // ecat.h
