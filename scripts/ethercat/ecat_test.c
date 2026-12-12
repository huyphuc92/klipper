// Standalone EtherCAT CSP test (design "giai doan 1")
//
// Copyright (C) 2026  huyphuc92
//
// This file may be distributed under the terms of the GNU GPLv3 license.
//
// Brings up the EtherCAT bus with the same code used by klipper_mcu,
// enables one CiA 402 drive in cyclic synchronous position mode and moves
// it along a sine trajectory.  Reports cycle latency, lost frames,
// following error and drive faults.  Works without hardware using "-i sim".
//
// Example (on the Fly C5, as root, motor WITHOUT load):
//   ecat_test -i eth0 -C 3 -p 80 -t 60 -a 0.25 -f 0.5 -o log.csv

#define _GNU_SOURCE
#include <errno.h> // EINTR
#include <getopt.h> // getopt
#include <math.h> // sin
#include <pthread.h> // pthread_create
#include <sched.h> // cpu_set_t
#include <signal.h> // signal
#include <stdatomic.h> // atomic_int
#include <stdio.h> // printf
#include <stdlib.h> // atoi
#include <string.h> // strcmp
#include <sys/mman.h> // mlockall
#include <time.h> // clock_nanosleep
#include "ecat_bus.h"

#define NSECS 1000000000LL

static struct {
    const struct ecat_bus_ops *bus;
    struct ecat_bus_config cfg;
    int slave, nslaves, cpu, prio;
    double seconds, amplitude_rev, freq;
    uint32_t counts_per_rev;
    FILE *log;
    atomic_int run, want_enable, moving, op;
    // Results
    int64_t lat_max, lat_sum, lat_hist[8];
    uint64_t cycles, wkc_err, wkc_err_op;
    int32_t ferr_max;
    uint16_t last_sw, last_err, fault_err;
    int faulted, enabled;
    int64_t dc_err;
} T;

static void
ts_add_ns(struct timespec *ts, int64_t ns)
{
    int64_t t = (int64_t)ts->tv_nsec + ns;
    while (t >= NSECS) { t -= NSECS; ts->tv_sec++; }
    while (t < 0) { t += NSECS; ts->tv_sec--; }
    ts->tv_nsec = t;
}

static int64_t
ts_diff(const struct timespec *a, const struct timespec *b)
{
    return ((int64_t)a->tv_sec - b->tv_sec) * NSECS + a->tv_nsec - b->tv_nsec;
}

static void *
rt_thread(void *arg)
{
    struct ecat_pdo_out out[ECAT_MAX_SLAVES];
    struct ecat_pdo_in in[ECAT_MAX_SLAVES];
    memset(out, 0, sizeof(out));
    memset(in, 0, sizeof(in));
    int64_t cycle_ns = T.cfg.cycle_ns, toff = 0, integral = 0;
    int s = T.slave, have_in = 0;
    int32_t origin = 0;
    uint64_t move_cycle = 0;
    int disable_cycles = 0;
    struct timespec wake, now;
    clock_gettime(CLOCK_MONOTONIC, &wake);
    wake.tv_nsec = (wake.tv_nsec / 1000000 + 1) * 1000000;
    ts_add_ns(&wake, 0);
    while (atomic_load(&T.run)) {
        ts_add_ns(&wake, cycle_ns + toff);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, NULL)
               == EINTR)
            ;
        clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t lat = ts_diff(&now, &wake);
        if (lat < 0)
            lat = 0;
        T.cycles++;
        if (T.cycles > 100) {
            if (lat > T.lat_max)
                T.lat_max = lat;
            T.lat_sum += lat;
            int b = lat < 10000 ? 0 : lat < 25000 ? 1 : lat < 50000 ? 2
                : lat < 100000 ? 3 : lat < 200000 ? 4 : lat < 500000 ? 5
                : lat < 1000000 ? 6 : 7;
            T.lat_hist[b]++;
        }

        // CiA 402 control of the test drive
        int i;
        for (i=0; i<T.nslaves; i++) {
            out[i].controlword = CW_DISABLE_VOLTAGE;
            out[i].target_position = in[i].position_actual;
        }
        int state = cia402_state(in[s].statusword);
        int want = atomic_load(&T.want_enable) && atomic_load(&T.op);
        if (have_in) {
            if (T.enabled && state == CIA402_OPERATION_ENABLED && want) {
                int32_t target = origin;
                if (atomic_load(&T.moving)) {
                    double t = move_cycle++ * (cycle_ns / 1e9);
                    // Smooth start: amplitude * (1 - cos) keeps v=0 at t=0
                    double rev = T.amplitude_rev
                        * (1. - cos(2. * M_PI * T.freq * t));
                    target = origin + (int32_t)(rev * T.counts_per_rev);
                }
                out[s].controlword = CW_ENABLE_OPERATION;
                out[s].target_position = target;
            } else if (T.enabled && state != CIA402_OPERATION_ENABLED) {
                T.enabled = 0;
                T.faulted = 1;
                T.fault_err = in[s].error_code;
                atomic_store(&T.want_enable, 0);
            } else if (want) {
                if (state == CIA402_OPERATION_ENABLED) {
                    origin = in[s].position_actual;
                    T.enabled = 1;
                    out[s].controlword = CW_ENABLE_OPERATION;
                } else {
                    out[s].controlword = cia402_next_controlword(
                        in[s].statusword, 1, T.cycles);
                }
            } else {
                // Verified stop: 0x07 (disable operation) for 50 cycles,
                // then 0x00 (disable voltage)
                T.enabled = 0;
                out[s].controlword = ((state == CIA402_OPERATION_ENABLED
                                       || state == CIA402_SWITCHED_ON)
                                      && disable_cycles++ < 50
                                      ? CW_SWITCH_ON : CW_DISABLE_VOLTAGE);
            }
            if (want)
                disable_cycles = 0;
        }

        int ret = T.bus->exchange(out, in, T.nslaves);
        if (ret) {
            T.wkc_err++;
            if (atomic_load(&T.op))
                T.wkc_err_op++;
        } else {
            have_in = 1;
        }
        T.last_sw = in[s].statusword;
        T.last_err = in[s].error_code;
        if (T.enabled) {
            int32_t fe = in[s].following_error;
            if (abs(fe) > T.ferr_max)
                T.ferr_max = abs(fe);
            if (T.log)
                fprintf(T.log, "%llu,%lld,%d,%d,%d,0x%04x\n"
                        , (unsigned long long)T.cycles, (long long)lat
                        , out[s].target_position, in[s].position_actual, fe
                        , in[s].statusword);
        }
        int64_t dct = T.bus->dc_time();
        if (dct && !ret)
            toff = ecat_dc_sync(dct, cycle_ns, ECAT_DC_SYNC_OFFSET_NS
                                , &integral, &T.dc_err);
    }
    return NULL;
}

static void
sleep_s(double s)
{
    struct timespec ts = { (time_t)s, (long)((s - (time_t)s) * 1e9) };
    nanosleep(&ts, NULL);
}

static void
usage(const char *prog)
{
    printf("Usage: %s [options]\n"
           "  -i IFACE   network interface (eth0) or 'sim' (default sim)\n"
           "  -s N       slave index, 0 = first drive (default 0)\n"
           "  -c US      cycle time in microseconds (default 1000)\n"
           "  -C CPU     pin realtime thread to CPU (default 3)\n"
           "  -p PRIO    SCHED_FIFO priority (default 80, 0 = normal)\n"
           "  -t SEC     test duration in seconds (default 10)\n"
           "  -a REV     sine amplitude in motor revolutions (default 0)\n"
           "  -f HZ      sine frequency (default 0.5)\n"
           "  -r COUNTS  encoder counts per revolution (default 8388608)\n"
           "  -n         do not use Distributed Clocks\n"
           "  -e         only measure latency, do not enable the drive\n"
           "  -o FILE    write CSV log (cycle,latency_ns,target,actual,"
           "ferr,statusword)\n", prog);
}

static void
on_sigint(int sig)
{
    atomic_store(&T.want_enable, 0);
    T.seconds = 0;
}

int
main(int argc, char **argv)
{
    const char *ifname = "sim", *logname = NULL;
    int opt, use_dc = 1, no_enable = 0;
    T.cpu = 3;
    T.prio = 80;
    T.seconds = 10.;
    T.freq = .5;
    T.counts_per_rev = 1 << 23;
    T.cfg.cycle_ns = 1000000;
    while ((opt = getopt(argc, argv, "i:s:c:C:p:t:a:f:r:neo:h")) != -1) {
        switch (opt) {
        case 'i': ifname = optarg; break;
        case 's': T.slave = atoi(optarg); break;
        case 'c': T.cfg.cycle_ns = atoi(optarg) * 1000; break;
        case 'C': T.cpu = atoi(optarg); break;
        case 'p': T.prio = atoi(optarg); break;
        case 't': T.seconds = atof(optarg); break;
        case 'a': T.amplitude_rev = atof(optarg); break;
        case 'f': T.freq = atof(optarg); break;
        case 'r': T.counts_per_rev = strtoul(optarg, NULL, 0); break;
        case 'n': use_dc = 0; break;
        case 'e': no_enable = 1; break;
        case 'o': logname = optarg; break;
        default: usage(argv[0]); return opt == 'h' ? 0 : 1;
        }
    }
    T.cfg.ifname = ifname;
    T.cfg.use_dc = use_dc;
    T.cfg.sync0_shift_ns = 0;
    if (strcmp(ifname, "sim") == 0) {
        T.bus = &ecat_bus_sim;
    } else {
#ifdef ECAT_NO_SOEM
        printf("Built without SOEM - only '-i sim' is available\n");
        return 1;
#else
        T.bus = &ecat_bus_soem;
#endif
    }
    if (logname) {
        T.log = fopen(logname, "w");
        if (!T.log) {
            perror("fopen");
            return 1;
        }
        fprintf(T.log, "cycle,latency_ns,target,actual,following_error"
                ",statusword\n");
    }
    if (T.prio > 0 && mlockall(MCL_CURRENT | MCL_FUTURE))
        perror("mlockall (continuing)");

    printf("Bus init on %s (%s backend), cycle %u us, DC %s\n", ifname
           , T.bus->name, T.cfg.cycle_ns / 1000, use_dc ? "on" : "off");
    char err[128] = "";
    T.nslaves = T.bus->init(&T.cfg, err, sizeof(err));
    if (T.nslaves <= 0) {
        printf("ERROR: %s\n", err);
        return 1;
    }
    printf("%d slave(s) in SAFE-OP\n", T.nslaves);
    if (T.slave >= T.nslaves) {
        printf("ERROR: slave %d not present\n", T.slave);
        return 1;
    }

    // Start realtime thread
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    if (T.prio > 0) {
        struct sched_param sp = { .sched_priority = T.prio };
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        pthread_attr_setschedparam(&attr, &sp);
    }
    if (T.cpu >= 0) {
        cpu_set_t cs;
        CPU_ZERO(&cs);
        CPU_SET(T.cpu, &cs);
        pthread_attr_setaffinity_np(&attr, sizeof(cs), &cs);
    }
    atomic_store(&T.run, 1);
    pthread_t th;
    int ret = pthread_create(&th, &attr, rt_thread, NULL);
    if (ret) {
        printf("WARNING: realtime thread not permitted (run as root?)"
               " - using normal scheduling\n");
        pthread_attr_setinheritsched(&attr, PTHREAD_INHERIT_SCHED);
        ret = pthread_create(&th, &attr, rt_thread, NULL);
        if (ret) {
            printf("ERROR: pthread_create failed\n");
            return 1;
        }
    }
    signal(SIGINT, on_sigint);
    sleep_s(.5);
    if (T.bus->go_op(err, sizeof(err))) {
        printf("ERROR: %s\n", err);
        atomic_store(&T.run, 0);
        pthread_join(th, NULL);
        T.bus->close();
        return 1;
    }
    atomic_store(&T.op, 1);
    printf("Bus OP\n");

    if (!no_enable) {
        atomic_store(&T.want_enable, 1);
        int i;
        for (i=0; i<300 && !T.enabled && !T.faulted; i++)
            sleep_s(.01);
        if (!T.enabled) {
            printf("ERROR: drive not enabled (statusword 0x%04x error 0x%04x)"
                   "\n", T.last_sw, T.last_err);
            T.seconds = 0;
        } else {
            printf("Drive enabled, moving %.3f rev at %.2f Hz for %.1f s\n"
                   , T.amplitude_rev, T.freq, T.seconds);
            atomic_store(&T.moving, 1);
        }
    }
    double elapsed = 0.;
    while (elapsed < T.seconds && !T.faulted) {
        sleep_s(1.);
        elapsed += 1.;
        printf("t=%3.0fs cycles=%llu lat_max=%lldus wkc_err=%llu sw=0x%04x"
               " ferr_max=%d dc_err=%lldns\n", elapsed
               , (unsigned long long)T.cycles, (long long)T.lat_max / 1000
               , (unsigned long long)T.wkc_err_op, T.last_sw, T.ferr_max
               , (long long)T.dc_err);
        fflush(stdout);
        if (T.bus->check_state(err, sizeof(err))) {
            printf("ERROR: %s\n", err);
            break;
        }
    }
    atomic_store(&T.moving, 0);
    atomic_store(&T.want_enable, 0);
    sleep_s(.4);
    atomic_store(&T.run, 0);
    pthread_join(th, NULL);
    T.bus->close();
    if (T.log)
        fclose(T.log);

    uint64_t n = 0;
    int i;
    for (i=0; i<8; i++)
        n += T.lat_hist[i];
    static const char *names[] = {
        "<10us", "<25us", "<50us", "<100us", "<200us", "<500us", "<1ms",
        ">=1ms" };
    printf("\n===== Result =====\n");
    printf("cycles: %llu  lost frames (OP): %llu\n"
           , (unsigned long long)T.cycles, (unsigned long long)T.wkc_err_op);
    printf("wake latency: avg %lld us, max %lld us\n"
           , n ? (long long)(T.lat_sum / n / 1000) : 0LL
           , (long long)T.lat_max / 1000);
    for (i=0; i<8; i++)
        printf("  %-7s %llu\n", names[i], (unsigned long long)T.lat_hist[i]);
    printf("max following error: %d counts (%.4f rev)\n", T.ferr_max
           , (double)T.ferr_max / T.counts_per_rev);
    if (T.faulted)
        printf("DRIVE FAULT: error code 0x%04x\n", T.fault_err);
    int pass = !T.faulted && !T.wkc_err_op;
    printf("RESULT: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 2;
}
