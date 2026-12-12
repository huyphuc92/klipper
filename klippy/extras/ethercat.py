# Support for CiA 402 servo drives on an EtherCAT bus
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The EtherCAT master runs inside a dedicated klipper_mcu process (built
# with CONFIG_WANT_ETHERCAT, see docs/EtherCAT.md).  Klipper drives each
# servo like a normal stepper ("virtual steps"): the host still generates
# queue_step commands and the mcu converts the step count reached every
# cycle into an absolute target position (CSP mode).
import logging, math, os, time
import stepper

STATE_NAMES = {0: 'idle', 1: 'starting', 2: 'safe-op', 3: 'op', 4: 'error',
               5: 'offline'}
STATE_OP, STATE_ERROR, STATE_OFFLINE = 3, 4, 5
ERROR_NAMES = {
    1: 'bus init failed', 2: 'bus did not reach OP', 3: 'frames lost',
    4: 'slave left OP', 5: 'configured servo not found', 6: 'servo fault',
    7: 'servo enable timeout', 8: 'move while servo disabled',
    9: 'stepper too far in past', 10: 'realtime thread setup failed',
    11: 'lost contact with klippy',
}
CIA402_STATES = [
    (0x4f, 0x00, 'not ready'), (0x4f, 0x40, 'switch on disabled'),
    (0x6f, 0x21, 'ready to switch on'), (0x6f, 0x23, 'switched on'),
    (0x6f, 0x27, 'operation enabled'), (0x6f, 0x07, 'quick stop active'),
    (0x4f, 0x0f, 'fault reaction active'), (0x4f, 0x08, 'fault'),
]

# Status codes of ecat_sdo_result
SDO_ST_OK, SDO_ST_PENDING, SDO_ST_ABORT, SDO_ST_BUSY, SDO_ST_NOBUS = (
    0, 1, -1, -2, -3)
SDO_ABORT_NAMES = {
    0x05030000: 'toggle bit not changed', 0x05040000: 'timeout',
    0x05040001: 'unknown command', 0x06010000: 'unsupported access',
    0x06010001: 'write only object', 0x06010002: 'read only object',
    0x06020000: 'object does not exist', 0x06040041: 'not PDO mappable',
    0x06060000: 'hardware error', 0x06070010: 'data size mismatch',
    0x06070012: 'data too long', 0x06070013: 'data too short',
    0x06090011: 'subindex does not exist', 0x06090030: 'value out of range',
    0x06090031: 'value too high', 0x06090032: 'value too low',
    0x08000000: 'general error', 0x08000020: 'cannot store / transfer',
    0x08000021: 'local control', 0x08000022: 'not allowed in this state',
}

SDO_MAX = 32    # largest SDO upload / register read (ECAT_SDO_MAX)

class SDOError(Exception):
    pass

def gcd(a, b):
    while b:
        a, b = b, a % b
    return a

def cia402_state_name(statusword):
    for mask, value, name in CIA402_STATES:
        if statusword & mask == value:
            return name
    return 'unknown'

# Enable "pin" that switches the drive via the CiA 402 state machine
class EtherCATEnable:
    def __init__(self, servo):
        self._servo = servo
    def set_digital(self, print_time, value):
        self._servo.set_enable(print_time, value)

# MCU_stepper variant that is configured as an EtherCAT servo axis
class MCU_EtherCATStepper(stepper.MCU_stepper):
    def __init__(self, config, ecat, slave, rotation_dist, steps_per_rotation,
                 counts_num, counts_den, invert_dir, units_in_radians):
        mcu = ecat.get_mcu()
        step_params = {'chip': mcu, 'pin': None, 'invert': False}
        dir_params = {'chip': mcu, 'pin': None, 'invert': invert_dir}
        stepper.MCU_stepper.__init__(
            self, config, step_params, dir_params, rotation_dist,
            steps_per_rotation, 0., units_in_radians)
        self._ecat = ecat
        self._slave = slave
        self._counts_num = counts_num
        self._counts_den = counts_den
        self._enable_cmd = self._query_cmd = self._stats_cmd = None
        self._last_disable_time = 0.
        self._status = {}
        # Peaks (in counts / 0.1%) accumulated between take_peaks() calls
        self._peaks = {}
    def _build_config(self):
        mcu = self.get_mcu()
        oid = self.get_oid()
        mcu.add_config_cmd(
            "config_ecat_stepper oid=%d slave=%d counts_num=%d counts_den=%d"
            % (oid, self._slave, self._counts_num, self._counts_den))
        self._setup_step_commands()
        self._enable_cmd = mcu.lookup_command(
            "ecat_servo_set_enable oid=%c clock=%u enable=%c")
        self._query_cmd = mcu.lookup_query_command(
            "ecat_servo_query oid=%c",
            "ecat_servo_status oid=%c enabled=%c statusword=%hu"
            " error_code=%hu position=%i following_error=%i target=%i"
            " inputs=%u steps=%i torque=%hi ferr_peak=%u torque_peak=%hu",
            oid=oid)
        self._stats_cmd = mcu.lookup_query_command(
            "ecat_servo_stats oid=%c",
            "ecat_servo_stats_result oid=%c count=%u ferr_mean=%i ferr_rms=%u"
            " ferr_min=%i ferr_max=%i torque_mean=%i torque_rms=%u"
            " torque_min=%hi torque_max=%hi", oid=oid)
    def setup_enable_line(self):
        from . import stepper_enable
        line = stepper_enable.StepperEnablePin(EtherCATEnable(self), 0)
        line.enable_delay = self._ecat.enable_delay
        return line
    def set_enable(self, print_time, value):
        mcu = self.get_mcu()
        if value:
            # Enabling early is harmless (the drive holds its position), so
            # start the CiA 402 sequence up to enable_delay before the
            # requested time - but never before a previous disable.
            reactor = mcu.get_printer().get_reactor()
            est = mcu.estimated_print_time(reactor.monotonic()) + 0.020
            lead = self._ecat.enable_delay
            print_time = max(print_time - lead, min(print_time, est),
                             self._last_disable_time + 0.001)
        else:
            self._last_disable_time = print_time
        clock = mcu.print_time_to_clock(print_time)
        self._enable_cmd.send([self.get_oid(), clock & 0xffffffff,
                               1 if value else 0], reqclock=clock)
    def get_slave(self):
        return self._slave
    def get_counts_per_mm(self):
        return (self._counts_num / float(self._counts_den)
                / self.get_step_dist())
    def query_status(self):
        if self.get_mcu().is_fileoutput() or self._query_cmd is None:
            return self._status
        # Several reactor greenlets may query at once (poll timer, CSV log,
        # G-code commands) - klippy allows only one pending query per oid
        with self._ecat.query_mutex:
            params = self._query_cmd.send([self.get_oid()])
        cpm = self.get_counts_per_mm()
        sw = params['statusword']
        for key, val in (('ferr', params['ferr_peak']),
                         ('torque', params['torque_peak'])):
            for name, pk in self._peaks.items():
                pk[key] = max(pk.get(key, 0), val)
        self._status = {
            'slave': self._slave + 1,
            'enabled': bool(params['enabled']),
            'statusword': sw,
            'state': cia402_state_name(sw),
            'error_code': params['error_code'],
            'position': params['position'],
            'target': params['target'],
            'following_error': params['following_error'],
            'following_error_mm': params['following_error'] / cpm,
            'digital_inputs': params['inputs'],
            'torque': params['torque'] * 0.1,
            'steps': params['steps'],
        }
        return self._status
    def query_stats(self):
        # Following error (mm) / torque (%) statistics over the cycles
        # since the previous call (servo enabled only); starts a new window
        with self._ecat.query_mutex:
            p = self._stats_cmd.send([self.get_oid()])
        cpm = self.get_counts_per_mm()
        n = p['count']
        tq_mean = p['torque_mean'] * 0.1
        tq_rms = p['torque_rms'] * 0.1
        return {
            'count': n,
            'ferr_mean': p['ferr_mean'] / cpm,
            'ferr_rms': p['ferr_rms'] / cpm,
            'ferr_min': p['ferr_min'] / cpm,
            'ferr_max': p['ferr_max'] / cpm,
            'ferr_peak': max(abs(p['ferr_min']), abs(p['ferr_max'])) / cpm,
            'ferr_p2p': (p['ferr_max'] - p['ferr_min']) / cpm,
            'torque_mean': tq_mean,
            'torque_rms': tq_rms,
            'torque_std': math.sqrt(max(0., tq_rms**2 - tq_mean**2)),
            'torque_min': p['torque_min'] * 0.1,
            'torque_max': p['torque_max'] * 0.1,
        }
    def take_peaks(self, name):
        # Return and reset the peak |following error| (mm) and |torque| (%)
        # seen since the previous call with the same name
        pk = self._peaks.get(name)
        self._peaks[name] = {}
        if pk is None:
            return None
        return (pk.get('ferr', 0) / self.get_counts_per_mm(),
                pk.get('torque', 0) * 0.1)
    def get_last_status(self):
        return self._status

# CSV log of the servo tracking (following error, torque) during a print
class EtherCATLogger:
    def __init__(self, config, ecat):
        self.ecat = ecat
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        log_dir = config.get('log_dir', None)
        self.log_dir = None
        if log_dir is not None:
            self.log_dir = os.path.normpath(os.path.expanduser(log_dir))
        self.interval = config.getfloat('log_interval', 0.100,
                                        minval=0.020, maxval=10.)
        self.fd = None
        self.filename = None
        self.auto = False
        self.start_time = 0.
        self.rows = 0
        self.timer = None
        self.print_stats = None
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._stop_file)
        gcode = printer.lookup_object('gcode')
        gcode.register_command("ETHERCAT_LOG", self.cmd_ETHERCAT_LOG,
                               desc=self.cmd_ETHERCAT_LOG_help)
    def _handle_ready(self):
        if self.ecat.mcu.is_fileoutput():
            return
        self.print_stats = self.printer.lookup_object('print_stats', None)
        self.timer = self.reactor.register_timer(self._log_event,
                                                 self.reactor.NOW)
    def _print_state(self, eventtime):
        if self.print_stats is None:
            return '', ''
        st = self.print_stats.get_status(eventtime)
        return st.get('state', ''), st.get('filename', '')
    def _start_file(self, filename, auto=False):
        self._stop_file()
        dirname = os.path.dirname(filename)
        if dirname and not os.path.isdir(dirname):
            os.makedirs(dirname)
        self.fd = open(filename, 'w')
        self.filename = filename
        self.auto = auto
        self.start_time = self.reactor.monotonic()
        self.rows = 0
        cols = ['time', 'print_state', 'file_position']
        for srv in self.ecat.servos:
            n = srv.get_name()
            cols += ['%s_state' % n, '%s_following_error_mm' % n,
                     '%s_ferr_peak_mm' % n, '%s_torque_pct' % n,
                     '%s_torque_peak_pct' % n]
        cols += ['latency_max_us', 'lost_frames', 'late_frames',
                 'late_run_max', 'max_send_us', 'send_over_3q']
        for srv in self.ecat.servos:
            cols += ['%s_sm_event_missed' % srv.get_name(),
                     '%s_cycle_time_too_small' % srv.get_name()]
        self.fd.write(','.join(cols) + '\n')
        for srv in self.ecat.servos:
            srv.take_peaks('log')
            srv.take_peaks('session')
        self.start_counters = self._counter_snapshot()
        logging.info("EtherCAT log started: %s", filename)
    def _counter_snapshot(self):
        # Cached values only (also used from the shutdown handler)
        snap = {'wkc_errors': self.ecat.master_status.get('wkc_errors')}
        for name, dc in self.ecat.drive_counters.items():
            for k in ('sm_event_missed', 'cycle_time_too_small'):
                snap[name + ':' + k] = dc.get(k)
        return snap
    def _stop_file(self):
        if self.fd is None:
            return None
        self.fd.close()
        self.fd = None
        summary = []
        for srv in self.ecat.servos:
            pk = srv.take_peaks('session')
            if pk is not None:
                summary.append("%s max following error %.4fmm max torque"
                               " %.1f%%" % (srv.get_name(), pk[0], pk[1]))
        # Late / missed frames during this log (eg, one print)
        end = self._counter_snapshot()
        start = getattr(self, 'start_counters', {})
        deltas = []
        for k in sorted(end):
            if end[k] is not None and start.get(k) is not None:
                deltas.append("%s=%d" % (k, end[k] - start[k]))
        if deltas:
            summary.append("counters during log: " + " ".join(deltas))
        timing = self.ecat.timing_summary()
        if timing:
            summary.append("latency max %dus, %s" % (
                self.ecat.master_status.get('max_latency_us', 0), timing))
        msg = "EtherCAT log %s (%d rows, %.0fs)\n%s" % (
            self.filename, self.rows,
            self.reactor.monotonic() - self.start_time, "\n".join(summary))
        logging.info(msg)
        return msg
    def _log_event(self, eventtime):
        state, fname = self._print_state(eventtime)
        gcode = self.printer.lookup_object('gcode')
        if self.log_dir is not None:
            if state == 'printing' and self.fd is None:
                base = os.path.splitext(os.path.basename(fname))[0] or 'print'
                stamp = time.strftime("%Y%m%d_%H%M%S")
                # Latency / late frame statistics per print
                self.ecat.reset_stats()
                self._start_file(os.path.join(
                    self.log_dir, "ecat_%s_%s.csv" % (stamp, base)), True)
                gcode.respond_info("EtherCAT log: %s" % (self.filename,))
            elif state != 'printing' and self.fd is not None and self.auto:
                gcode.respond_info(self._stop_file())
        if self.fd is None:
            return eventtime + 0.5
        try:
            m = self.ecat._query_master()
            ms = self.ecat.master_status
            vsd = self.printer.lookup_object('virtual_sdcard', None)
            fpos = vsd.get_status(eventtime).get('file_position', 0) \
                if vsd is not None else 0
            row = ['%.3f' % (eventtime - self.start_time), state, str(fpos)]
            for srv in self.ecat.servos:
                st = srv.query_status()
                pk = srv.take_peaks('log') or (0., 0.)
                row += [st['state'].replace(' ', '_'),
                        '%.5f' % st['following_error_mm'],
                        '%.5f' % pk[0], '%.1f' % st['torque'],
                        '%.1f' % pk[1]]
            row += [str(ms['max_latency_us']), str(ms['wkc_errors'])]
            row += [str(ms.get(k, '')) for k in (
                'late_frames', 'late_run_max', 'max_send_us', 'send_over_3q')]
            for srv in self.ecat.servos:
                dc = self.ecat.drive_counters.get(srv.get_name(), {})
                row += [str(dc.get('sm_event_missed', '')),
                        str(dc.get('cycle_time_too_small', ''))]
            self.fd.write(','.join(row) + '\n')
            self.rows += 1
        except Exception:
            logging.exception("EtherCAT log failed")
            self._stop_file()
        return eventtime + self.interval
    cmd_ETHERCAT_LOG_help = "Start/stop a CSV log of the EtherCAT servos"
    def cmd_ETHERCAT_LOG(self, gcmd):
        if self.ecat.mcu.is_fileoutput():
            return
        if gcmd.get_int('STOP', 0):
            msg = self._stop_file()
            gcmd.respond_info(msg or "EtherCAT log not running")
            return
        default_dir = self.log_dir or os.path.expanduser('~/printer_data/logs')
        filename = gcmd.get('FILE', None)
        if filename is None:
            filename = os.path.join(default_dir, "ecat_%s.csv"
                                    % (time.strftime("%Y%m%d_%H%M%S"),))
        filename = os.path.expanduser(filename)
        try:
            self._start_file(filename)
        except (IOError, OSError) as e:
            raise gcmd.error("Unable to open log file: %s" % (e,))
        gcmd.respond_info("EtherCAT log: %s" % (self.filename,))

class PrinterEtherCAT:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.mcu_name = config.get('mcu', 'ecat')
        self.mcu = None
        self.interface = config.get('interface', 'eth0')
        if len(self.interface) >= 64 or not self.interface.strip():
            raise config.error("Invalid ethercat interface")
        self.cycle_time = config.getfloat('cycle_time', 0.001,
                                          minval=0.000125, maxval=0.010)
        self.cpu = config.getint('cpu', 3, minval=-1, maxval=127)
        self.priority = config.getint('priority', 80, minval=0, maxval=99)
        self.use_dc = config.getboolean('distributed_clocks', True)
        self.sync0_shift = config.getint('sync0_shift_us', 0)
        self.enable_delay = config.getfloat('enable_delay', 0.300, minval=0.)
        self.auto_enable = config.getboolean('auto_enable_on_home', True)
        self.startup_timeout = config.getfloat('startup_timeout', 15.,
                                               minval=1.)
        # The mcu disables the servos if klippy stops polling it
        self.host_timeout = config.getfloat('host_timeout', 5., minval=0.)
        if self.host_timeout and self.host_timeout < 2.:
            raise config.error("ethercat host_timeout must be 0 or >= 2")
        # Extra simulated servos appended after the real slaves (handy to
        # run a full printer config with only one real drive)
        self.sim_slaves = config.getint('sim_slaves', 0, minval=0, maxval=7)
        # Period of the SDO read of the drives' own missed frame counters
        # (1C32h:0B SM-Event Missed, 1C32h:0C Cycle Time Too Small)
        # Off by default: read on demand (ETHERCAT_STATUS DRIVE=1) when
        # debugging (see docs/EtherCAT_Tuning.md)
        self.drive_counter_interval = config.getfloat(
            'drive_counter_interval', 0., minval=0.)
        self.next_counter_time = 0.
        self.drive_counters = {}
        self.config_section = config
        self.servos = []
        self.master_status = {}
        self.last_error = None
        self.query_master_cmd = None
        self.sdo_request_cmd = self.sdo_query_cmd = None
        self.query_mutex = self.reactor.mutex()
        self.sdo_mutex = self.reactor.mutex()
        self.sdo_seq = 0
        self.query_timing_cmd = None
        # Bus connection (drives powered / cabled).  A missing drive is
        # not a shutdown: klippy stays ready, warns and refuses to move
        # the servos or start a print until the drives are connected.
        self.query_offline_cmd = None
        self.connected = None
        self.offline_info = {}
        self.missing = []
        self.offline_message = None
        # Warn on the console when frames miss the drives' SYNC0 deadline.
        # The drive itself only faults after several late frames in a row
        # (Omron 1S: object 2200h + 1), so this is an early warning.
        self.late_warn = config.getboolean('late_frame_warning', True)
        self.late_warned = 0
        self.late_warn_time = 0.
        # Register handlers
        printer.register_event_handler("klippy:mcu_identify",
                                       self._handle_mcu_identify)
        printer.register_event_handler("klippy:connect", self._handle_connect)
        printer.register_event_handler("homing:home_rails_begin",
                                       self._handle_home_rails_begin)
        gcode = printer.lookup_object('gcode')
        gcode.register_command("ETHERCAT_STATUS", self.cmd_ETHERCAT_STATUS,
                               when_not_ready=True,
                               desc=self.cmd_ETHERCAT_STATUS_help)
        gcode.register_command("ETHERCAT_ENABLE", self.cmd_ETHERCAT_ENABLE,
                               desc=self.cmd_ETHERCAT_ENABLE_help)
        gcode.register_command("ETHERCAT_RESET_STATS",
                               self.cmd_ETHERCAT_RESET_STATS,
                               desc=self.cmd_ETHERCAT_RESET_STATS_help)
        gcode.register_command("ETHERCAT_SIM_FAULT",
                               self.cmd_ETHERCAT_SIM_FAULT,
                               desc=self.cmd_ETHERCAT_SIM_FAULT_help)
        gcode.register_command("ETHERCAT_SIM_POWER",
                               self.cmd_ETHERCAT_SIM_POWER,
                               desc=self.cmd_ETHERCAT_SIM_POWER_help)
        self._setup_mcu(config)
        self.logger = EtherCATLogger(config, self)
        from . import ethercat_tune
        self.sdo_commands = ethercat_tune.EtherCATSDOCommands(config, self)
        self.tuner = ethercat_tune.EtherCATTuner(config, self)
    def _setup_mcu(self, config):
        import mcu
        try:
            self.mcu = mcu.get_printer_mcu(self.printer, self.mcu_name)
        except self.printer.config_error:
            raise config.error("ethercat: unknown mcu '%s' (add a [mcu %s]"
                               " section for the EtherCAT klipper_mcu)"
                               % (self.mcu_name, self.mcu_name))
        self.mcu.register_config_callback(self._build_config)
        err_fmt = "ecat_error code=%c slave=%c value=%u msg=%*s"
        if hasattr(self.mcu, 'register_serial_response'):
            self.mcu.register_serial_response(self._handle_error, err_fmt)
        else:
            # Older klippy (eg, FlyOS Dec 2025)
            self.mcu.register_response(self._handle_error, "ecat_error")
    def get_mcu(self):
        return self.mcu
    def _build_config(self):
        iface = ''.join(['%02x' % (c,) for c in bytearray(
            self.interface.encode())])
        self.mcu.add_config_cmd(
            "config_ecat_master interface=%s cycle_us=%d cpu=%d priority=%d"
            " use_dc=%d sync0_shift_us=%d host_timeout_ms=%d sim_slaves=%d"
            % (iface, int(self.cycle_time * 1000000. + .5), self.cpu & 0xff,
               self.priority, self.use_dc, self.sync0_shift,
               int(self.host_timeout * 1000.), self.sim_slaves))
        # Start the bus once all servo axes have been configured
        self.mcu.add_config_cmd("ecat_master_start", is_init=True)
        self.query_master_cmd = self.mcu.lookup_query_command(
            "ecat_master_query",
            "ecat_master_status state=%c slaves=%c realtime=%c cycles=%u"
            " max_latency_us=%u last_latency_us=%u wkc_errors=%u"
            " dc_error_ns=%i")
        self.reset_stats_cmd = self.mcu.lookup_command(
            "ecat_master_reset_stats")
        sdo_resp = ("ecat_sdo_result seq=%c status=%i value=%u size=%c"
                    " abort=%u data=%*s")
        self.sdo_request_cmd = self.mcu.lookup_query_command(
            "ecat_sdo_request seq=%c slave=%c write=%c index=%hu sub=%c"
            " size=%c value=%u timeout_ms=%u", sdo_resp)
        self.sdo_query_cmd = self.mcu.lookup_query_command(
            "ecat_sdo_query seq=%c", sdo_resp)
        self.reg_request_cmd = self.mcu.lookup_query_command(
            "ecat_reg_request seq=%c slave=%c addr=%hu size=%c", sdo_resp)
        # Reason the bus is offline (older klipper_mcu builds lack it)
        if self.mcu.try_lookup_command("ecat_master_offline_query"):
            self.query_offline_cmd = self.mcu.lookup_query_command(
                "ecat_master_offline_query",
                "ecat_master_offline code=%c found=%c needed=%c tries=%u"
                " msg=%*s")
        # Frame timing statistics (older EtherCAT klipper_mcu builds lack it)
        if self.mcu.try_lookup_command("ecat_master_timing_query") is not None:
            self.query_timing_cmd = self.mcu.lookup_query_command(
                "ecat_master_timing_query",
                "ecat_master_timing over_half=%u over_3q=%u late=%u"
                " late_run_max=%u max_send_us=%u max_exchange_us=%u"
                " deadline_us=%u")
    def setup_servo_stepper(self, config, units_in_radians=False):
        # Called from stepper.PrinterStepper() for [stepper_xxx] sections
        # that contain an "ethercat_servo" option.
        slave = config.getint('ethercat_servo', minval=1, maxval=8) - 1
        for s in self.servos:
            if s.get_slave() == slave:
                raise config.error("ethercat_servo %d used multiple times"
                                   % (slave + 1,))
        if units_in_radians:
            rotation_dist = 2. * math.pi
            gear_ratio = stepper.parse_gear_ratio(config, True)
        else:
            rotation_dist = config.getfloat('rotation_distance', above=0.)
            gear_ratio = stepper.parse_gear_ratio(config, True)
        steps_per_rev = config.getint('steps_per_rotation', 10000, minval=1)
        encoder_res = config.getint('encoder_resolution', 1 << 23, minval=1)
        invert_dir = config.getboolean('ethercat_invert_dir', False)
        g = gcd(encoder_res, steps_per_rev)
        num, den = encoder_res // g, steps_per_rev // g
        if num >= 1 << 32 or den >= 1 << 32:
            raise config.error("ethercat: counts ratio too large")
        s = MCU_EtherCATStepper(config, self, slave, rotation_dist,
                                steps_per_rev * gear_ratio, num, den,
                                invert_dir, units_in_radians)
        self.servos.append(s)
        return s
    def lookup_servo(self, name):
        for s in self.servos:
            if s.get_name() == name:
                return s
        return None
    def _mailbox(self, what, slave, send_first, timeout):
        # Run one request through the mcu's non-realtime mailbox channel
        # and wait for the result
        if self.sdo_request_cmd is None:
            raise SDOError("EtherCAT mcu not ready")
        with self.sdo_mutex:
            self.sdo_seq = seq = (self.sdo_seq + 1) & 0xff
            with self.query_mutex:
                p = send_first(seq)
            end_time = self.reactor.monotonic() + timeout + 1.
            while p['status'] == SDO_ST_PENDING:
                if self.reactor.monotonic() > end_time:
                    raise SDOError("%s slave %d: no answer" % (what,
                                                              slave + 1))
                self.reactor.pause(self.reactor.monotonic() + 0.005)
                with self.query_mutex:
                    p = self.sdo_query_cmd.send([seq])
        st = p['status']
        if st == SDO_ST_OK:
            return p
        if st == SDO_ST_ABORT:
            raise SDOError("%s slave %d aborted: 0x%08X (%s)" % (
                what, slave + 1, p['abort'],
                SDO_ABORT_NAMES.get(p['abort'], 'unknown')))
        if st == SDO_ST_NOBUS:
            raise SDOError("%s not possible: EtherCAT bus not running or"
                           " no slave %d" % (what, slave + 1))
        raise SDOError("%s: busy (another transfer in progress)" % (what,))
    def sdo_transfer(self, slave, index, sub, write=False, value=0, size=4,
                     timeout=1.):
        # Non-realtime CoE SDO access while the bus is running.  'slave' is
        # 0 based.  Returns (value, size); raises SDOError on failure.
        if self.mcu.is_fileoutput():
            return 0, size
        what = "SDO %s %04X:%02X" % ("write" if write else "read", index, sub)
        rsize = size if write else SDO_MAX
        p = self._mailbox(what, slave, lambda seq: self.sdo_request_cmd.send(
            [seq, slave, 1 if write else 0, index, sub, rsize,
             value & 0xffffffff, int(timeout * 1000.)]), timeout)
        if write:
            return value, size
        return p['value'], p['size']
    def sdo_read_bytes(self, slave, index, sub, timeout=1.):
        # SDO upload of up to SDO_MAX bytes, returned as a bytearray
        if self.mcu.is_fileoutput():
            return bytearray()
        what = "SDO read %04X:%02X" % (index, sub)
        p = self._mailbox(what, slave, lambda seq: self.sdo_request_cmd.send(
            [seq, slave, 0, index, sub, SDO_MAX, 0, int(timeout * 1000.)]),
            timeout)
        return bytearray(p['data'])[:p['size']]
    def esc_read(self, slave, addr, size):
        # Read ESC registers of a slave (eg, 0300h error counters)
        if self.mcu.is_fileoutput():
            return bytearray(size)
        what = "register read %04Xh" % (addr,)
        p = self._mailbox(what, slave, lambda seq: self.reg_request_cmd.send(
            [seq, slave, addr, size]), 1.)
        return bytearray(p['data'])[:p['size']]
    def _handle_error(self, params):
        # Called from background thread
        code = params['code']
        msg = params['msg']
        if isinstance(msg, bytes):
            msg = msg.decode('utf-8', 'replace')
        err = "EtherCAT error: %s (code=%d slave=%d value=0x%x) %s" % (
            ERROR_NAMES.get(code, 'unknown'), code, params['slave'] + 1,
            params['value'], msg)
        self.last_error = err
        logging.error(err)
        self.reactor.register_async_callback(
            (lambda e: self._respond_error(err)))
    def _respond_error(self, err):
        gcode = self.printer.lookup_object('gcode')
        gcode.respond_info(err)
    def _handle_mcu_identify(self):
        if self.mcu.is_fileoutput():
            return
        if self.mcu.try_lookup_command("ecat_master_start") is None:
            raise self.printer.config_error(
                "mcu '%s' was not built with EtherCAT support"
                " (CONFIG_WANT_ETHERCAT)" % (self.mcu_name,))
    def _query_master(self):
        with self.query_mutex:
            params = self.query_master_cmd.send()
        self.master_status = {
            'state': STATE_NAMES.get(params['state'], 'unknown'),
            'slaves': params['slaves'],
            'realtime': bool(params['realtime']),
            'cycles': params['cycles'],
            'max_latency_us': params['max_latency_us'],
            'last_latency_us': params['last_latency_us'],
            'wkc_errors': params['wkc_errors'],
            'dc_error_ns': params['dc_error_ns'],
        }
        if self.query_timing_cmd is not None:
            with self.query_mutex:
                t = self.query_timing_cmd.send()
            self.master_status.update({
                'send_over_half': t['over_half'],
                'send_over_3q': t['over_3q'],
                'late_frames': t['late'],
                'late_run_max': t['late_run_max'],
                'max_send_us': t['max_send_us'],
                'max_exchange_us': t['max_exchange_us'],
                'deadline_us': t['deadline_us'],
            })
        return params['state']
    def timing_summary(self):
        m = self.master_status
        if 'late_frames' not in m:
            return None
        return ("frame timing: send max=%dus (deadline %dus) exchange max=%dus"
                " >50%%=%d >75%%=%d late=%d longest late run=%d" % (
                    m['max_send_us'], m['deadline_us'], m['max_exchange_us'],
                    m['send_over_half'], m['send_over_3q'], m['late_frames'],
                    m['late_run_max']))
    def reset_stats(self):
        self.reset_stats_cmd.send()
        self.late_warned = 0
    def _check_late_frames(self, eventtime):
        late = self.master_status.get('late_frames')
        if not self.late_warn or late is None or late <= self.late_warned:
            return
        if eventtime < self.late_warn_time + 10.:
            return
        msg = ("EtherCAT warning: %d late frame(s) since last check (total %d,"
               " longest run %d, max send %dus / deadline %dus)" % (
                   late - self.late_warned, late,
                   self.master_status['late_run_max'],
                   self.master_status['max_send_us'],
                   self.master_status['deadline_us']))
        self.late_warned = late
        self.late_warn_time = eventtime
        logging.warning(msg)
        self.printer.lookup_object('gcode').respond_info(msg)
    def _handle_connect(self):
        if self.mcu.is_fileoutput():
            return
        self._wrap_print_commands()
        # Wait for the bus to reach OP - or to report that drives are
        # missing (bus offline, retried by the mcu every few seconds)
        end_time = self.reactor.monotonic() + self.startup_timeout
        while 1:
            state = self._query_master()
            if state in (STATE_OP, STATE_OFFLINE):
                break
            if state == STATE_ERROR:
                # The mcu reports the error and shuts down by itself
                logging.error("EtherCAT bus failed to start: %s",
                              self.last_error)
                break
            if self.reactor.monotonic() > end_time:
                raise self.printer.config_error(
                    "EtherCAT bus did not reach OP within %.0f seconds"
                    % (self.startup_timeout,))
            self.reactor.pause(self.reactor.monotonic() + 0.100)
        logging.info("EtherCAT master: %s", self.master_status)
        if not self.master_status.get('realtime') and self.priority:
            logging.warning("EtherCAT realtime thread is not running with"
                            " SCHED_FIFO (is klipper_mcu started as root"
                            " with -r?)")
        self._check_connection(startup=True)
        self.reactor.register_timer(self._poll_event, self.reactor.NOW)
    def _poll_event(self, eventtime):
        try:
            self._query_master()
            self._check_connection()
            for s in self.servos:
                s.query_status()
            self._check_late_frames(eventtime)
        except Exception:
            logging.exception("EtherCAT status query failed")
            return eventtime + 5.
        if (self.connected and self.drive_counter_interval
            and eventtime >= self.next_counter_time):
            self.next_counter_time = eventtime + self.drive_counter_interval
            self.read_drive_counters()
        return eventtime + 1.
    # Bus connection tracking
    def _query_offline(self):
        if self.query_offline_cmd is None:
            return {}
        with self.query_mutex:
            p = self.query_offline_cmd.send()
        msg = p['msg']
        if isinstance(msg, bytes):
            msg = msg.decode('utf-8', 'replace')
        return {'reason': ERROR_NAMES.get(p['code'], 'unknown'),
                'found': p['found'], 'needed': p['needed'],
                'tries': p['tries'], 'message': msg}
    def _check_connection(self, startup=False):
        state = self.master_status.get('state')
        if state == 'op':
            connected = True
            info = {}
            missing = []
        elif state == 'offline':
            connected = False
            info = self._query_offline()
            # Drives are in a line: all drives from the first unreachable
            # one on are missing
            found = info.get('found', 0)
            missing = [s.get_name() for s in self.servos
                       if s.get_slave() >= found]
            if not missing:
                # Bus up but not OP / connection just lost
                missing = [s.get_name() for s in self.servos]
        else:
            # Starting up, or an error (the mcu then shuts down)
            return
        self.offline_info = info
        if connected == self.connected and missing == self.missing:
            return
        was_connected = self.connected
        self.connected = connected
        self.missing = missing
        gcode = self.printer.lookup_object('gcode')
        if connected:
            self.offline_message = None
            self._set_warning(None)
            if was_connected is not None:
                gcode.respond_info("EtherCAT: all servo drives connected")
            return
        msg = self._offline_text()
        self.offline_message = msg
        self._set_warning(msg)
        logging.warning(msg)
        gcode.respond_raw("!! " + msg)
        if was_connected:
            # Lost while idle: the servos were disabled by the mcu and
            # their position is no longer known
            self.reactor.register_callback(self._motors_off)
    def _offline_text(self):
        names = []
        for s in self.servos:
            if s.get_name() in self.missing:
                names.append("%s (drive %d)" % (s.get_name(),
                                                s.get_slave() + 1))
        info = self.offline_info
        detail = info.get('message') or info.get('reason', '')
        return ("EtherCAT servo not connected: %s. Check drive power and"
                " EtherCAT cable (%s). Retrying automatically."
                % (", ".join(names), detail))
    def _set_warning(self, msg):
        # Shown by Mainsail / Fluidd with the other Klipper warnings
        configfile = self.printer.lookup_object('configfile')
        warnings = [w for w in configfile.status_warnings
                    if not w.get('ethercat')]
        if msg is not None:
            warnings.append({'type': 'runtime_warning', 'message': msg,
                             'ethercat': True})
        configfile.status_warnings = warnings
    def _motors_off(self, eventtime):
        gcode = self.printer.lookup_object('gcode')
        try:
            gcode.run_script("M84")
        except self.printer.command_error as e:
            logging.warning("EtherCAT: M84 after connection loss: %s", e)
    def check_connected(self, names=None, action="move"):
        # Raise a command error if (some of) the servos cannot be used
        if self.connected is not False:
            return
        if names is not None and not [s for s in self.servos
                                      if s.get_name() in names]:
            return
        raise self.printer.command_error(
            "Cannot %s: %s" % (action, self.offline_message
                               or "EtherCAT servo not connected"))
    def _wrap_print_commands(self):
        # Refuse to start / resume a print while drives are missing (the
        # file list can still be browsed)
        gcode = self.printer.lookup_object('gcode')
        if self.printer.lookup_object('virtual_sdcard', None) is None:
            return
        for cmd in ['SDCARD_PRINT_FILE', 'M24']:
            prev = gcode.register_command(cmd, None)
            if prev is None:
                continue
            def wrapper(gcmd, prev=prev):
                self.check_connected(action="start print")
                return prev(gcmd)
            gcode.register_command(cmd, wrapper, desc=None)
    def read_drive_counters(self):
        # Missed frame counters kept by the drives themselves
        for s in self.servos:
            name = s.get_name()
            old = self.drive_counters.get(name, {})
            if old.get('unsupported'):
                continue
            res = {}
            try:
                for key, sub in (('sm_event_missed', 0x0B),
                                 ('cycle_time_too_small', 0x0C)):
                    res[key] = self.sdo_transfer(s.get_slave(), 0x1C32,
                                                 sub)[0]
            except SDOError as e:
                if 'does not exist' in str(e):
                    res = {'unsupported': True}
                else:
                    logging.info("EtherCAT drive counters %s: %s", name, e)
                    continue
            self.drive_counters[name] = res
            for key in ('sm_event_missed', 'cycle_time_too_small'):
                if key in res and key in old and res[key] != old[key]:
                    logging.warning("EtherCAT %s: drive counter %s %d -> %d",
                                    name, key, old[key], res[key])
        return self.drive_counters
    def _servo_names(self, names=None):
        servos = self.servos
        if names is not None:
            servos = [s for s in servos if s.get_name() in names]
        return [s.get_name() for s in servos]
    def ensure_enabled(self, names=None):
        # Enable servos (if needed) and wait for them to be ready
        self.check_connected(names, "enable servo")
        stepper_enable = self.printer.lookup_object('stepper_enable')
        need = [n for n in self._servo_names(names)
                if not stepper_enable.lookup_enable(n).is_motor_enabled()]
        if not need:
            return False
        # set_motors_enable() also waits enable_delay
        stepper_enable.set_motors_enable(need, True)
        return True
    def _handle_home_rails_begin(self, homing_state, rails):
        names = set(s.get_name() for rail in rails
                    for s in rail.get_steppers())
        self.check_connected(names, "home")
        if not self.auto_enable:
            return
        self.ensure_enabled(names)
    def get_status(self, eventtime):
        servos = {s.get_name(): s.get_last_status() for s in self.servos}
        return {'master': self.master_status, 'servos': servos,
                'drive_counters': self.drive_counters,
                'last_error': self.last_error,
                'connected': bool(self.connected),
                'missing_servos': self.missing,
                'offline': self.offline_info,
                'warning': self.offline_message}
    cmd_ETHERCAT_STATUS_help = "Report EtherCAT master and servo status"
    def cmd_ETHERCAT_STATUS(self, gcmd):
        if self.mcu is None:
            raise gcmd.error("EtherCAT not configured: %s" % (
                self.last_error or "see klippy.log",))
        if self.mcu.is_fileoutput():
            return
        self._query_master()
        m = self.master_status
        lines = ["EtherCAT %s: state=%s slaves=%d realtime=%s cycles=%d"
                 " latency max=%dus last=%dus lost_frames=%d dc_error=%dns"
                 % (self.interface, m['state'], m['slaves'], m['realtime'],
                    m['cycles'], m['max_latency_us'], m['last_latency_us'],
                    m['wkc_errors'], m['dc_error_ns'])]
        timing = self.timing_summary()
        if timing:
            lines.append(timing)
        if m['state'] == 'offline':
            self._check_connection()
            lines.append(self.offline_message or "EtherCAT bus offline")
        if self.drive_counter_interval or gcmd.get_int('DRIVE', 0):
            self.read_drive_counters()
        for s in self.servos:
            st = s.query_status()
            lines.append(
                "%s (slave %d): %s enabled=%s statusword=0x%04x"
                " error=0x%04x position=%d following_error=%d (%.4fmm)"
                " torque=%.1f%% inputs=0x%08x" % (
                    s.get_name(), st['slave'], st['state'], st['enabled'],
                    st['statusword'], st['error_code'], st['position'],
                    st['following_error'], st['following_error_mm'],
                    st['torque'], st['digital_inputs']))
            dc = self.drive_counters.get(s.get_name(), {})
            if 'sm_event_missed' in dc:
                lines.append(
                    "  drive counters: SM-Event Missed (1C32h:0B)=%d Cycle"
                    " Time Too Small (1C32h:0C)=%d" % (
                        dc['sm_event_missed'], dc['cycle_time_too_small']))
        if self.last_error:
            lines.append("Last error: %s" % (self.last_error,))
        gcmd.respond_info("\n".join(lines))
    cmd_ETHERCAT_ENABLE_help = "Enable EtherCAT servos and wait until ready"
    def cmd_ETHERCAT_ENABLE(self, gcmd):
        name = gcmd.get('STEPPER', None)
        names = None if name is None else [name]
        if name is not None and not self._servo_names(names):
            raise gcmd.error("Unknown EtherCAT servo '%s'" % (name,))
        self.ensure_enabled(names)
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()
        if self.mcu.is_fileoutput():
            return
        for s in self.servos:
            if names is not None and s.get_name() not in names:
                continue
            st = s.query_status()
            if not st['enabled']:
                raise gcmd.error("Servo %s not enabled (state=%s error=0x%04x)"
                                 % (s.get_name(), st['state'],
                                    st['error_code']))
        gcmd.respond_info("EtherCAT servos enabled")
    cmd_ETHERCAT_RESET_STATS_help = "Reset EtherCAT latency statistics"
    def cmd_ETHERCAT_RESET_STATS(self, gcmd):
        self.reset_stats()
    cmd_ETHERCAT_SIM_FAULT_help = "Inject a fault in a simulated servo"
    def cmd_ETHERCAT_SIM_FAULT(self, gcmd):
        if self.interface != 'sim' and not self.sim_slaves:
            raise gcmd.error("ETHERCAT_SIM_FAULT requires simulated servos")
        slave = gcmd.get_int('SLAVE', 1, minval=1, maxval=8) - 1
        try:
            code = int(gcmd.get('CODE', '0x7500'), 0)
        except ValueError:
            raise gcmd.error("Invalid CODE")
        if not 0 < code <= 0xffff:
            raise gcmd.error("Invalid CODE")
        cmd = self.mcu.lookup_command("ecat_sim_fault slave=%c error_code=%hu")
        cmd.send([slave, code])

    cmd_ETHERCAT_SIM_POWER_help = "Switch a simulated servo drive off / on"
    def cmd_ETHERCAT_SIM_POWER(self, gcmd):
        if self.interface != 'sim' and not self.sim_slaves:
            raise gcmd.error("ETHERCAT_SIM_POWER requires simulated servos")
        slave = gcmd.get_int('SLAVE', 1, minval=1, maxval=8) - 1
        on = gcmd.get_int('ON', 0, minval=0, maxval=1)
        cmd = self.mcu.lookup_command("ecat_sim_power slave=%c on=%c")
        cmd.send([slave, on])

def load_config(config):
    return PrinterEtherCAT(config)
