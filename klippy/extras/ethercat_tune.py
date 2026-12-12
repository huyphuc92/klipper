# Drive parameter access (SDO) and servo gain tuning for EtherCAT servos
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Loaded by [ethercat] (klippy/extras/ethercat.py).  Provides:
#   ETHERCAT_SDO_READ / ETHERCAT_SDO_WRITE / ETHERCAT_SDO_SAVE
#     Read and write drive objects (CoE SDO) while Klipper is running.
#   ETHERCAT_TUNE
#     Estimate the load inertia with the drive's own load characteristic
#     estimation, then raise the servo gains step by step while Klipper
#     moves the axis back and forth, measure following error / torque and
#     stop at the first sign of vibration.  See docs/EtherCAT_Tuning.md.
#
# The object indexes below are those of the Omron 1S series
# (R88D-1SNxxx-ECT, manual I586).  Other drives need other tables.
import logging, math, os, time

STORE_SIGNATURE = 0x65766173    # "save" written to 1010h:01
RESTORE_SIGNATURE = 0x64616f6c  # "load" written to 1011h:01

# Objects that are never written with ETHERCAT_SDO_WRITE: they are owned
# by the EtherCAT master (PDO mapping, mode of operation, cyclic data).
def _blocked(index, sub):
    if index in (0x6040, 0x6060, 0x607A, 0x60C2, 0x1C12, 0x1C13, 0x1C32,
                 0x1C33):
        return "owned by the EtherCAT master"
    if 0x1600 <= index <= 0x17FF or 0x1A00 <= index <= 0x1BFF:
        return "PDO mapping is fixed (1701h/1B01h)"
    if index == 0x1010:
        return "use ETHERCAT_SDO_SAVE"
    return None

# Objects that change the meaning of positions seen by Klipper or the
# drive's whole configuration - only written with FORCE=1
def _needs_force(index, sub):
    if index == 0x6091 or (index == 0x3001 and sub in (5, 6)):
        return "electronic gear (Klipper assumes 1:1, see encoder_resolution)"
    if index in (0x607E, 0x608F):
        return "polarity / encoder resolution"
    if index == 0x3000 and sub == 1:
        return "motor rotation direction"
    if index == 0x1011:
        return "restores factory defaults"
    return None

# Objects that only take effect after the drive is power cycled
RESTART_OBJECTS = {0x2200: "Communications Error Setting"}

def parse_hex(gcmd, name, default=None, maxval=0xffff):
    val = gcmd.get(name, default)
    if val is None:
        raise gcmd.error("Missing %s" % (name,))
    txt = str(val).strip().lower()
    if txt.endswith('h'):
        txt = txt[:-1]
    try:
        v = int(txt, 16)
    except ValueError:
        raise gcmd.error("Invalid %s '%s' (hex expected, eg 2200 or 0x2200)"
                         % (name, val))
    if not 0 <= v <= maxval:
        raise gcmd.error("%s out of range" % (name,))
    return v

def to_signed(value, size):
    bits = 8 * size
    if value & (1 << (bits - 1)):
        return value - (1 << bits)
    return value

class EtherCATSDOCommands:
    def __init__(self, config, ecat):
        self.ecat = ecat
        self.printer = printer = config.get_printer()
        gcode = printer.lookup_object('gcode')
        # Read only commands also work after a shutdown (diagnostics)
        gcode.register_command("ETHERCAT_SDO_READ", self.cmd_SDO_READ,
                               when_not_ready=True,
                               desc=self.cmd_SDO_READ_help)
        gcode.register_command("ETHERCAT_SDO_WRITE", self.cmd_SDO_WRITE,
                               desc=self.cmd_SDO_WRITE_help)
        gcode.register_command("ETHERCAT_SDO_SAVE", self.cmd_SDO_SAVE,
                               desc=self.cmd_SDO_SAVE_help)
        gcode.register_command("ETHERCAT_DIAG_HISTORY",
                               self.cmd_DIAG_HISTORY, when_not_ready=True,
                               desc=self.cmd_DIAG_HISTORY_help)
        gcode.register_command("ETHERCAT_ESC_COUNTERS",
                               self.cmd_ESC_COUNTERS, when_not_ready=True,
                               desc=self.cmd_ESC_COUNTERS_help)
    def get_slave(self, gcmd):
        name = gcmd.get('STEPPER', None)
        if name is not None:
            servo = self.ecat.lookup_servo(name)
            if servo is None:
                raise gcmd.error("Unknown EtherCAT servo '%s'" % (name,))
            return servo.get_slave(), servo
        slave = gcmd.get_int('SLAVE', None, minval=1, maxval=8)
        if slave is None:
            raise gcmd.error("Specify STEPPER=<name> or SLAVE=<n>")
        for s in self.ecat.servos:
            if s.get_slave() == slave - 1:
                return slave - 1, s
        return slave - 1, None
    def read(self, slave, index, sub, timeout=1.):
        return self.ecat.sdo_transfer(slave, index, sub, timeout=timeout)
    def write(self, slave, index, sub, value, size, timeout=1.):
        self.ecat.sdo_transfer(slave, index, sub, write=True, value=value,
                               size=size, timeout=timeout)
    def _sdo(self, gcmd, func, *args, **kw):
        from .ethercat import SDOError
        try:
            return func(*args, **kw)
        except SDOError as e:
            raise gcmd.error(str(e))
    cmd_SDO_READ_help = "Read a drive object (SDO): INDEX=<hex> SUB=<hex>"
    def cmd_SDO_READ(self, gcmd):
        slave, servo = self.get_slave(gcmd)
        index = parse_hex(gcmd, 'INDEX')
        sub = parse_hex(gcmd, 'SUB', '0', 0xff)
        value, size = self._sdo(gcmd, self.read, slave, index, sub)
        gcmd.respond_info("slave %d %04Xh:%02X = %d (signed %d, 0x%0*X)"
                          " size=%d" % (slave + 1, index, sub, value,
                                        to_signed(value, size), size * 2,
                                        value, size))
    cmd_SDO_WRITE_help = ("Write a drive object (SDO): INDEX=<hex> SUB=<hex>"
                          " VALUE=<n>")
    def cmd_SDO_WRITE(self, gcmd):
        slave, servo = self.get_slave(gcmd)
        index = parse_hex(gcmd, 'INDEX')
        sub = parse_hex(gcmd, 'SUB', '0', 0xff)
        try:
            value = int(gcmd.get('VALUE'), 0)
        except ValueError:
            raise gcmd.error("Invalid VALUE (decimal or 0x hex)")
        reason = _blocked(index, sub)
        if reason:
            raise gcmd.error("Writing %04Xh is not allowed: %s"
                             % (index, reason))
        reason = _needs_force(index, sub)
        if reason and not gcmd.get_int('FORCE', 0):
            raise gcmd.error("%04Xh:%02X changes %s - add FORCE=1 if you are"
                             " sure" % (index, sub, reason))
        # Changing parameters during a move is allowed by the drive but
        # makes the result hard to judge - wait for the queue to drain
        self.printer.lookup_object('toolhead').wait_moves()
        old, size = self._sdo(gcmd, self.read, slave, index, sub)
        size = gcmd.get_int('SIZE', size, minval=1, maxval=4)
        lo, hi = -(1 << (8 * size - 1)), (1 << (8 * size)) - 1
        if not lo <= value <= hi:
            raise gcmd.error("VALUE does not fit in %d byte(s)" % (size,))
        self._sdo(gcmd, self.write, slave, index, sub, value, size)
        new, nsize = self._sdo(gcmd, self.read, slave, index, sub)
        msg = ("slave %d %04Xh:%02X: %d -> %d (read back %d)"
               % (slave + 1, index, sub, to_signed(old, size),
                  value, to_signed(new, nsize)))
        logging.info("EtherCAT SDO write: %s", msg)
        if (new & ((1 << (8 * nsize)) - 1)) != (value & ((1 << (8 * size))
                                                         - 1)):
            msg += "\nWARNING: read back value differs"
        msg += ("\nNot saved: the drive forgets it at power off unless"
                " ETHERCAT_SDO_SAVE is run")
        if index in RESTART_OBJECTS:
            msg += ("\n%04Xh (%s) only takes effect after"
                    " ETHERCAT_SDO_SAVE and a drive power cycle"
                    % (index, RESTART_OBJECTS[index]))
        gcmd.respond_info(msg)
    cmd_SDO_SAVE_help = "Store drive parameters to its non-volatile memory"
    def cmd_SDO_SAVE(self, gcmd):
        slave, servo = self.get_slave(gcmd)
        self.printer.lookup_object('toolhead').wait_moves()
        if servo is not None:
            st = servo.query_status()
            if st.get('enabled'):
                raise gcmd.error("Disable the servo first (M84 or"
                                 " SET_STEPPER_ENABLE STEPPER=%s ENABLE=0)"
                                 % (servo.get_name(),))
        self._sdo(gcmd, self.write, slave, 0x1010, 0x01, STORE_SIGNATURE, 4,
                  timeout=10.)
        logging.info("EtherCAT: parameters of slave %d stored", slave + 1)
        gcmd.respond_info("slave %d: parameters stored (1010h:01 = save)"
                          % (slave + 1,))
    cmd_DIAG_HISTORY_help = "Show the drive's diagnosis history (10F3h)"
    def cmd_DIAG_HISTORY(self, gcmd):
        slave, servo = self.get_slave(gcmd)
        count = gcmd.get_int('COUNT', 10, minval=1, maxval=50)
        rd = lambda sub: self._sdo(gcmd, self.read, slave, 0x10F3, sub)[0]
        max_msgs = rd(0x01)
        newest = rd(0x02)
        acked = rd(0x03)
        avail = rd(0x04)
        lines = ["slave %d diagnosis history (10F3h): max messages=%d newest"
                 " sub=%02X acknowledged sub=%02X new messages=%d"
                 % (slave + 1, max_msgs, newest, acked, avail)]
        if not 6 <= newest < 6 + max_msgs:
            lines.append("no messages")
            gcmd.respond_info("\n".join(lines))
            return
        from .ethercat import SDOError
        sub = newest
        shown = 0
        for i in range(min(count, max_msgs)):
            try:
                data = self.ecat.sdo_read_bytes(slave, 0x10F3, sub)
            except SDOError as e:
                lines.append("  %02X: %s" % (sub, e))
                break
            if any(data):
                lines.append("  %02X: %s" % (sub, format_diag_message(data)))
                shown += 1
            sub = sub - 1 if sub > 6 else 6 + max_msgs - 1
        if not shown:
            lines.append("  (all messages empty)")
        gcmd.respond_info("\n".join(lines))
    cmd_ESC_COUNTERS_help = "Show the EtherCAT chip error counters of a slave"
    def cmd_ESC_COUNTERS(self, gcmd):
        slave, servo = self.get_slave(gcmd)
        regs = self._sdo(gcmd, self.ecat.esc_read, slave, 0x0300, 0x14)
        wd = self._sdo(gcmd, self.ecat.esc_read, slave, 0x0440, 4)
        gcmd.respond_info(format_esc_counters(slave, regs, wd))


def format_diag_message(data):
    # ETG.1020 diagnosis message: DiagCode (U32), Flags (U16), TextID
    # (U16), TimeStamp (U64, ns), parameters
    if len(data) < 16:
        return "short message: " + ''.join('%02x' % (b,) for b in data)
    le = lambda b: sum(v << (8 * i) for i, v in enumerate(b))
    code, flags, text_id, ts = (le(data[0:4]), le(data[4:6]), le(data[6:8]),
                                le(data[8:16]))
    kind = {0: 'info', 1: 'warning', 2: 'error'}.get(flags & 0xf, 'type%d'
                                                     % (flags & 0xf,))
    params = ''.join('%02x' % (b,) for b in data[16:])
    return ("%s code=0x%08X text_id=0x%04X time=%.3fs flags=0x%04X"
            " params=%s" % (kind, code, text_id, ts * 1e-9, flags, params))

ESC_PORTS = 4
def format_esc_counters(slave, regs, wd):
    # ESC registers 0300h-0313h and 0440h-0443h (ETG.1000.4 / ET1100):
    # 0300h+2p invalid frame, 0301h+2p RX error, 0308h+p forwarded RX
    # error, 030Ch processing unit error, 030Dh PDI error, 0310h+p lost
    # link; 0442h process data watchdog counter, 0443h PDI watchdog counter
    lines = ["slave %d ESC error counters (read only, cleared by the drive"
             " at power up):" % (slave + 1,)]
    for p in range(ESC_PORTS):
        lines.append("  port %d: invalid frames=%d rx errors=%d forwarded rx"
                     " errors=%d lost link=%d" % (
                         p, regs[2 * p], regs[2 * p + 1], regs[8 + p],
                         regs[16 + p]))
    lines.append("  processing unit errors=%d PDI errors=%d" % (
        regs[0x0C], regs[0x0D]))
    lines.append("  watchdog: process data counter=%d PDI counter=%d"
                 " (status 0440h=0x%04x)" % (wd[2], wd[3],
                                             wd[0] | (wd[1] << 8)))
    return "\n".join(lines)


######################################################################
# Gain tuning
######################################################################

# Omron 1S gain objects.  Both gain sets are written with the same value
# so that gain switching (3212h) does not matter during the test.
GAIN_OBJECTS = [
    # key, objects, unit
    ('kp', [(0x3213, 1), (0x3214, 1)]),     # position P gain (0.1 Hz)
    ('kv', [(0x3223, 1), (0x3224, 1)]),     # velocity P gain (0.1 Hz)
    ('ki', [(0x3223, 2), (0x3224, 2)]),     # velocity I gain (0.1 Hz)
    ('tf', [(0x3233, 2), (0x3234, 2)]),     # torque filter cutoff (0.1 Hz)
]
GAIN_LIMITS = {'kp': (1, 5000), 'kv': (1, 32767), 'ki': (0, 32767),
               'tf': (10, 50000)}
OBJ_INERTIA = (0x3001, 0x01)           # inertia ratio (%)
OBJ_INERTIA_DISPLAY = (0x3001, 0x81)
OBJ_EST_INERTIA = (0x3B80, 0x01)       # 1 = update inertia from estimation
OBJ_EST_SENSITIVITY = (0x3B80, 0x06)   # 2 = estimate immediately

# Velocity loop bandwidth levels (Hz) - roughly the steps of a "rigidity"
# setting on most servo drives
KV_LEVELS = [8, 10, 12, 15, 18, 22, 27, 33, 39, 47, 56, 68, 82, 100, 120,
             150, 180]

# The drive's load estimation needs >= 100 r/min and >= 2000 r/min/s
EST_MIN_RPM = 100.
EST_MIN_ACCEL_RPM_S = 2000.

class TuneAbort(Exception):
    pass

class EtherCATTuner:
    def __init__(self, config, ecat):
        self.ecat = ecat
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.sdo = None
        gcode = printer.lookup_object('gcode')
        gcode.register_command("ETHERCAT_TUNE", self.cmd_ETHERCAT_TUNE,
                               desc=self.cmd_ETHERCAT_TUNE_help)
    # SDO helpers
    def _read(self, slave, obj):
        return self.ecat.sdo_transfer(slave, obj[0], obj[1])[0]
    def _read_signed(self, slave, obj):
        v, size = self.ecat.sdo_transfer(slave, obj[0], obj[1])
        return to_signed(v, size)
    def _write(self, slave, obj, value, size=4):
        self.ecat.sdo_transfer(slave, obj[0], obj[1], write=True,
                               value=value, size=size)
    def _read_gains(self, slave):
        return {key: self._read_signed(slave, objs[0])
                for key, objs in GAIN_OBJECTS}
    def _write_gains(self, slave, gains):
        for key, objs in GAIN_OBJECTS:
            for obj in objs:
                self._write(slave, obj, gains[key])
    def _gains_for_level(self, kv_hz, base):
        # Scale every gain with the velocity gain, keeping the drive's
        # present ratios (position gain, integral gain, torque filter)
        kv0 = max(base['kv'], 1)
        kv = int(round(kv_hz * 10.))
        res = {'kv': kv}
        for key in ('kp', 'ki', 'tf'):
            res[key] = int(round(base[key] * kv / float(kv0)))
        # Keep a sane structure even if the starting point was odd
        res['kp'] = min(res['kp'], kv // 2)
        res['tf'] = max(res['tf'], 4 * kv)
        for key, (lo, hi) in GAIN_LIMITS.items():
            res[key] = max(lo, min(hi, res[key]))
        return res
    # Motion helpers
    def _check_fault(self, servo):
        st = servo.query_status()
        if not st.get('enabled') or st.get('state') != 'operation enabled':
            raise TuneAbort("servo %s not operating (state=%s error=0x%04x)"
                            % (servo.get_name(), st.get('state'),
                               st.get('error_code', 0)))
        if self.printer.is_shutdown():
            raise TuneAbort("printer shutdown")
    def _run_pattern(self, servo, axis, p0, p1, speed, cycles):
        toolhead = self.printer.lookup_object('toolhead')
        servo.query_stats()     # start a new window
        for i in range(cycles):
            coord = [None] * 3
            coord[axis] = p1
            toolhead.manual_move(coord, speed)
            coord[axis] = p0
            toolhead.manual_move(coord, speed)
        toolhead.wait_moves()
        moving = servo.query_stats()
        # Standstill window: the drive should be quiet now
        self.reactor.pause(self.reactor.monotonic() + self.settle_time)
        servo.query_stats()
        self.reactor.pause(self.reactor.monotonic() + self.still_time)
        still = servo.query_stats()
        self._check_fault(servo)
        return moving, still
    def _is_vibrating(self, still, ref):
        # Absolute thresholds, raised by at most 50% when the machine is
        # already a little noisy with the start gains
        reasons = []
        tq_lim = self.osc_torque + 0.5 * min(ref['torque_std'],
                                             self.osc_torque)
        if still['torque_std'] > tq_lim:
            reasons.append("torque ripple %.2f%% > %.2f%%"
                           % (still['torque_std'], tq_lim))
        fe_lim = self.osc_ferr + 0.5 * min(ref['ferr_p2p'], self.osc_ferr)
        if still['ferr_p2p'] > fe_lim:
            reasons.append("standstill following error %.4fmm > %.4fmm"
                           % (still['ferr_p2p'], fe_lim))
        return reasons
    # Inertia estimation with the drive's load characteristic estimation
    def _estimate_inertia(self, gcmd, slave, servo, pattern, max_rounds):
        old_est = self._read(slave, OBJ_EST_INERTIA)
        old_sens = self._read(slave, OBJ_EST_SENSITIVITY)
        start = self._read_signed(slave, OBJ_INERTIA)
        gcmd.respond_info("Inertia ratio before: %d%%. Estimating..."
                          % (start,))
        self._write(slave, OBJ_EST_SENSITIVITY, 2)
        self._write(slave, OBJ_EST_INERTIA, 1)
        history = []
        try:
            for i in range(max_rounds):
                self._run_pattern(servo, *pattern)
                est = self._read_signed(slave, OBJ_INERTIA_DISPLAY)
                history.append(est)
                gcmd.respond_info("  round %d: inertia ratio %d%%"
                                  % (i + 1, est))
                if len(history) >= 3:
                    a, b = history[-2], history[-1]
                    if abs(b - a) <= max(3., 0.03 * abs(b)):
                        break
        finally:
            self._write(slave, OBJ_EST_INERTIA, old_est)
            self._write(slave, OBJ_EST_SENSITIVITY, old_sens)
        result = history[-1]
        if len(history) >= 2 and abs(history[-1] - history[-2]) > max(
                3., 0.03 * abs(history[-1])):
            gcmd.respond_info("WARNING: inertia estimate did not settle"
                              " (%s)" % (history,))
        self._write(slave, OBJ_INERTIA, result)
        return start, result
    cmd_ETHERCAT_TUNE_help = "Tune the gains of an EtherCAT servo axis"
    def cmd_ETHERCAT_TUNE(self, gcmd):
        if self.ecat.mcu.is_fileoutput():
            return
        from .ethercat import SDOError
        axis_name = gcmd.get('AXIS').lower()
        if axis_name not in 'xyz' or len(axis_name) != 1:
            raise gcmd.error("AXIS must be X, Y or Z")
        axis = 'xyz'.index(axis_name)
        name = gcmd.get('STEPPER', 'stepper_' + axis_name)
        servo = self.ecat.lookup_servo(name)
        if servo is None:
            raise gcmd.error("Unknown EtherCAT servo '%s'" % (name,))
        slave = servo.get_slave()
        toolhead = self.printer.lookup_object('toolhead')
        kin_status = toolhead.get_kinematics().get_status(
            self.reactor.monotonic())
        if axis_name not in kin_status.get('homed_axes', ''):
            raise gcmd.error("Home axis %s first" % (axis_name.upper(),))
        distance = gcmd.get_float('DISTANCE', 20., above=1.)
        speed = gcmd.get_float('SPEED', 50., above=1.)
        accel = gcmd.get_float('ACCEL', 3000., above=10.)
        cycles = gcmd.get_int('CYCLES', 2, minval=1, maxval=20)
        self.settle_time = gcmd.get_float('SETTLE', 0.3, minval=0.)
        self.still_time = gcmd.get_float('STILL', 0.5, minval=0.1)
        self.osc_torque = gcmd.get_float('OSC_TORQUE', 2.0, above=0.)
        self.osc_ferr = gcmd.get_float('OSC_FERR', 0.005, above=0.)
        margin = gcmd.get_int('MARGIN', 1, minval=0, maxval=5)
        max_kv = gcmd.get_float('MAX_KV', 150., above=1.)
        min_kv = gcmd.get_float('MIN_KV', None, above=1.)
        estimate = gcmd.get_int('INERTIA', 1, minval=0, maxval=1)
        apply_result = gcmd.get_int('APPLY', 1, minval=0, maxval=1)
        # Test range: from the present position towards the axis center
        pos = toolhead.get_position()
        p0 = pos[axis]
        amin = kin_status['axis_minimum'][axis]
        amax = kin_status['axis_maximum'][axis]
        if p0 + distance <= amax:
            p1 = p0 + distance
        elif p0 - distance >= amin:
            p1 = p0 - distance
        else:
            raise gcmd.error("DISTANCE does not fit inside the axis limits")
        rd = servo.get_rotation_distance()[0]
        rpm = speed / rd * 60.
        acc_rpm_s = accel / rd * 60.
        if estimate and (rpm < EST_MIN_RPM or acc_rpm_s < EST_MIN_ACCEL_RPM_S):
            gcmd.respond_info(
                "WARNING: %.0f r/min, %.0f r/min/s is below what the drive's"
                " load estimation needs (%.0f r/min, %.0f r/min/s)"
                % (rpm, acc_rpm_s, EST_MIN_RPM, EST_MIN_ACCEL_RPM_S))
        self.ecat.ensure_enabled([name])
        toolhead.wait_moves()
        self._check_fault(servo)
        try:
            base = self._read_gains(slave)
        except SDOError as e:
            raise gcmd.error("Unable to read the drive gains: %s" % (e,))
        base_inertia = None
        # Limit acceleration for the test, restore it afterwards
        sysv = toolhead.get_status(self.reactor.monotonic())
        old_accel = sysv['max_accel']
        toolhead.set_max_velocities(None, accel, None, None)
        pattern = (axis, p0, p1, speed, cycles)
        rows = []
        result = None
        success = False
        try:
            gcmd.respond_info(
                "ETHERCAT_TUNE %s (slave %d): %.1fmm <-> %.1fmm at %.0fmm/s"
                " %.0fmm/s^2 (%.0f r/min)\nStart gains: Kp=%.1fHz Kv=%.1fHz"
                " Ki=%.1fHz Tf=%.1fHz" % (
                    name, slave + 1, p0, p1, speed, accel, rpm,
                    base['kp'] * .1, base['kv'] * .1, base['ki'] * .1,
                    base['tf'] * .1))
            if estimate:
                base_inertia, inertia = self._estimate_inertia(
                    gcmd, slave, servo, pattern, 10)
                gcmd.respond_info("Inertia ratio: %d%% -> %d%%"
                                  % (base_inertia, inertia))
            else:
                inertia = self._read_signed(slave, OBJ_INERTIA)
            # Reference: present gains
            moving, still = self._run_pattern(servo, *pattern)
            ref = still
            reasons = self._is_vibrating(still, {'torque_std': 0.,
                                                 'ferr_p2p': 0.})
            rows.append(self._row('start', base, inertia, moving, still,
                                  reasons))
            gcmd.respond_info(
                "Start gains: following error rms %.4fmm peak %.4fmm,"
                " standstill torque ripple %.2f%%" % (
                    moving['ferr_rms'], moving['ferr_peak'],
                    still['torque_std']))
            if reasons:
                gcmd.respond_info("WARNING: already vibrating with the start"
                                  " gains (%s)" % ("; ".join(reasons),))
            # Sweep
            start_kv = min_kv if min_kv is not None else max(
                KV_LEVELS[0], base['kv'] * 0.1 * 0.5)
            levels = [kv for kv in KV_LEVELS if start_kv <= kv <= max_kv]
            stable = []
            vibration = False
            for kv in levels:
                gains = self._gains_for_level(kv, base)
                self._write_gains(slave, gains)
                moving, still = self._run_pattern(servo, *pattern)
                reasons = self._is_vibrating(still, ref)
                rows.append(self._row('%gHz' % kv, gains, inertia, moving,
                                      still, reasons))
                gcmd.respond_info(
                    "Kv=%5.1fHz Kp=%5.1fHz: following error rms %.4fmm peak"
                    " %.4fmm, standstill torque ripple %.2f%%%s" % (
                        gains['kv'] * .1, gains['kp'] * .1,
                        moving['ferr_rms'], moving['ferr_peak'],
                        still['torque_std'],
                        (" -> VIBRATION (%s)" % "; ".join(reasons))
                        if reasons else ""))
                if reasons:
                    vibration = True
                    break
                stable.append((kv, gains, moving))
            if not vibration and stable:
                # MAX_KV reached without vibration - no margin needed
                result = stable[-1][1]
            elif len(stable) > margin:
                result = stable[-1 - margin][1]
            success = True
        except (SDOError, TuneAbort) as e:
            raise gcmd.error("ETHERCAT_TUNE aborted: %s" % (e,))
        finally:
            toolhead.set_max_velocities(None, old_accel, None, None)
            final = result if (success and apply_result
                               and result is not None) else base
            if not self.printer.is_shutdown():
                try:
                    toolhead.wait_moves()
                    self._write_gains(slave, final)
                    if not success and base_inertia is not None:
                        self._write(slave, OBJ_INERTIA, base_inertia)
                except Exception:
                    logging.exception("ETHERCAT_TUNE: unable to restore"
                                      " gains")
            csv = self._write_csv(name, rows)
        if result is None:
            gcmd.respond_info(
                "No stable level above the start (vibration at the first"
                " step). Gains restored. Report: %s" % (csv,))
            return
        if vibration:
            how = "%d level(s) below the first vibration" % (margin,)
        else:
            how = "no vibration up to MAX_KV=%g" % (max_kv,)
        msg = ("Recommended (%s): Kp=%.1fHz Kv=%.1fHz Ki=%.1fHz Tf=%.1fHz,"
               " inertia ratio %d%%"
               % (how, result['kp'] * .1, result['kv'] * .1,
                  result['ki'] * .1, result['tf'] * .1, inertia))
        if apply_result:
            msg += ("\nApplied to the drive (not saved). Check a print, then"
                    " run M84 and ETHERCAT_SDO_SAVE STEPPER=%s" % (name,))
        else:
            msg += "\nAPPLY=0: start gains restored"
        msg += "\nReport: %s" % (csv,)
        gcmd.respond_info(msg)
    def _row(self, label, gains, inertia, moving, still, reasons):
        return [label, inertia, gains['kp'], gains['kv'], gains['ki'],
                gains['tf'], '%.5f' % moving['ferr_rms'],
                '%.5f' % moving['ferr_peak'], '%.2f' % moving['torque_rms'],
                '%.2f' % moving['torque_max'], '%.5f' % still['ferr_p2p'],
                '%.3f' % still['torque_std'], moving['count'],
                ';'.join(reasons)]
    def _write_csv(self, name, rows):
        log_dir = self.ecat.logger.log_dir or os.path.expanduser(
            '~/printer_data/logs')
        fname = os.path.join(log_dir, "ecat_tune_%s_%s.csv" % (
            name, time.strftime("%Y%m%d_%H%M%S")))
        try:
            if not os.path.isdir(log_dir):
                os.makedirs(log_dir)
            with open(fname, 'w') as f:
                f.write("level,inertia_ratio_pct,kp_0.1hz,kv_0.1hz,ki_0.1hz,"
                        "tf_0.1hz,move_ferr_rms_mm,move_ferr_peak_mm,"
                        "move_torque_rms_pct,move_torque_max_pct,"
                        "still_ferr_p2p_mm,still_torque_std_pct,samples,"
                        "vibration\n")
                for r in rows:
                    f.write(','.join(str(v) for v in r) + '\n')
        except (IOError, OSError):
            logging.exception("ETHERCAT_TUNE: unable to write %s", fname)
            return "(not written)"
        return fname
