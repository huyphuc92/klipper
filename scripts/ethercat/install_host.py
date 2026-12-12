#!/usr/bin/env python3
# Install the EtherCAT host module into an existing klippy tree
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Some boards (eg, Mellow Fly C5 with FlyOS) ship their own klippy that is
# not a git checkout.  This script copies klippy/extras/ethercat*.py into
# that tree and applies the two small edits it needs to stepper.py and
# extras/stepper_enable.py.  Original files are kept as *.orig-ethercat.
#
#   python3 scripts/ethercat/install_host.py /root/klipper/klippy
#   python3 scripts/ethercat/install_host.py /root/klipper/klippy --revert
import sys, os, shutil, argparse

SRC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       '..', '..', 'klippy')
BACKUP = '.orig-ethercat'
MARKER = 'ethercat'

# Original lines longer than 80 characters
MAXERR_LINE = ("        max_error_ticks = self._mcu.seconds_to_clock("
               "MAX_STEPCOMPRESS_ERROR)\n")
ENABLE_LINE = ("        enable = setup_enable_pin(self.printer, "
               "config.get('enable_pin', None))\n")

STEPPER_EDITS = [
    # Split the command setup so that MCU_EtherCATStepper can reuse it
    ("""                                      invert_step, step_pulse_ticks))
        self._mcu.add_config_cmd("reset_step_clock oid=%d clock=0"
""", """                                      invert_step, step_pulse_ticks))
        self._setup_step_commands()
    def _setup_step_commands(self):
        self._mcu.add_config_cmd("reset_step_clock oid=%d clock=0"
"""),
    # Command tags are passed to stepcompress as signed 32bit values
    (MAXERR_LINE + """        ffi_main, ffi_lib = chelper.get_ffi()""",
     MAXERR_LINE
     + "        # Command tags are 32bit values - stepcompress expects them"
     + " signed\n"
     + """        step_cmd_tag = (step_cmd_tag ^ 0x80000000) - 0x80000000
        dir_cmd_tag = (dir_cmd_tag ^ 0x80000000) - 0x80000000
        ffi_main, ffi_lib = chelper.get_ffi()"""),
    # Servo steppers are created by the ethercat module
    ("""    printer = config.get_printer()
    # Stepper definition
    ppins = printer.lookup_object('pins')""",
     """    printer = config.get_printer()
    if config.get('ethercat_servo', None) is not None:
        # Servo drive on an EtherCAT bus (see klippy/extras/ethercat.py)
        ethercat = printer.load_object(config, 'ethercat')
        mcu_stepper = ethercat.setup_servo_stepper(config, units_in_radians)
        for mname in ['stepper_enable', 'force_move', 'motion_report']:
            m = printer.load_object(config, mname)
            m.register_stepper(config, mcu_stepper)
        return mcu_stepper
    # Stepper definition
    ppins = printer.lookup_object('pins')"""),
]

ENABLE_EDITS = [
    ("""        self.enable_count = enable_count
        self.is_dedicated = True
""", """        self.enable_count = enable_count
        self.is_dedicated = True
        # Time the driver needs after enable before it accepts motion
        self.enable_delay = 0.
"""),
    (ENABLE_LINE, """        if hasattr(mcu_stepper, 'setup_enable_line'):
            # Drive with its own enable mechanism (eg, EtherCAT servo)
            enable = mcu_stepper.setup_enable_line()
        else:
            enable = setup_enable_pin(self.printer,
                                      config.get('enable_pin', None))
"""),
    ("""        print_time = None
        did_change = False
        for stepper_name in stepper_names:""",
     """        print_time = None
        did_change = False
        enable_delay = 0.
        for stepper_name in stepper_names:"""),
    ("""            if enable:
                el.motor_enable(print_time)
            else:""", """            if enable:
                el.motor_enable(print_time)
                enable_delay = max(enable_delay, el.enable.enable_delay)
            else:"""),
    ("""        if did_change and not enable:
            toolhead.dwell(DISABLE_STALL_TIME)
""", """        if did_change and not enable:
            toolhead.dwell(DISABLE_STALL_TIME)
        # Wait for drivers that need time to become ready (eg, servos)
        if enable_delay:
            toolhead.dwell(enable_delay)
"""),
]

def patch_file(path, edits, dry_run):
    data = open(path).read()
    if 'ethercat' in data or 'EtherCAT' in data:
        print("  %s: already patched" % (path,))
        return True
    for old, new in edits:
        if data.count(old) != 1:
            print("  %s: unable to find expected code:\n%s" % (path, old))
            return False
        data = data.replace(old, new)
    if not dry_run:
        if not os.path.exists(path + BACKUP):
            shutil.copy2(path, path + BACKUP)
        open(path, 'w').write(data)
    print("  %s: %s" % (path, "ok (dry run)" if dry_run else "patched"))
    return True

EXTRA_FILES = ['ethercat.py', 'ethercat_sim.py', 'ethercat_tune.py']

def revert(klippy):
    for rel in ['stepper.py', 'extras/stepper_enable.py']:
        path = os.path.join(klippy, rel)
        if os.path.exists(path + BACKUP):
            shutil.move(path + BACKUP, path)
            print("  restored %s" % (path,))
    for name in EXTRA_FILES:
        path = os.path.join(klippy, 'extras', name)
        if os.path.exists(path):
            os.remove(path)
            print("  removed %s" % (path,))

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('klippy', help="klippy directory (eg /root/klipper/klippy)")
    p.add_argument('--revert', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    klippy = args.klippy
    if not os.path.exists(os.path.join(klippy, 'klippy.py')):
        sys.exit("%s does not look like a klippy directory" % (klippy,))
    if args.revert:
        revert(klippy)
        return
    ok = patch_file(os.path.join(klippy, 'stepper.py'), STEPPER_EDITS,
                    True)
    ok = ok and patch_file(os.path.join(klippy, 'extras',
                                        'stepper_enable.py'),
                           ENABLE_EDITS, True)
    if not ok:
        sys.exit("Not installed: this klippy version differs too much."
                 " Run klippy from the fork instead (see docs/EtherCAT.md)")
    if args.dry_run:
        return
    patch_file(os.path.join(klippy, 'stepper.py'), STEPPER_EDITS, False)
    patch_file(os.path.join(klippy, 'extras', 'stepper_enable.py'),
               ENABLE_EDITS, False)
    for name in EXTRA_FILES:
        dst = os.path.join(klippy, 'extras', name)
        shutil.copy2(os.path.join(SRC_DIR, 'extras', name), dst)
        print("  installed %s" % (dst,))
    print("Done - restart klipper (sudo systemctl restart klipper)")

if __name__ == '__main__':
    main()
