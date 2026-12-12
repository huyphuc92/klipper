#!/usr/bin/env python3
# Install the EtherCAT servo tuning panel into KlipperScreen
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
#   python3 install.py [--ks ~/KlipperScreen] [--conf PATH] [--revert]
# Copies ethercat_tune.py into KlipperScreen/panels (and hides it from
# git so KlipperScreen updates keep working) and adds a "Servo Tune"
# entry to the "More" menu in KlipperScreen.conf.  Restart KlipperScreen
# afterwards (sudo systemctl restart KlipperScreen).
import argparse, os, shutil, sys

PANEL = 'ethercat_tune.py'
BEGIN = '#~# ethercat_tune begin'
END = '#~# ethercat_tune end'
MENU = """%s
[menu __main more ethercat_tune]
name: EtherCAT Tuning
icon: fine-tune
panel: ethercat_tune
%s
""" % (BEGIN, END)

def find_first(paths):
    for p in paths:
        p = os.path.expanduser(p)
        if os.path.exists(p):
            return p
    return None

def strip_menu(text):
    if BEGIN not in text:
        return text
    a = text.index(BEGIN)
    b = text.index(END, a) + len(END)
    return (text[:a].rstrip('\n') + '\n' + text[b:].lstrip('\n')).lstrip('\n')

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ks', help="KlipperScreen directory")
    ap.add_argument('--conf', help="KlipperScreen.conf")
    ap.add_argument('--revert', action='store_true')
    args = ap.parse_args()
    ks = args.ks or find_first(['~/KlipperScreen', '/home/fly/KlipperScreen',
                                '/home/pi/KlipperScreen', '/root/KlipperScreen'])
    if not ks or not os.path.isdir(os.path.join(ks, 'panels')):
        sys.exit("KlipperScreen not found, use --ks")
    conf = args.conf or find_first([
        '~/printer_data/config/KlipperScreen.conf',
        '/home/fly/printer_data/config/KlipperScreen.conf',
        '/home/pi/printer_data/config/KlipperScreen.conf',
        '/root/printer_data/config/KlipperScreen.conf'])
    if conf is None:
        conf = os.path.expanduser('~/printer_data/config/KlipperScreen.conf')
    dst = os.path.join(ks, 'panels', PANEL)
    exclude = os.path.join(ks, '.git', 'info', 'exclude')
    text = open(conf).read() if os.path.exists(conf) else ''
    if args.revert:
        if os.path.exists(dst):
            os.remove(dst)
            print("removed %s" % (dst,))
        if BEGIN in text:
            open(conf, 'w').write(strip_menu(text))
            print("menu entry removed from %s" % (conf,))
        return
    src = os.path.join(os.path.dirname(os.path.abspath(__file__)), PANEL)
    shutil.copy2(src, dst)
    print("installed %s" % (dst,))
    if os.path.isdir(os.path.dirname(exclude)):
        ex = open(exclude).read() if os.path.exists(exclude) else ''
        line = 'panels/' + PANEL
        if line not in ex.split('\n'):
            with open(exclude, 'a') as f:
                f.write(('\n' if ex and not ex.endswith('\n') else '')
                        + line + '\n')
    text = strip_menu(text)
    if text and not text.endswith('\n'):
        text += '\n'
    # Keep the menu above KlipperScreen's auto generated settings block
    marker = '#~# --- Do not edit below this line'
    if marker in text:
        a = text.index(marker)
        text = text[:a] + MENU + '\n' + text[a:]
    else:
        text = text + '\n' + MENU
    open(conf, 'w').write(text)
    print("menu entry added to %s" % (conf,))
    print("restart KlipperScreen: sudo systemctl restart KlipperScreen")

if __name__ == '__main__':
    main()
