#!/usr/bin/env python3
# Generate SOEM's ec_options.h from ec_options.h.in (replaces cmake)
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import sys, re

# Defaults from SOEM v2 CMakeLists.txt
OPTIONS = {
    'EC_BUFSIZE': 'EC_MAXECATFRAME', 'EC_MAXBUF': '16',
    'EC_MAXEEPBITMAP': '128', 'EC_MAXEEPBUF': 'EC_MAXEEPBITMAP << 5',
    'EC_LOGGROUPOFFSET': '16', 'EC_MAXELIST': '64', 'EC_MAXNAME': '40',
    'EC_MAXSLAVE': '200', 'EC_MAXGROUP': '2', 'EC_MAXIOSEGMENTS': '64',
    'EC_MAXMBX': '1486', 'EC_MBXPOOLSIZE': '32', 'EC_MAXEEPDO': '0x200',
    'EC_MAXSM': '8', 'EC_MAXFMMU': '4', 'EC_MAXLEN_ADAPTERNAME': '128',
    'EC_MAX_MAPT': '1', 'EC_MAXODLIST': '1024', 'EC_MAXOELIST': '256',
    'EC_SOE_MAXNAME': '60', 'EC_SOE_MAXMAPPING': '64',
    'EC_TIMEOUTRET': '2000', 'EC_TIMEOUTRET3': 'EC_TIMEOUTRET * 3',
    'EC_TIMEOUTSAFE': '20000', 'EC_TIMEOUTEEP': '20000',
    'EC_TIMEOUTTXM': '20000', 'EC_TIMEOUTRXM': '700000',
    'EC_TIMEOUTSTATE': '2000000', 'EC_DEFAULTRETRIES': '3',
    'EC_PRIMARY_MAC_ARRAY': '{0x0101, 0x0101, 0x0101}',
    'EC_SECONDARY_MAC_ARRAY': '{0x0404, 0x0404, 0x0404}',
}

def main():
    src, dst = sys.argv[1], sys.argv[2]
    data = open(src).read()
    def repl(m):
        name = m.group(1)
        if name not in OPTIONS:
            sys.stderr.write("Unknown SOEM option @%s@\n" % (name,))
            sys.exit(1)
        return OPTIONS[name]
    data = re.sub(r'@([A-Z0-9_]+)@', repl, data)
    open(dst, 'w').write(data)

if __name__ == '__main__':
    main()
