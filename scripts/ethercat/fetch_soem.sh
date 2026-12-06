#!/bin/sh
# Download the SOEM EtherCAT master library used by klipper_mcu
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
set -e
SOEM_VERSION=${SOEM_VERSION:-v2.0.1}
DEST=${1:-lib/soem}
if [ -d "$DEST/.git" ]; then
    echo "Updating SOEM in $DEST to $SOEM_VERSION"
    git -C "$DEST" fetch --tags
else
    echo "Cloning SOEM $SOEM_VERSION into $DEST"
    git clone https://github.com/OpenEtherCATsociety/SOEM.git "$DEST"
fi
git -C "$DEST" checkout -q "$SOEM_VERSION"
echo "SOEM $SOEM_VERSION ready in $DEST"
