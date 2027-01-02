#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host only: sh components/common/lte_phy/tests/sib2.sh [-fsanitize=address,undefined -fno-sanitize-recover=all]
set -eu
cd "$(dirname "$0")/../../../.."
phy=components/common/lte_phy
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sib2.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
: > "$tmp/sdkconfig.h"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -O2 -I"$tmp" -I"$phy" -I"$phy/include" \
    -Icomponents/common/esp_sdr/include -Icomponents/common/sdr_os/include \
    "$@" "$phy/tests/sib2.c" "$phy/system_info.c" -o "$tmp/sib2"
"$tmp/sib2"
