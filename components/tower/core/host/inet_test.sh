#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host test of the internet path (../tower_host.h): the hook, the host link and the larger packets, built as the lab
# firmware has them, plain and under ASan/UBSan. Exit nonzero on any failure.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
. "$here/common.sh"
# shellcheck disable=SC2086
run_test inet_test -DTOWER_HOST=1 -DS3_LTE_RLC_SDU_BYTES=1022 -DS3_LTE_RLC_HOLD_BYTES=192 "$core/tower_host.c" "$core/tower_conn.c" $phone
exit $rc
