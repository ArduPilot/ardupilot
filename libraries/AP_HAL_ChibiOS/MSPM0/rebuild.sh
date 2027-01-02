#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/../../.."
export MSPM0_SDK="${MSPM0_SDK:-$HOME/.cache/mspm0-sdk}"
export PYTHONPATH="$PWD/modules/DroneCAN/pydronecan:${PYTHONPATH:-}"
board=LP-MSPM0G3519-periph-ChibiOS
out=build-native/$board
hal=libraries/AP_HAL_ChibiOS/MSPM0
./waf configure --board "$board" --no-submodule-update --out=build-native
./waf AP_Periph -j"${JOBS:-8}"
bash "$hal/tests/check_native.sh"
python3 "$hal/tests/check_bootloader.py"
python3 "$hal/build_firmware.py" --app "$out/bin/AP_Periph" --out "$out/firmware"
