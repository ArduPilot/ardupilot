#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../../../.."
d=libraries/AP_HAL_ChibiOS/MSPM0
hal=modules/ChibiOS/os/hal
build=build-native/LP-MSPM0G3519-periph-ChibiOS/tests
mkdir -p "$build"
flags=(-Wall -Wextra -Werror -DMSPM0_CHIBIOS=1 -I"$d/tests/efl_host" -I"$d" -I"$d/port" -I"$hal/include")
cc -std=c11 "${flags[@]}" -c "$hal/src/hal_efl.c" -o "$build/efl.o"
c++ -std=c++11 "${flags[@]}" "$d/port/hal_efl_lld.cpp" "$d/FlashJournal.cpp" "$d/tests/flash_journal_host.cpp" "$build/efl.o" -o "$build/efl-test"
"$build/efl-test"
c++ -std=c++11 -Wall -Wextra -Werror -I"$d" -I"$d/port" "$d/tests/native_health_host.cpp" -o "$build/native-health"
"$build/native-health"
c++ -std=c++11 -Wall -Wextra -Werror -I"$d" "$d/tests/bmm350_recovery_host.cpp" -o "$build/bmm-recovery"
"$build/bmm-recovery"
cc -std=gnu11 -Wall -Wextra -Werror "$d/tests/newlib_host.c" -o "$build/newlib-test"
"$build/newlib-test"
echo "PASS: all eight Newlib hooks, stdio ring wrap, descriptor errors and abort path"
c++ -std=c++11 -Wall -Wextra -Werror -I"$d" "$d/tests/compass_identity_host.cpp" -o "$build/compass-identity"
"$build/compass-identity"
