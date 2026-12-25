#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
build="$(mktemp -d)"
trap 'rm -f "$build/test_bos1901" "$build/tick100.log"; rmdir "$build"' EXIT HUP INT TERM
lib=lib/devices/BOS1901
cc -std=gnu11 -O1 -g -Wall -Wextra -fsanitize=address,undefined \
  -fno-omit-frame-pointer -DLIB_USE_ESPIDF_PLATFORM \
  -Itools/bos1901_host_test/stubs -I"$lib" \
  "$lib/bos1901.c" "$lib/platform/espidf/bos1901_espidf.c" \
  tools/bos1901_host_test/test_bos1901.c -o "$build/test_bos1901"
"$build/test_bos1901"

# Syntax-check the actual bench entry point in both the default single-channel
# and opt-in four-channel configuration (not an ESP32 build or hardware run).
bench=src/hand_test/device_related/main.single_motor_vibration_test
for mask in 4 15; do
  cc -std=gnu11 -Wall -Wextra -fsyntax-only -x c \
    -DLIB_USE_ESPIDF_PLATFORM -DCONFIG_FREERTOS_HZ=1000 -DBOS1901_TEST_CHANNEL_MASK="$mask" \
    -Itools/bos1901_host_test/stubs -I"$lib" "$bench"
done
echo "PASS: bench entry point syntax (single + four channels)"

# A 100 Hz build must fail for the intended tick-rate diagnostic.
if cc -std=gnu11 -Wall -Wextra -fsyntax-only -x c \
    -DLIB_USE_ESPIDF_PLATFORM -DCONFIG_FREERTOS_HZ=100 \
    -Itools/bos1901_host_test/stubs -I"$lib" "$bench" >"$build/tick100.log" 2>&1; then
  echo "FAIL: vibration bench accepted a 100 Hz tick"
  exit 1
fi
grep -q 'BOS1901 vibration bench requires CONFIG_FREERTOS_HZ=1000' "$build/tick100.log"
echo "PASS: vibration bench rejects 100 Hz tick"
