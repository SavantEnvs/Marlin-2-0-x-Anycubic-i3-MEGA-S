#!/usr/bin/env bash
#
# mayhem/build.sh — host (HAL/LINUX) build of the Marlin firmware + fuzz harnesses.
#
# Upstream only builds for AVR via PlatformIO. Marlin ships a host HAL (Marlin/src/HAL/LINUX,
# upstream's `linux_native` env); this compiles the firmware sources for it directly with clang,
# using the same defines as ini/native.ini, the printer model from platformio.ini's MEGA_S env,
# and the simulated board. mayhem/shim/host_shim.h (force-included) supplies the Arduino `String`
# and an in-memory LCD_SERIAL the Anycubic touchscreen code needs and HAL/LINUX lacks.
#
#   1) firmware objects with $SANITIZER_FLAGS $DEBUG_FLAGS + SanCov  -> mayhem/build/fuzz/
#   2) fuzz_gcode / fuzz_tft / fuzz_sdcard (+ -standalone reproducers)             -> /mayhem/
#   3) firmware objects with normal flags + mayhem/test/selftest.cpp -> mayhem/build/test/selftest
set -euo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${SRC:=/mayhem}"
export CXX
cd "$SRC"

MODEL_FLAGS="-D__PLAT_LINUX__ -D__MARLIN_FIRMWARE__ -DMOTHERBOARD=BOARD_SIMULATED -DKNUTWURST_MEGA_S"
# The simulated board has no controller-fan or beeper pin; the MEGA_S config enables both features.
MODEL_FLAGS="$MODEL_FLAGS -DCONTROLLER_FAN_PIN=9 -DBEEPER_PIN=-1"
INC_FLAGS="-IMarlin -IMarlin/src/HAL/LINUX/include -include $SRC/mayhem/shim/host_shim.h"
WARN_FLAGS="-w"
export MODEL_FLAGS INC_FLAGS WARN_FLAGS

# Firmware sources: everything the HAL/LINUX build can compile (sources self-guard with
# #if ENABLED(...)). Other HALs, other LCD/extui UIs, the AVR-only PlatformIO stubs, HAL/LINUX's
# thread-based main(), and G26.cpp (does not compile with clang 19, see host_shim.cpp) are excluded.
sources() {
  find Marlin/src -name '*.cpp' \
    | grep -v '^Marlin/src/HAL/' \
    | grep -v '^Marlin/src/lcd/\(extui\|dogm\|tft\|e3v2\|menu\|HD44780\|TFTGLCD\|tft_io\)/' \
    | grep -v '^Marlin/src/gcode/bedlevel/G26.cpp$'
  find Marlin/src/HAL/LINUX Marlin/src/HAL/shared Marlin/src/lcd/extui/knutwurst -name '*.cpp' \
    | grep -v '^Marlin/src/HAL/LINUX/main.cpp$'
  echo Marlin/src/lcd/extui/ui_api.cpp
  echo mayhem/shim/host_shim.cpp
}

# compile_tree <outdir> <flags...>: one object per source, mirrored paths (re-runnable: always
# recompiles, so a changed flag set or an edited source is always picked up).
compile_tree() {
  local out="$1"; shift
  export CFLAGS_TREE="$*" OUT_TREE="$out"
  mkdir -p "$out"
  sources | LC_ALL=C sort | xargs -P"$MAYHEM_JOBS" -I{} bash -c '
    o="$OUT_TREE/$(echo "{}" | tr / _).o"
    $CXX -std=gnu++17 $MODEL_FLAGS $INC_FLAGS $WARN_FLAGS $CFLAGS_TREE -c "{}" -o "$o"' \
    || { echo "firmware compile failed" >&2; exit 1; }
  rm -f "$out/libmarlin.a"
  ar rcs "$out/libmarlin.a" "$out"/*.o
}

# 1) sanitized, coverage-instrumented firmware
FUZZ_CFLAGS="$SANITIZER_FLAGS $DEBUG_FLAGS -O1 -fsanitize=fuzzer-no-link"
compile_tree mayhem/build/fuzz $FUZZ_CFLAGS

# 2) harnesses
$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -c mayhem/lsan_off.cc -o mayhem/build/lsan_off.o
$CC $SANITIZER_FLAGS $DEBUG_FLAGS -c "$STANDALONE_FUZZ_MAIN" -o mayhem/build/standalone_main.o
for h in fuzz_gcode fuzz_tft fuzz_sdcard; do
  $CXX -std=gnu++17 $MODEL_FLAGS $INC_FLAGS $WARN_FLAGS $FUZZ_CFLAGS -c mayhem/harnesses/$h.cpp -o mayhem/build/$h.o
  $CXX $SANITIZER_FLAGS $DEBUG_FLAGS $LIB_FUZZING_ENGINE mayhem/build/$h.o mayhem/build/lsan_off.o \
    mayhem/build/fuzz/libmarlin.a -lpthread -lm -o "$SRC/$h"
  $CXX $SANITIZER_FLAGS $DEBUG_FLAGS -fsanitize=fuzzer-no-link mayhem/build/$h.o mayhem/build/standalone_main.o \
    mayhem/build/lsan_off.o mayhem/build/fuzz/libmarlin.a -lpthread -lm -o "$SRC/$h-standalone"
done

# 3) functional self-test, normal flags
compile_tree mayhem/build/test -O1 $COVERAGE_FLAGS
$CXX -std=gnu++17 $MODEL_FLAGS $INC_FLAGS $WARN_FLAGS -O1 $COVERAGE_FLAGS mayhem/test/selftest.cpp \
  mayhem/build/test/libmarlin.a -lpthread -lm $COVERAGE_FLAGS -o mayhem/build/test/selftest
echo "build.sh: done"
