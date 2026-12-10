#!/bin/sh
# Builds and runs the native tests for every Euler order. The library and every inline function
# of the header compile with warnings as errors, including float-to-double promotion, which costs
# double-precision software arithmetic on microcontrollers with a single-precision FPU.
set -e

cd "$(dirname "$0")/.."
CXX="${CXX:-c++}"
STRICT="-std=c++11 -O2 -Wall -Wextra -Wpedantic -Wdouble-promotion -Wconversion -Wshadow -Werror"
OUT="${TMPDIR:-/tmp}/quaternion-tests"
mkdir -p "$OUT"

for order in XYZ YXZ ZYX YZX XZY ZYZ ZXZ YXY YZY XYX XZX ZXY; do
    DEFINE="-DQUATERNION_EULER_ORDER=QUATERNION_EULER_$order"
    $CXX $STRICT $DEFINE -c quaternion.cpp -o "$OUT/quaternion-$order.o"
    $CXX $STRICT $DEFINE -c tests/header-check.cpp -o "$OUT/header-check.o"
    $CXX -std=c++11 -O2 -Wall -Wextra -Werror $DEFINE tests/test.cpp "$OUT/quaternion-$order.o" -o "$OUT/test-$order" -lm
    "$OUT/test-$order"
done

# Optional cross-compilation with the same strict flags, for example:
#   AVR_CXX=avr-g++ ARM_CXX=arm-none-eabi-g++ sh tests/run.sh
if [ -n "$AVR_CXX" ]; then
    $AVR_CXX $STRICT -Os -mmcu=atmega328p -c quaternion.cpp -o "$OUT/avr.o"
    $AVR_CXX $STRICT -Os -mmcu=atmega328p -c tests/header-check.cpp -o "$OUT/avr-header.o"
    echo "AVR: strict build ok"
fi
if [ -n "$ARM_CXX" ]; then
    $ARM_CXX $STRICT -Os -mcpu=cortex-m0plus -mthumb -c quaternion.cpp -o "$OUT/m0.o"
    $ARM_CXX $STRICT -O2 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -c quaternion.cpp -o "$OUT/m4f.o"
    $ARM_CXX $STRICT -O2 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -c tests/header-check.cpp -o "$OUT/m4f-header.o"
    echo "ARM: strict build ok"
fi
