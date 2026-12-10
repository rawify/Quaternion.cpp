# Quaternion.cpp - Quaternions in C++

Quaternion.cpp is a compact, dependency-free C++ library for quaternion arithmetic and three-dimensional rotations. It targets microcontrollers such as Arduino (AVR), ESP32, ESP8266, STM32, RP2040 and nRF52 as well as native C++ projects, and is a port of [Quaternion.js](https://github.com/rawify/Quaternion.js).

Use it when an application needs lightweight `float`-based orientation math without a larger vector or matrix framework: tracking an IMU, rotating sensor vectors, or converting between Euler angles and quaternions. It provides Hamilton products, normalization, conjugation and inversion, axis-angle, two-vector and configurable Euler conversion, rotation matrices, linear and spherical interpolation, and in-place vector rotation. It does not allocate memory.

## Installation

For Arduino, install the library with the Library Manager or copy it into the sketchbook libraries directory and include its header:

```cpp
#include <quaternion.h>
```

For PlatformIO, add the repository to `lib_deps`. For a native C++ project, compile `quaternion.cpp` with the application and add this repository to the include path. The library requires C++11 or newer, which every current Arduino core provides.

## Example

Track the orientation of a board from a gyroscope, as in `examples/Orientation`:

```cpp
Quaternion orientation = Quaternion::fromVectors(ax, ay, az, 0, 0, 1); // level start from gravity

void loop() {
  const float h = 0.5f * dt;
  orientation *= Quaternion(1, gx * h, gy * h, gz * h); // integrate the angular rate in rad/s
  orientation.normalize();                              // cheap while the drift is small

  float yaw, pitch, roll;
  orientation.toEuler(yaw, pitch, roll);
}
```

Rotate a vector:

```cpp
Quaternion q = Quaternion::fromAxisAngle(0, 0, 1, 1.57079632679f);

float x = 1, y = 0, z = 0;
q.rotateVector(x, y, z); // (0, 1, 0)
```

The four-argument constructor uses scalar-first order `(w, x, y, z)`. The three-argument constructor creates a pure quaternion `(0, x, y, z)`, and the default constructor the identity `(1, 0, 0, 0)`. All angles are radians.

`normalize()`, `operator+=`, `operator-=` and `operator*=` modify the quaternion and return a reference. Arithmetic operators and factory methods return new values. `rotateVector()` modifies its three arguments and assumes a unit quaternion.

## Transmitting orientations

A `Quaternion` is exactly 16 bytes: the four `float` components `w`, `x`, `y`, `z` in this order, each an IEEE 754 single-precision number, without padding. AVR, ARM Cortex-M (STM32, RP2040, nRF52), ESP32, ESP8266 and RISC-V boards store them little-endian. Since the class is trivially copyable, a received packet can be copied into it directly:

```cpp
uint8_t packet[16]; // w, x, y, z as little-endian float32, from Serial, I2C, BLE or radio

Quaternion orientation;
memcpy(&orientation, packet, sizeof orientation);
orientation.normalize(); // guards against rounding on the way; cheap for a unit quaternion
```

Sending works the other way round with `memcpy(packet, &orientation, sizeof orientation)`. From JavaScript, for example with [Quaternion.js](https://github.com/rawify/Quaternion.js) in a browser that talks Web Serial or Web Bluetooth, a `DataView` writes the same layout explicitly little-endian:

```js
const packet = new DataView(new ArrayBuffer(16));
packet.setFloat32(0, q.w, true);
packet.setFloat32(4, q.x, true);
packet.setFloat32(8, q.y, true);
packet.setFloat32(12, q.z, true);
```

Many sensor libraries, ROS and game engines use the scalar-last order `x, y, z, w` instead; reorder the components when exchanging data with them. `q` and `-q` describe the same rotation, so a received quaternion may flip its sign between packets; `nlerp()` and `slerp()` handle that by taking the shorter arc.

## Efficiency

The library is written for microcontrollers, where every multiplication may be a library call:

- **Registers instead of memory.** `Quaternion` is trivially copyable, so calling conventions pass and return it in registers instead of through a pointer to memory; on Cortex-M4F/M7 with a hard-float ABI even in four FPU registers.
- **Inlining.** Products, `normalize()` and `rotateVector()` are defined in the header, where the compiler can inline them; conversions with trigonometry are compiled once in `quaternion.cpp`.
- **No square root while normalizing a drifting unit quaternion.** Within 2^-12 of unit length, `normalize()` uses the Newton step `1.5 - 0.5 |q|^2`, which is exact to float precision, instead of a square root and a division. The range test is an integer comparison on the bit pattern, so it costs no float operation either.
- **Fewer operations.** `rotateVector()` needs 15 multiplications, `fromEuler()` 12 instead of 24, `fromAxisAngle()` 3 after the trigonometry. To rotate several vectors by one orientation, such as the six legs of a hexapod or the six anchors of a Stewart platform, `toMatrix()` costs 9 multiplications once and then 9 per vector; its transpose rotates back at no extra cost.
- **Single precision throughout.** The code is free of implicit `double` promotions (it compiles with `-Wdouble-promotion -Werror`), which would cost double-precision software arithmetic on single-precision FPUs.
- **Constants in flash.** Constructors and the arithmetic operators are `constexpr`, so constant quaternions need no startup code.

Measured against version 1.0.0 (instructions executed in an emulator; cycles for the Cortex-M4F, counting `vsqrt` and `vdiv` as 14):

| Operation | Cortex-M0+ (no FPU) | Cortex-M4F (FPU) |
|---|---|---|
| IMU step: product, normalize, rotate | 1.11x faster | 1.82x faster |
| `normalize()` near unit length | 1.50x faster | 1.70x faster |
| `normalize()` of any length | same | 4 cycles slower |
| Product `q1 * q2` | same | 2.2x faster |
| `rotateVector()` | same | 2.0x faster |
| `fromAxisAngle()` | 1.16x faster | |
| Six vectors: `toMatrix()` instead of `rotateVector()` | 1.57x faster | 1.21x faster |
| `nlerp()` instead of `slerp()` | 2.6x faster | |

A typical sketch is 600 bytes (11%) smaller on an ATmega328.

## Operators

### Quaternion q1 + q2, q1 - q2, -q

Adds, subtracts or negates quaternions component by component.

### Quaternion q1 * q2

Calculates the Hamilton product of two quaternions. **Note:** This function is not commutative, i.e. order matters! `q1 *= q2` sets `q1 = q1 * q2`.

### Quaternion q * scalar, scalar * q

Scales a quaternion by a scalar.

### q1 == q2, q1 != q2

Compares with an absolute tolerance of `0.01f` for each component.

## Functions

### float norm(), float normSq()

The length of the quaternion and its square.

### Quaternion &normalize()

Normalizes the quaternion to `|q| = 1`. The zero quaternion has no direction and is left unchanged.

### float dot(q)

The dot product of two quaternions.

### Quaternion conjugate()

The conjugate `(w, -x, -y, -z)`. For a unit quaternion it is the inverse, but faster.

### Quaternion inverse()

The multiplicative inverse `conjugate / |q|^2`, for quaternions of any length. The zero quaternion gives zero.

### void rotateVector(&x, &y, &z)

Rotates the vector `(x, y, z)` in place by a unit quaternion, in an [efficient manner](https://raw.org/proof/vector-rotation-using-quaternions/).

### void toMatrix(float m[9])

The 3×3 rotation matrix of a unit quaternion, row by row. `Quaternion::rotateVector(m, x, y, z)` rotates a vector by it and `Quaternion::rotateVectorInverse(m, x, y, z)` by its transpose, the inverse rotation:

```cpp
float m[9];
orientation.toMatrix(m);
for (int i = 0; i < 6; i++) {
  float x = foot[i][0], y = foot[i][1], z = foot[i][2];
  Quaternion::rotateVectorInverse(m, x, y, z); // world to body frame
}
```

### Quaternion nlerp(q, t)

Normalized linear interpolation from this unit quaternion (`t = 0`) to `q` (`t = 1`) along the shorter arc. It is cheaper than `slerp()` and as accurate for small steps, for example to smooth orientations that arrive at a lower rate than the control loop runs.

### Quaternion slerp(q, t)

Spherical linear interpolation from this unit quaternion (`t = 0`) to `q` (`t = 1`) along the shorter arc, at constant angular speed. Below about 1.8 degrees it uses `nlerp()`, which is the same to float precision there.

### void toEuler(&x, &y, &z)

The Euler angles for `QUATERNION_EULER_ORDER`, the inverse of `fromEuler()`. It uses the direct method of [Bernardes and Viollet (2022)](https://doi.org/10.1371/journal.pone.0276302), which works on the quaternion with `atan2` only and therefore stays accurate near gimbal lock, where `asin` of a matrix entry loses half of the float digits. In gimbal lock, the first angle is 0. It works for quaternions of any length.

### Quaternion::fromAxisAngle(x, y, z, angle)

The rotation about the axis `(x, y, z)` by `angle`. The axis need not be normalized; a zero axis gives the identity.

### Quaternion::fromVectors(ux, uy, uz, vx, vy, vz)

The shortest rotation that turns the direction of `u` into the direction of `v`, which can be calculated [elegantly with quaternions](https://raw.org/proof/quaternion-from-two-vectors/). For example, `fromVectors(ax, ay, az, 0, 0, 1)` levels a board from its measured gravity. The vectors need not be normalized; a zero vector gives the identity.

### Quaternion::fromEuler(x, y, z)

Euler-order notation varies between libraries, so conversion order must be chosen explicitly when exchanging orientation data. For the order "ABC", `fromEuler(x, y, z)` is the product `axis(A, x) * axis(B, y) * axis(C, z)`. With the default `QUATERNION_EULER_ZYX`, the angles are yaw (Z), pitch (Y) and roll (X).

Define `QUATERNION_EULER_ORDER` before including the header, or pass it as a compiler definition consistently for every translation unit. Supported constants are `QUATERNION_EULER_XYZ` (`RPY`), `YXZ`, `ZYX` (`YPR`, default), `YZX`, `XZY`, `ZXY`, `ZYZ`, `ZXZ`, `YXY`, `YZY`, `XYX` and `XZX`. Only the selected order is compiled.

## Numerical Behavior

All components and calculations use single-precision `float`. Normalize accumulated orientations when unit length matters, and do not use the built-in approximate equality operator when an application requires a different tolerance.

## Testing

`tests/run.sh` builds and runs the native tests for all twelve Euler orders. The library and every inline function of the header compile with `-Wall -Wextra -Wpedantic -Wdouble-promotion -Wconversion -Wshadow -Werror`. With `AVR_CXX` and `ARM_CXX` set, the script also compiles for the ATmega328, Cortex-M0+ and Cortex-M4F with the same flags:

```
sh tests/run.sh
AVR_CXX=avr-g++ ARM_CXX=arm-none-eabi-g++ sh tests/run.sh
```

## Copyright and licensing

Copyright (c) 2026, [Robert Eisele](https://raw.org/)

Licensed under the MIT license.
