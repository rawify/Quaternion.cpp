/**
 * Quaternion.cpp v1.1.0 09/12/2026
 * https://raw.org/book/algebra/quaternions/
 *
 * Copyright (c) 2026, Robert Eisele (https://raw.org/)
 * Licensed under the MIT license.
 **/

#include "quaternion.h"

// ---------- Euler order table ----------
// For the order "ABC", QUATERNION_EULER_A/B/C are the axis indices 0 (x), 1 (y) and 2 (z).

#if QUATERNION_EULER_ORDER == QUATERNION_EULER_XYZ
#define QUATERNION_EULER_A 0
#define QUATERNION_EULER_B 1
#define QUATERNION_EULER_C 2
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YXZ
#define QUATERNION_EULER_A 1
#define QUATERNION_EULER_B 0
#define QUATERNION_EULER_C 2
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZYX
#define QUATERNION_EULER_A 2
#define QUATERNION_EULER_B 1
#define QUATERNION_EULER_C 0
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YZX
#define QUATERNION_EULER_A 1
#define QUATERNION_EULER_B 2
#define QUATERNION_EULER_C 0
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XZY
#define QUATERNION_EULER_A 0
#define QUATERNION_EULER_B 2
#define QUATERNION_EULER_C 1
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZYZ
#define QUATERNION_EULER_A 2
#define QUATERNION_EULER_B 1
#define QUATERNION_EULER_C 2
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZXZ
#define QUATERNION_EULER_A 2
#define QUATERNION_EULER_B 0
#define QUATERNION_EULER_C 2
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YXY
#define QUATERNION_EULER_A 1
#define QUATERNION_EULER_B 0
#define QUATERNION_EULER_C 1
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YZY
#define QUATERNION_EULER_A 1
#define QUATERNION_EULER_B 2
#define QUATERNION_EULER_C 1
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XYX
#define QUATERNION_EULER_A 0
#define QUATERNION_EULER_B 1
#define QUATERNION_EULER_C 0
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XZX
#define QUATERNION_EULER_A 0
#define QUATERNION_EULER_B 2
#define QUATERNION_EULER_C 0
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZXY
#define QUATERNION_EULER_A 2
#define QUATERNION_EULER_B 0
#define QUATERNION_EULER_C 1
#else
#error "Unsupported QUATERNION_EULER_ORDER"
#endif

static const float QUATERNION_PI = 3.14159265358979f;

/**
 * Rotation for Euler angles: the product of the three axis rotations, expanded with the shared
 * products of the first two, so that it needs 12 multiplications instead of 24.
 */
Quaternion Quaternion::fromEuler(float x, float y, float z)
{
    x *= 0.5f;
    y *= 0.5f;
    z *= 0.5f;

    const float c1 = quaternion_cos(x), s1 = quaternion_sin(x);
    const float c2 = quaternion_cos(y), s2 = quaternion_sin(y);
    const float c3 = quaternion_cos(z), s3 = quaternion_sin(z);

    const float cc = c1 * c2;
    const float cs = c1 * s2;
    const float sc = s1 * c2;
    const float ss = s1 * s2;

#if QUATERNION_EULER_ORDER == QUATERNION_EULER_XYZ
    // axis(X, x) * axis(Y, y) * axis(Z, z)
    return Quaternion(
        cc * c3 - ss * s3,
        sc * c3 + cs * s3,
        cs * c3 - sc * s3,
        cc * s3 + ss * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YXZ
    // axis(Y, x) * axis(X, y) * axis(Z, z)
    return Quaternion(
        cc * c3 + ss * s3,
        cs * c3 + sc * s3,
        sc * c3 - cs * s3,
        cc * s3 - ss * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZYX
    // axis(Z, x) * axis(Y, y) * axis(X, z)
    return Quaternion(
        cc * c3 + ss * s3,
        cc * s3 - ss * c3,
        cs * c3 + sc * s3,
        sc * c3 - cs * s3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YZX
    // axis(Y, x) * axis(Z, y) * axis(X, z)
    return Quaternion(
        cc * c3 - ss * s3,
        cc * s3 + ss * c3,
        sc * c3 + cs * s3,
        cs * c3 - sc * s3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XZY
    // axis(X, x) * axis(Z, y) * axis(Y, z)
    return Quaternion(
        cc * c3 + ss * s3,
        sc * c3 - cs * s3,
        cc * s3 - ss * c3,
        sc * s3 + cs * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZYZ
    // axis(Z, x) * axis(Y, y) * axis(Z, z)
    return Quaternion(
        cc * c3 - sc * s3,
        cs * s3 - ss * c3,
        ss * s3 + cs * c3,
        cc * s3 + sc * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZXZ
    // axis(Z, x) * axis(X, y) * axis(Z, z)
    return Quaternion(
        cc * c3 - sc * s3,
        cs * c3 + ss * s3,
        ss * c3 - cs * s3,
        cc * s3 + sc * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YXY
    // axis(Y, x) * axis(X, y) * axis(Y, z)
    return Quaternion(
        cc * c3 - sc * s3,
        cs * c3 + ss * s3,
        cc * s3 + sc * c3,
        cs * s3 - ss * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YZY
    // axis(Y, x) * axis(Z, y) * axis(Y, z)
    return Quaternion(
        cc * c3 - sc * s3,
        ss * c3 - cs * s3,
        cc * s3 + sc * c3,
        ss * s3 + cs * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XYX
    // axis(X, x) * axis(Y, y) * axis(X, z)
    return Quaternion(
        cc * c3 - sc * s3,
        cc * s3 + sc * c3,
        cs * c3 + ss * s3,
        ss * c3 - cs * s3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XZX
    // axis(X, x) * axis(Z, y) * axis(X, z)
    return Quaternion(
        cc * c3 - sc * s3,
        cc * s3 + sc * c3,
        cs * s3 - ss * c3,
        ss * s3 + cs * c3);
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZXY
    // axis(Z, x) * axis(X, y) * axis(Y, z)
    return Quaternion(
        cc * c3 - ss * s3,
        cs * c3 - sc * s3,
        cc * s3 + ss * c3,
        cs * s3 + sc * c3);
#endif
}

/**
 * Euler angles by the direct method of E. Bernardes and S. Viollet, "Quaternion to Euler angles
 * conversion: A direct, general and computationally efficient method", PLoS ONE 17(11):
 * e0276302 (2022), https://doi.org/10.1371/journal.pone.0276302, for the extrinsic sequence C,
 * B, A. It uses only atan2 on the quaternion, so it stays accurate near gimbal lock, where asin()
 * of a matrix entry loses half of the float digits. The axis indices are compile-time constants,
 * so the component selection costs nothing. In gimbal lock, the first angle is 0.
 */
void Quaternion::toEuler(float &ex, float &ey, float &ez) const
{
    const int i = QUATERNION_EULER_C;
    const int j = QUATERNION_EULER_B;
    const bool proper = QUATERNION_EULER_A == QUATERNION_EULER_C;
    const int k = proper ? 3 - i - j : QUATERNION_EULER_A;
    const float sign = (float)((i - j) * (j - k) * (k - i) / 2);

    const float v[3] = {x, y, z};
    const float qi = v[i];
    const float qj = v[j];
    const float qk = v[k] * sign;

    float a, b, c, d;
    if (proper)
    {
        a = w;
        b = qi;
        c = qj;
        d = qk;
    }
    else
    {
        // Tait-Bryan orders become proper ones by a quarter turn about the middle axis.
        a = w - qj;
        b = qi + qk;
        c = qj + w;
        d = qk - qi;
    }

    float theta = 2.f * quaternion_atan2(quaternion_sqrt(c * c + d * d), quaternion_sqrt(a * a + b * b));
    const float halfSum = quaternion_atan2(b, a);
    const float halfDiff = quaternion_atan2(d, c);

    float first, third;
    if (theta <= 1e-6f)
    {
        first = 0.f;
        third = 2.f * halfSum;
    }
    else if (theta >= QUATERNION_PI - 1e-6f)
    {
        first = 0.f;
        third = -2.f * halfDiff;
    }
    else
    {
        first = halfSum + halfDiff;
        third = halfSum - halfDiff;
    }

    if (!proper)
    {
        first *= sign;
        theta -= 0.5f * QUATERNION_PI;
    }

    // Wrap into (-pi, pi]
    if (first > QUATERNION_PI)
    {
        first -= 2.f * QUATERNION_PI;
    }
    else if (first <= -QUATERNION_PI)
    {
        first += 2.f * QUATERNION_PI;
    }
    if (third > QUATERNION_PI)
    {
        third -= 2.f * QUATERNION_PI;
    }
    else if (third <= -QUATERNION_PI)
    {
        third += 2.f * QUATERNION_PI;
    }

    ex = first;
    ey = theta;
    ez = third;
}

Quaternion Quaternion::fromAxisAngle(float x, float y, float z, float angle)
{
    const float n2 = x * x + y * y + z * z;
    if (isZero(n2))
    {
        return Quaternion();
    }

    const float half = angle * 0.5f;
    const float s = quaternion_sin(half) * inverseSqrt(n2);
    return Quaternion(quaternion_cos(half), x * s, y * s, z * s);
}

Quaternion Quaternion::fromVectors(float ux, float uy, float uz, float vx, float vy, float vz)
{
    const float u2 = ux * ux + uy * uy + uz * uz;
    const float v2 = vx * vx + vy * vy + vz * vz;
    const float uv = quaternion_sqrt(u2 * v2);

    if (isZero(uv))
    {
        return Quaternion();
    }

    // The halfway quaternion (|u||v| + u.v, u x v) is (1 + u'.v', u' x v') of the unit vectors,
    // scaled by |u||v|, so the inputs need no normalization of their own.
    const float w = uv + (ux * vx + uy * vy + uz * vz);

    Quaternion q;
    if (w <= 1e-6f * uv)
    {
        // Opposite directions: half a turn about an axis orthogonal to u.
        q = quaternion_abs(ux) > quaternion_abs(uz) ? Quaternion(0.f, -uy, ux, 0.f) : Quaternion(0.f, 0.f, -uz, uy);
    }
    else
    {
        q = Quaternion(w, uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
    }
    return q.normalize();
}

/**
 * slerp(a, b, t) = (sin((1 - t) theta) a + sin(t theta) b) / sin theta with cos theta = a.b. Below
 * about 1.8 degrees, where acos loses precision and the arc is almost straight, nlerp() gives
 * the same result to float precision.
 */
Quaternion Quaternion::slerp(const Quaternion &q, float t) const
{
    float d = dot(q);
    float sign = 1.f;

    // q and -q are the same rotation; interpolate towards the nearer one.
    if (d < 0.f)
    {
        d = -d;
        sign = -1.f;
    }
    if (d > 0.9995f)
    {
        return nlerp(q, t);
    }

    const float theta = quaternion_acos(d);
    const float inverseSin = 1.f / quaternion_sqrt(1.f - d * d);
    const float s0 = quaternion_sin((1.f - t) * theta) * inverseSin;
    const float s1 = quaternion_sin(t * theta) * inverseSin * sign;

    return Quaternion(s0 * w + s1 * q.w, s0 * x + s1 * q.x, s0 * y + s1 * q.y, s0 * z + s1 * q.z);
}
