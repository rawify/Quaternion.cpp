/**
 * Quaternion.cpp v1.1.0 09/12/2026
 * https://raw.org/book/algebra/quaternions/
 *
 * Copyright (c) 2026, Robert Eisele (https://raw.org/)
 * Licensed under the MIT license.
 **/

#ifndef QUATERNION_H
#define QUATERNION_H

#include <math.h>
#include <stdint.h>
#include <string.h>

// ---------- Tunables ----------

#ifndef QUATERNION_FORCE_INLINE
#if defined(_MSC_VER)
#define QUATERNION_FORCE_INLINE __forceinline
#elif defined(__GNUC__) || defined(__clang__)
#define QUATERNION_FORCE_INLINE __attribute__((always_inline)) inline
#else
#define QUATERNION_FORCE_INLINE inline
#endif
#endif

/**
 * Float wrappers of the math functions. avr-libc defines sqrtf and friends as macros for the
 * double functions; double is 32 bits there, so the casts cost nothing but keep the code free of
 * -Wdouble-promotion warnings on every platform.
 */
static QUATERNION_FORCE_INLINE float quaternion_sqrt(float v) { return (float)sqrtf(v); }
static QUATERNION_FORCE_INLINE float quaternion_abs(float v) { return (float)fabsf(v); }
static QUATERNION_FORCE_INLINE float quaternion_sin(float v) { return (float)sinf(v); }
static QUATERNION_FORCE_INLINE float quaternion_cos(float v) { return (float)cosf(v); }
static QUATERNION_FORCE_INLINE float quaternion_atan2(float y, float x) { return (float)atan2f(y, x); }
static QUATERNION_FORCE_INLINE float quaternion_acos(float v) { return (float)acosf(v); }

// ---------- Euler Orders ----------
// fromEuler(x, y, z) is axis(A, x) * axis(B, y) * axis(C, z) for the order "ABC".

#define QUATERNION_EULER_XYZ 1
#define QUATERNION_EULER_YXZ 2
#define QUATERNION_EULER_ZYX 3
#define QUATERNION_EULER_YZX 4
#define QUATERNION_EULER_XZY 5
#define QUATERNION_EULER_ZYZ 6
#define QUATERNION_EULER_ZXZ 7
#define QUATERNION_EULER_YXY 8
#define QUATERNION_EULER_YZY 9
#define QUATERNION_EULER_XYX 10
#define QUATERNION_EULER_XZX 11
#define QUATERNION_EULER_ZXY 12

#define QUATERNION_EULER_RPY QUATERNION_EULER_XYZ
#define QUATERNION_EULER_YPR QUATERNION_EULER_ZYX

// Default order that is used is ZYX
#ifndef QUATERNION_EULER_ORDER
#define QUATERNION_EULER_ORDER QUATERNION_EULER_ZYX
#endif

/**
 * A quaternion w + xi + yj + zk of single-precision floats.
 *
 * The class has no user-defined copy operations, so it is trivially copyable: calling conventions
 * pass and return it in registers instead of through a pointer to memory, on Cortex-M4F/M7 with a
 * hard-float ABI even in four FPU registers.
 * Small operations are defined here to be inlined; conversions with trigonometry are in
 * quaternion.cpp, so they exist once in flash.
 */
class Quaternion
{
public:
    float w;
    float x;
    float y;
    float z;

    /** The identity, no rotation. */
    constexpr Quaternion() : w(1.f), x(0.f), y(0.f), z(0.f) {}

    /** The pure quaternion (0, x, y, z) of a vector. */
    constexpr Quaternion(float _x, float _y, float _z) : w(0.f), x(_x), y(_y), z(_z) {}

    constexpr Quaternion(float _w, float _x, float _y, float _z) : w(_w), x(_x), y(_y), z(_z) {}

    QUATERNION_FORCE_INLINE Quaternion &operator+=(const Quaternion &q)
    {
        w += q.w;
        x += q.x;
        y += q.y;
        z += q.z;
        return *this;
    }

    QUATERNION_FORCE_INLINE Quaternion &operator-=(const Quaternion &q)
    {
        w -= q.w;
        x -= q.x;
        y -= q.y;
        z -= q.z;
        return *this;
    }

    QUATERNION_FORCE_INLINE Quaternion &operator*=(float scale)
    {
        w *= scale;
        x *= scale;
        y *= scale;
        z *= scale;
        return *this;
    }

    /** Hamilton product this = this * q. */
    inline Quaternion &operator*=(const Quaternion &q)
    {
        return *this = *this * q;
    }

    constexpr Quaternion operator-() const
    {
        return Quaternion(-w, -x, -y, -z);
    }

    /** Hamilton product: [w1 w2 - v1.v2, w1 v2 + w2 v1 + v1 x v2], not commutative. */
    constexpr Quaternion operator*(const Quaternion &q) const
    {
        return Quaternion(
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y + y * q.w + z * q.x - x * q.z,
            w * q.z + z * q.w + x * q.y - y * q.x);
    }

    constexpr Quaternion operator*(float scale) const
    {
        return Quaternion(w * scale, x * scale, y * scale, z * scale);
    }

    friend constexpr Quaternion operator*(float scale, const Quaternion &q)
    {
        return Quaternion(scale * q.w, scale * q.x, scale * q.y, scale * q.z);
    }

    constexpr Quaternion operator+(const Quaternion &q) const
    {
        return Quaternion(w + q.w, x + q.x, y + q.y, z + q.z);
    }

    constexpr Quaternion operator-(const Quaternion &q) const
    {
        return Quaternion(w - q.w, x - q.x, y - q.y, z - q.z);
    }

    /** Equality within an absolute tolerance of 0.01 per component. */
    QUATERNION_FORCE_INLINE bool operator==(const Quaternion &q) const
    {
        return quaternion_abs(w - q.w) < 0.01f &&
               quaternion_abs(x - q.x) < 0.01f &&
               quaternion_abs(y - q.y) < 0.01f &&
               quaternion_abs(z - q.z) < 0.01f;
    }

    QUATERNION_FORCE_INLINE bool operator!=(const Quaternion &q) const
    {
        return !(*this == q);
    }

    constexpr float dot(const Quaternion &q) const
    {
        return w * q.w + x * q.x + y * q.y + z * q.z;
    }

    constexpr float normSq() const
    {
        return w * w + x * x + y * y + z * z;
    }

    inline float norm() const
    {
        return quaternion_sqrt(normSq());
    }

    /** Scales to unit length; the zero quaternion is left unchanged. */
    inline Quaternion &normalize()
    {
        const float n2 = normSq();
        if (isZero(n2))
        {
            return *this;
        }
        return *this *= inverseSqrt(n2);
    }

    /** The conjugate (w, -x, -y, -z), which is the inverse of a unit quaternion. */
    constexpr Quaternion conjugate() const
    {
        return Quaternion(w, -x, -y, -z);
    }

    /** The multiplicative inverse conjugate / |q|^2; the zero quaternion gives zero. */
    inline Quaternion inverse() const
    {
        const float n2 = normSq();
        if (isZero(n2))
        {
            return Quaternion(0.f, 0.f, 0.f, 0.f);
        }
        const float s = 1.f / n2;
        return Quaternion(w * s, -x * s, -y * s, -z * s);
    }

    /**
     * Rotates the vector (vx, vy, vz) in place by this unit quaternion with 15 multiplications:
     * v' = v + w t + q.xyz x t, where t = 2 (q.xyz x v).
     *
     * Derivation: https://raw.org/proof/vector-rotation-using-quaternions/
     */
    inline void rotateVector(float &vx, float &vy, float &vz) const
    {
        float tx = y * vz - z * vy;
        float ty = z * vx - x * vz;
        float tz = x * vy - y * vx;
        tx += tx;
        ty += ty;
        tz += tz;

        const float rx = vx + w * tx + y * tz - z * ty;
        const float ry = vy + w * ty + z * tx - x * tz;
        const float rz = vz + w * tz + x * ty - y * tx;
        vx = rx;
        vy = ry;
        vz = rz;
    }

    /**
     * The rotation matrix of this unit quaternion, row by row, with 9 multiplications. Rotating
     * many vectors by the same quaternion is cheaper with the matrix: 9 instead of 15
     * multiplications per vector, and the transposed matrix rotates back at no extra cost.
     */
    inline void toMatrix(float m[9]) const
    {
        const float x2 = x + x;
        const float y2 = y + y;
        const float z2 = z + z;

        const float xx = x * x2;
        const float yy = y * y2;
        const float zz = z * z2;
        const float xy = x * y2;
        const float xz = x * z2;
        const float yz = y * z2;
        const float wx = w * x2;
        const float wy = w * y2;
        const float wz = w * z2;

        m[0] = 1.f - (yy + zz);
        m[1] = xy - wz;
        m[2] = xz + wy;
        m[3] = xy + wz;
        m[4] = 1.f - (xx + zz);
        m[5] = yz - wx;
        m[6] = xz - wy;
        m[7] = yz + wx;
        m[8] = 1.f - (xx + yy);
    }

    /** Rotates (vx, vy, vz) in place by a matrix of toMatrix(): v' = M v. */
    static inline void rotateVector(const float m[9], float &vx, float &vy, float &vz)
    {
        const float rx = m[0] * vx + m[1] * vy + m[2] * vz;
        const float ry = m[3] * vx + m[4] * vy + m[5] * vz;
        const float rz = m[6] * vx + m[7] * vy + m[8] * vz;
        vx = rx;
        vy = ry;
        vz = rz;
    }

    /** Rotates (vx, vy, vz) in place by the inverse of a matrix of toMatrix(): v' = M^T v. */
    static inline void rotateVectorInverse(const float m[9], float &vx, float &vy, float &vz)
    {
        const float rx = m[0] * vx + m[3] * vy + m[6] * vz;
        const float ry = m[1] * vx + m[4] * vy + m[7] * vz;
        const float rz = m[2] * vx + m[5] * vy + m[8] * vz;
        vx = rx;
        vy = ry;
        vz = rz;
    }

    /**
     * Normalized linear interpolation from this unit quaternion (t = 0) to q (t = 1) along the
     * shorter arc. Cheaper than slerp() and as accurate for small steps, such as smoothing
     * orientations received at a lower rate than the control loop runs.
     */
    inline Quaternion nlerp(const Quaternion &q, float t) const
    {
        // q and -q are the same rotation; interpolate towards the nearer one.
        const float s = dot(q) < 0.f ? -t : t;
        const float r = 1.f - t;

        Quaternion result(r * w + s * q.w, r * x + s * q.x, r * y + s * q.y, r * z + s * q.z);
        return result.normalize();
    }

    /**
     * Spherical linear interpolation from this unit quaternion (t = 0) to q (t = 1) along the
     * shorter arc, at constant angular speed.
     */
    Quaternion slerp(const Quaternion &q, float t) const;

    /**
     * Euler angles (x, y, z) of this rotation for QUATERNION_EULER_ORDER, the inverse of
     * fromEuler(). Accurate also near gimbal lock; works for quaternions of any length.
     */
    void toEuler(float &x, float &y, float &z) const;

    /** Rotation for Euler angles in radians, in the compile-time QUATERNION_EULER_ORDER. */
    static Quaternion fromEuler(float x, float y, float z);

    /** Rotation about the axis (x, y, z) by angle radians; a zero axis gives the identity. */
    static Quaternion fromAxisAngle(float x, float y, float z, float angle);

    /**
     * Shortest rotation that turns the direction of u into the direction of v, for example from
     * the measured gravity to the z axis. A zero vector gives the identity.
     *
     * Derivation: https://raw.org/proof/quaternion-from-two-vectors/
     */
    static Quaternion fromVectors(float ux, float uy, float uz, float vx, float vy, float vz);

    /**
     * 1 / sqrt(n2) for n2 > 0. Within 2^-12 of 1, which holds for unit quaternions that drift by
     * rounding, the Newton step 1.5 - 0.5 n2 replaces square root and division: its error
     * 3/8 (n2 - 1)^2 < 2^-25 is below float precision. Positive floats are ordered like their
     * bit patterns, so the range test is one integer comparison instead of float arithmetic,
     * which is a library call on MCUs without FPU.
     */
    static QUATERNION_FORCE_INLINE float inverseSqrt(float n2)
    {
        // Bit patterns just inside 1 - 2^-12 (0x3F7FF000) and 1 + 2^-12 (0x3F800800)
        if (bits(n2) - 0x3F7FF001u <= 0x3F8007FFu - 0x3F7FF001u)
        {
            return 1.5f - 0.5f * n2;
        }
        return 1.f / quaternion_sqrt(n2);
    }

    /** Whether a sum of squares is zero, by its bit pattern; such a sum is never -0. */
    static QUATERNION_FORCE_INLINE bool isZero(float sumOfSquares)
    {
        return bits(sumOfSquares) == 0u;
    }

    static QUATERNION_FORCE_INLINE uint32_t bits(float value)
    {
        uint32_t result;
        memcpy(&result, &value, sizeof result);
        return result;
    }
};

#endif // QUATERNION_H
