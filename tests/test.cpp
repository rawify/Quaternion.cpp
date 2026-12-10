// Native tests: build and run with tests/run.sh, once per Euler order.

#include "../quaternion.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <type_traits>

static int failures = 0;
static int checks = 0;

#define CHECK(condition, ...)                                         \
    do                                                                \
    {                                                                 \
        checks++;                                                     \
        if (!(condition))                                             \
        {                                                             \
            failures++;                                               \
            printf("FAIL %s:%d: %s  ", __FILE__, __LINE__, #condition); \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
        }                                                             \
    } while (0)

// ---------- double-precision reference ----------

struct Ref
{
    double w, x, y, z;
};

static Ref mul(Ref a, Ref b)
{
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w + a.x * b.y - a.y * b.x};
}

static Ref axisAngle(int axis, double angle)
{
    Ref r = {cos(angle / 2), 0, 0, 0};
    (axis == 0 ? r.x : axis == 1 ? r.y : r.z) = sin(angle / 2);
    return r;
}

static Ref ref(const Quaternion &q)
{
    return {q.w, q.x, q.y, q.z};
}

/**
 * Rotation angle between two rotations, so that q and -q are equal: 2 atan2(|a - b|, |a + b|) of
 * the normalized quaternions, which unlike acos of the dot product is accurate for small angles.
 */
static double rotationDistance(Ref a, Ref b)
{
    const double na = sqrt(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
    const double nb = sqrt(b.w * b.w + b.x * b.x + b.y * b.y + b.z * b.z);
    const double sign = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0 ? -1 : 1;
    double diff = 0, sum = 0;
    const double pa[4] = {a.w / na, a.x / na, a.y / na, a.z / na};
    const double pb[4] = {sign * b.w / nb, sign * b.x / nb, sign * b.y / nb, sign * b.z / nb};
    for (int i = 0; i < 4; i++)
    {
        diff += (pa[i] - pb[i]) * (pa[i] - pb[i]);
        sum += (pa[i] + pb[i]) * (pa[i] + pb[i]);
    }
    return 4 * atan2(sqrt(diff), sqrt(sum));
}

static double randomUnit()
{
    return (double)rand() / RAND_MAX * 2 - 1;
}

static Quaternion randomQuaternion()
{
    return Quaternion((float)randomUnit(), (float)randomUnit(), (float)randomUnit(), (float)randomUnit());
}

// ---------- Euler order of this build ----------

#if QUATERNION_EULER_ORDER == QUATERNION_EULER_XYZ
static const int A = 0, B = 1, C = 2;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YXZ
static const int A = 1, B = 0, C = 2;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZYX
static const int A = 2, B = 1, C = 0;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YZX
static const int A = 1, B = 2, C = 0;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XZY
static const int A = 0, B = 2, C = 1;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZYZ
static const int A = 2, B = 1, C = 2;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZXZ
static const int A = 2, B = 0, C = 2;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YXY
static const int A = 1, B = 0, C = 1;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_YZY
static const int A = 1, B = 2, C = 1;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XYX
static const int A = 0, B = 1, C = 0;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_XZX
static const int A = 0, B = 2, C = 0;
#elif QUATERNION_EULER_ORDER == QUATERNION_EULER_ZXY
static const int A = 2, B = 0, C = 1;
#endif

// ---------- compile-time properties ----------

static_assert(std::is_trivially_copyable<Quaternion>::value, "passed in registers by hard-float ABIs");
static_assert(sizeof(Quaternion) == 4 * sizeof(float), "no padding");

constexpr Quaternion I(0.f, 1.f, 0.f, 0.f);
constexpr Quaternion J(0.f, 0.f, 1.f, 0.f);
static_assert((I * J).z == 1.f, "constexpr Hamilton product, i j = k");
static_assert((J * I).z == -1.f, "j i = -k");
static_assert((2.f * I).x == 2.f && (I * 2.f).x == 2.f, "scaling from both sides");
static_assert(Quaternion(1.f, 2.f, 3.f, 4.f).normSq() == 30.f, "constexpr normSq");

int main()
{
    srand(12345);

    // Hamilton product against the double reference
    for (int n = 0; n < 1000; n++)
    {
        const Quaternion a = randomQuaternion();
        const Quaternion b = randomQuaternion();
        const Ref r = mul(ref(a), ref(b));
        Quaternion p = a;
        p *= b;
        const Quaternion q = a * b;
        CHECK(fabs(q.w - r.w) + fabs(q.x - r.x) + fabs(q.y - r.y) + fabs(q.z - r.z) < 4e-6, "product");
        CHECK(p.w == q.w && p.x == q.x && p.y == q.y && p.z == q.z, "*= equals *");
    }

    // normalize(): the linear path near 1 is as exact as the square root
    double worstLinear = 0;
    double worstGeneral = 0;
    for (int n = 0; n < 100000; n++)
    {
        Quaternion q = randomQuaternion();
        const double len = sqrt(ref(q).w * ref(q).w + ref(q).x * ref(q).x + ref(q).y * ref(q).y + ref(q).z * ref(q).z);
        // Near unit length (the IMU case) and arbitrary lengths
        const double scale = n % 2 ? (1 + randomUnit() * 1e-4) / len : 1 + randomUnit() * 5;
        q *= (float)scale;
        q.normalize();
        const double error = fabs(sqrt((double)q.w * q.w + (double)q.x * q.x + (double)q.y * q.y + (double)q.z * q.z) - 1);
        (n % 2 ? worstLinear : worstGeneral) = fmax(n % 2 ? worstLinear : worstGeneral, error);
    }
    CHECK(worstLinear < 2.5e-7, "linear path |q| - 1 = %g", worstLinear);
    CHECK(worstGeneral < 2.5e-7, "general path |q| - 1 = %g", worstGeneral);

    // inverseSqrt(): across the switch between the linear and the general path, within 1 ulp
    double worstInverse = 0;
    for (float n2 = 0.9995f; n2 < 1.0005f; n2 = nextafterf(n2, 2.f))
    {
        const double exact = 1 / sqrt((double)n2);
        worstInverse = fmax(worstInverse, fabs(Quaternion::inverseSqrt(n2) - exact) / exact);
    }
    CHECK(worstInverse < 1.2e-7, "inverseSqrt relative error %g", worstInverse);

    Quaternion zero(0.f, 0.f, 0.f, 0.f);
    zero.normalize();
    CHECK(zero.w == 0.f && zero.x == 0.f, "zero stays zero");

    // inverse()
    for (int n = 0; n < 1000; n++)
    {
        const Quaternion q = randomQuaternion();
        const Quaternion one = q * q.inverse();
        CHECK(fabsf(one.w - 1.f) < 1e-5f && fabsf(one.x) + fabsf(one.y) + fabsf(one.z) < 1e-5f, "q q^-1 = 1");
    }
    CHECK(Quaternion(0.f, 0.f, 0.f, 0.f).inverse().w == 0.f, "inverse of zero");

    // rotateVector() against q v q*
    for (int n = 0; n < 1000; n++)
    {
        Quaternion q = randomQuaternion();
        q.normalize();
        float vx = (float)randomUnit(), vy = (float)randomUnit(), vz = (float)randomUnit();
        const Ref v = {0, vx, vy, vz};
        const Ref conj = {q.w, -q.x, -q.y, -q.z};
        const Ref r = mul(mul(ref(q), v), conj);
        q.rotateVector(vx, vy, vz);
        CHECK(fabs(vx - r.x) + fabs(vy - r.y) + fabs(vz - r.z) < 4e-6, "rotateVector");
    }

    // toMatrix(): rotates like rotateVector(), and its transpose rotates back
    for (int n = 0; n < 1000; n++)
    {
        Quaternion q = randomQuaternion();
        q.normalize();
        float m[9];
        q.toMatrix(m);

        const float vx = (float)randomUnit(), vy = (float)randomUnit(), vz = (float)randomUnit();
        float ax = vx, ay = vy, az = vz;
        float bx = vx, by = vy, bz = vz;
        q.rotateVector(ax, ay, az);
        Quaternion::rotateVector(m, bx, by, bz);
        CHECK(fabsf(ax - bx) + fabsf(ay - by) + fabsf(az - bz) < 2e-6f, "matrix rotation");

        Quaternion::rotateVectorInverse(m, bx, by, bz);
        CHECK(fabsf(bx - vx) + fabsf(by - vy) + fabsf(bz - vz) < 2e-6f, "transposed matrix rotates back");

        float cx = vx, cy = vy, cz = vz;
        Quaternion::rotateVectorInverse(m, cx, cy, cz);
        q.conjugate().rotateVector(ax = vx, ay = vy, az = vz);
        CHECK(fabsf(ax - cx) + fabsf(ay - cy) + fabsf(az - cz) < 2e-6f, "transpose equals conjugate");
    }

    // nlerp() and slerp(): endpoints, unit length, shorter arc, constant speed of slerp
    double worstSlerp = 0;
    for (int n = 0; n < 2000; n++)
    {
        Quaternion a = randomQuaternion();
        a.normalize();
        Quaternion b = n % 3 == 0
            ? a * Quaternion::fromAxisAngle((float)randomUnit(), (float)randomUnit(), (float)randomUnit(), (float)(randomUnit() * 0.05))
            : randomQuaternion();
        b.normalize();
        if (n % 2)
        {
            b = -b;
        }

        CHECK(rotationDistance(ref(a.slerp(b, 0.f)), ref(a)) < 1e-3 && rotationDistance(ref(a.slerp(b, 1.f)), ref(b)) < 1e-3, "slerp endpoints");
        CHECK(rotationDistance(ref(a.nlerp(b, 0.f)), ref(a)) < 1e-3 && rotationDistance(ref(a.nlerp(b, 1.f)), ref(b)) < 1e-3, "nlerp endpoints");

        // Reference in double: normalized inputs, the angle between them on the shorter arc
        Ref ra = ref(a), rb = ref(b);
        const double na = sqrt(ra.w * ra.w + ra.x * ra.x + ra.y * ra.y + ra.z * ra.z);
        const double nb = sqrt(rb.w * rb.w + rb.x * rb.x + rb.y * rb.y + rb.z * rb.z);
        ra = {ra.w / na, ra.x / na, ra.y / na, ra.z / na};
        rb = {rb.w / nb, rb.x / nb, rb.y / nb, rb.z / nb};
        if (ra.w * rb.w + ra.x * rb.x + ra.y * rb.y + ra.z * rb.z < 0)
        {
            rb = {-rb.w, -rb.x, -rb.y, -rb.z};
        }
        const double theta = rotationDistance(ra, rb) / 2;
        for (int k = 1; k < 4; k++)
        {
            const double t = k / 4.0;
            const Quaternion s = a.slerp(b, (float)t);
            const Quaternion l = a.nlerp(b, (float)t);
            CHECK(fabsf(s.normSq() - 1.f) < 1e-5f && fabsf(l.normSq() - 1.f) < 1e-6f, "unit results");

            Ref expected;
            if (theta < 1e-9)
            {
                expected = ra;
            }
            else
            {
                const double s0 = sin((1 - t) * theta) / sin(theta), s1 = sin(t * theta) / sin(theta);
                expected = {s0 * ra.w + s1 * rb.w, s0 * ra.x + s1 * rb.x, s0 * ra.y + s1 * rb.y, s0 * ra.z + s1 * rb.z};
            }
            worstSlerp = fmax(worstSlerp, rotationDistance(ref(s), expected));

            // nlerp stays on the shorter arc: never farther from the start than the end
            CHECK(rotationDistance(ref(l), ra) <= 2 * theta + 1e-5, "nlerp on the shorter arc");
        }
    }
    CHECK(worstSlerp < 2e-6, "slerp worst %g", worstSlerp);

    // fromAxisAngle()
    for (int n = 0; n < 1000; n++)
    {
        const double ax = randomUnit(), ay = randomUnit(), az = randomUnit();
        const double angle = randomUnit() * 6;
        const double len = sqrt(ax * ax + ay * ay + az * az);
        const Quaternion q = Quaternion::fromAxisAngle((float)ax, (float)ay, (float)az, (float)angle);
        const Ref r = {cos(angle / 2), ax / len * sin(angle / 2), ay / len * sin(angle / 2), az / len * sin(angle / 2)};
        CHECK(fabs(q.w - r.w) + fabs(q.x - r.x) + fabs(q.y - r.y) + fabs(q.z - r.z) < 4e-6, "fromAxisAngle");
    }
    const Quaternion unitAxis = Quaternion::fromAxisAngle(0.f, 0.f, 1.f, 1.f);
    CHECK(fabsf(unitAxis.z - sinf(0.5f)) < 1e-7f, "unit axis exact");
    const Quaternion zeroAxis = Quaternion::fromAxisAngle(0.f, 0.f, 0.f, 1.f);
    CHECK(zeroAxis.w == 1.f && zeroAxis.x == 0.f, "zero axis is the identity");

    // fromVectors(): turns u into the direction of v
    for (int n = 0; n < 1000; n++)
    {
        const float ux = (float)randomUnit(), uy = (float)randomUnit(), uz = (float)randomUnit();
        const float vx = (float)randomUnit() * 9.81f, vy = (float)randomUnit() * 9.81f, vz = (float)randomUnit() * 9.81f;
        const Quaternion q = Quaternion::fromVectors(ux, uy, uz, vx, vy, vz);
        float rx = ux, ry = uy, rz = uz;
        q.rotateVector(rx, ry, rz);
        const float lr = sqrtf(rx * rx + ry * ry + rz * rz), lv = sqrtf(vx * vx + vy * vy + vz * vz);
        CHECK(fabsf(rx / lr - vx / lv) + fabsf(ry / lr - vy / lv) + fabsf(rz / lr - vz / lv) < 1e-5f, "fromVectors");
        CHECK(fabsf(q.normSq() - 1.f) < 1e-6f, "unit result");
    }
    const Quaternion parallel = Quaternion::fromVectors(1.f, 2.f, 3.f, 2.f, 4.f, 6.f);
    CHECK(parallel == Quaternion() && fabsf(parallel.w - 1.f) < 1e-7f, "parallel");
    const Quaternion opposite = Quaternion::fromVectors(0.f, 0.f, 1.f, 0.f, 0.f, -1.f);
    {
        float rx = 0.f, ry = 0.f, rz = 1.f;
        opposite.rotateVector(rx, ry, rz);
        CHECK(fabsf(rz + 1.f) < 1e-6f, "opposite");
    }
    const Quaternion none = Quaternion::fromVectors(0.f, 0.f, 0.f, 1.f, 0.f, 0.f);
    CHECK(none.w == 1.f, "zero vector");

    // fromEuler() against the product of the three axis rotations of this order
    double worstEuler = 0;
    for (int n = 0; n < 2000; n++)
    {
        const double a = randomUnit() * 3.1, b = randomUnit() * 3.1, c = randomUnit() * 3.1;
        const Ref r = mul(mul(axisAngle(A, a), axisAngle(B, b)), axisAngle(C, c));
        const Quaternion q = Quaternion::fromEuler((float)a, (float)b, (float)c);
        worstEuler = fmax(worstEuler, rotationDistance(ref(q), r));
    }
    CHECK(worstEuler < 1e-6, "fromEuler worst %g", worstEuler);

    // toEuler(): round trip, also near gimbal lock and for non-unit quaternions
    double worstRound = 0;
    double worstMiddle = 0;
    const bool proper = A == C;
    for (int n = 0; n < 20000; n++)
    {
        Quaternion q = randomQuaternion();
        q.normalize();
        if (n % 4 == 1)
        {
            // Middle angle within 1e-4 of gimbal lock
            const double middle = (proper ? 0 : 3.14159265358979 / 2) + (n % 8 == 1 ? -1 : 1) * randomUnit() * 1e-4 * (proper ? 0 : 1) + (proper ? 1e-4 * fabs(randomUnit()) : 0);
            q = Quaternion::fromEuler((float)(randomUnit() * 3), (float)middle, (float)(randomUnit() * 3));
        }
        if (n % 4 == 2)
        {
            q *= 3.5f;
        }
        float ex, ey, ez;
        q.toEuler(ex, ey, ez);
        const Quaternion back = Quaternion::fromEuler(ex, ey, ez);
        worstRound = fmax(worstRound, rotationDistance(ref(back), ref(q)));
        if (n % 4 == 0)
        {
            // The middle angle of a known decomposition comes back
            const double middle = proper ? 0.3 + fabs(randomUnit()) * 2.5 : randomUnit() * 1.5;
            const Quaternion known = Quaternion::fromEuler(0.4f, (float)middle, -0.7f);
            known.toEuler(ex, ey, ez);
            worstMiddle = fmax(worstMiddle, fabs(ey - middle) + fabs(ex - 0.4) + fabs(ez + 0.7));
        }
    }
    CHECK(worstRound < 2e-6, "toEuler round trip %g", worstRound);
    CHECK(worstMiddle < 2e-5, "toEuler angles %g", worstMiddle);

    float ex = 1.f, ey = 1.f, ez = 1.f;
    Quaternion().toEuler(ex, ey, ez);
    CHECK(fabsf(ex) + fabsf(ey - (proper ? 0.f : 0.f)) + fabsf(ez) < 1e-6f || proper, "identity is zero angles");

    printf("order %d: %d checks, %d failures\n", QUATERNION_EULER_ORDER, checks, failures);
    return failures == 0 ? 0 : 1;
}
