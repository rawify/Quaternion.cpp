// Compiled with the strict warning flags: every inline function of the header is used here.
#include "../quaternion.h"

float headerCheck(Quaternion a, const Quaternion &b, float s, float &vx, float &vy, float &vz)
{
    Quaternion q = a * b + a - b;
    q += a;
    q -= b;
    q *= s;
    q *= b;
    q = -q * s;
    q = s * q;
    q.normalize();
    q = q.conjugate() * q.inverse();
    q.rotateVector(vx, vy, vz);
    float m[9];
    q.toMatrix(m);
    Quaternion::rotateVector(m, vx, vy, vz);
    Quaternion::rotateVectorInverse(m, vx, vy, vz);
    q = q.nlerp(a, s);
    return q.dot(a) + q.norm() + q.normSq() + Quaternion::inverseSqrt(s) + (q == a ? 1.f : 0.f) + (q != b ? 1.f : 0.f);
}
