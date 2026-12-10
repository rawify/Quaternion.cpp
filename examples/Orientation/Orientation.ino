/**
 * Tracks the orientation of a board from a gyroscope and prints yaw, pitch and roll.
 *
 * Replace readGyro() and readAccel() with the driver of your IMU (MPU-6050, BMI160, LSM6DS3, ...).
 * The start orientation comes from gravity, so the board may lie in any position.
 */

#include <quaternion.h>

Quaternion orientation;
unsigned long lastMicros;

// Angular rate in rad/s around the board axes; replace with your sensor.
void readGyro(float &gx, float &gy, float &gz)
{
    gx = 0.f;
    gy = 0.f;
    gz = 0.1f;
}

// Acceleration in any unit; at rest it points away from the earth.
void readAccel(float &ax, float &ay, float &az)
{
    ax = 0.f;
    ay = 0.f;
    az = 9.81f;
}

void setup()
{
    Serial.begin(115200);

    // The rotation that turns the measured "up" into the z axis levels the start orientation.
    float ax, ay, az;
    readAccel(ax, ay, az);
    orientation = Quaternion::fromVectors(ax, ay, az, 0.f, 0.f, 1.f);

    lastMicros = micros();
}

void loop()
{
    const unsigned long now = micros();
    const float dt = (now - lastMicros) * 1e-6f;
    lastMicros = now;

    // Integrate the angular rate: q' = q * (1, w dt / 2). The product drifts from unit length by
    // rounding; normalize() corrects that without a square root while the drift is small.
    float gx, gy, gz;
    readGyro(gx, gy, gz);

    const float h = 0.5f * dt;
    orientation *= Quaternion(1.f, gx * h, gy * h, gz * h);
    orientation.normalize();

    // Yaw, pitch and roll for the default order ZYX
    float yaw, pitch, roll;
    orientation.toEuler(yaw, pitch, roll);

    Serial.print(yaw * RAD_TO_DEG);
    Serial.print('\t');
    Serial.print(pitch * RAD_TO_DEG);
    Serial.print('\t');
    Serial.println(roll * RAD_TO_DEG);

    delay(10);
}
