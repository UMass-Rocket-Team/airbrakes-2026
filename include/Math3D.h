#pragma once

#include <Arduino.h>
#include <math.h>

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& r) const { return Vec3{x + r.x, y + r.y, z + r.z}; }
    Vec3 operator-(const Vec3& r) const { return Vec3{x - r.x, y - r.y, z - r.z}; }
    Vec3 operator*(float s) const { return Vec3{x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return Vec3{x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& r) { x += r.x; y += r.y; z += r.z; return *this; }
    Vec3& operator-=(const Vec3& r) { x -= r.x; y -= r.y; z -= r.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }

    float norm2() const { return x*x + y*y + z*z; }
    float norm() const { return sqrtf(norm2()); }

    Vec3 normalized(float eps = 1e-6f) const {
        const float n = norm();
        if (n < eps) return Vec3{};
        return *this / n;
    }

    static float dot(const Vec3& a, const Vec3& b) {
        return a.x*b.x + a.y*b.y + a.z*b.z;
    }

    static Vec3 cross(const Vec3& a, const Vec3& b) {
        return Vec3{
            a.y*b.z - a.z*b.y,
            a.z*b.x - a.x*b.z,
            a.x*b.y - a.y*b.x
        };
    }
};

struct Quaternion {
    // Quaternion maps body-frame vectors into world-frame vectors.
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    Quaternion() = default;
    Quaternion(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    Quaternion operator*(const Quaternion& r) const {
        return Quaternion{
            w*r.w - x*r.x - y*r.y - z*r.z,
            w*r.x + x*r.w + y*r.z - z*r.y,
            w*r.y - x*r.z + y*r.w + z*r.x,
            w*r.z + x*r.y - y*r.x + z*r.w
        };
    }

    Quaternion conjugate() const { return Quaternion{w, -x, -y, -z}; }

    void normalize(float eps = 1e-9f) {
        const float n = sqrtf(w*w + x*x + y*y + z*z);
        if (n < eps) {
            w = 1.0f; x = 0.0f; y = 0.0f; z = 0.0f;
            return;
        }
        w /= n; x /= n; y /= n; z /= n;
    }

    Vec3 rotate(const Vec3& v_body) const {
        const Quaternion v{0.0f, v_body.x, v_body.y, v_body.z};
        const Quaternion out = (*this) * v * this->conjugate();
        return Vec3{out.x, out.y, out.z};
    }

    Vec3 inverseRotate(const Vec3& v_world) const {
        const Quaternion v{0.0f, v_world.x, v_world.y, v_world.z};
        const Quaternion out = this->conjugate() * v * (*this);
        return Vec3{out.x, out.y, out.z};
    }

    void integrateGyroRadps(const Vec3& gyro_radps, float dt_s) {
        // q_dot = 0.5 * q * omega_body
        const Quaternion omega{0.0f, gyro_radps.x, gyro_radps.y, gyro_radps.z};
        const Quaternion qdot = (*this) * omega;
        w += 0.5f * qdot.w * dt_s;
        x += 0.5f * qdot.x * dt_s;
        y += 0.5f * qdot.y * dt_s;
        z += 0.5f * qdot.z * dt_s;
        normalize();
    }
};

struct EulerAnglesRad {
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
};

inline EulerAnglesRad quaternionToEuler(const Quaternion& q) {
    EulerAnglesRad e;

    const float sinr_cosp = 2.0f * (q.w*q.x + q.y*q.z);
    const float cosr_cosp = 1.0f - 2.0f * (q.x*q.x + q.y*q.y);
    e.roll = atan2f(sinr_cosp, cosr_cosp);

    const float sinp = 2.0f * (q.w*q.y - q.z*q.x);
    if (fabsf(sinp) >= 1.0f) {
        e.pitch = copysignf(PI / 2.0f, sinp);
    } else {
        e.pitch = asinf(sinp);
    }

    const float siny_cosp = 2.0f * (q.w*q.z + q.x*q.y);
    const float cosy_cosp = 1.0f - 2.0f * (q.y*q.y + q.z*q.z);
    e.yaw = atan2f(siny_cosp, cosy_cosp);

    return e;
}

inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}
