#include "math_ext.h"

#include <math.h>
#include <string.h>

/* HandmadeMath matrices are 16 contiguous floats in column-major order, which is the
   same memory layout sokol_shape.h indexes as m[column][row]. */
_Static_assert(sizeof(HMM_Mat4) == 64, "HMM_Mat4 must be 16 tightly packed floats");
_Static_assert(sizeof(sshape_mat4_t) == 64, "sshape_mat4_t must be 16 tightly packed floats");

/* scalar helpers ------------------------------------------------------------------ */

float ClampF(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

float LerpF(float a, float b, float t) {
    return a + (b - a) * t;
}

float DegToRad(float degrees) {
    return degrees * FS_DEG_TO_RAD;
}

float RadToDeg(float radians) {
    return radians * FS_RAD_TO_DEG;
}

float SmoothStepF(float t) {
    const float x = ClampF(t, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

float SmoothDampF(float current, float target, float* velocity, float smooth_time, float dt) {
    /* Critically damped spring-damper; the exponential approximation below is stable
       for any dt and converges on the target without overshoot. */
    if (smooth_time < 0.0001f) {
        smooth_time = 0.0001f;
    }
    if (dt <= 0.0f) {
        return current;
    }
    const float omega = 2.0f / smooth_time;
    const float x = omega * dt;
    const float exp_term = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
    const float change = current - target;
    const float temp = (*velocity + omega * change) * dt;
    *velocity = (*velocity - omega * temp) * exp_term;
    float result = target + (change + temp) * exp_term;
    if (((target - current) > 0.0f) == (result > target)) {
        result = target;
        *velocity = 0.0f;
    }
    return result;
}

/* vector helpers ------------------------------------------------------------------ */

HMM_Vec3 SafeNormV3(HMM_Vec3 v) {
    /* AGENTS.md section 4.5: never hand raw velocities/analog sticks to HMM_NormV3 */
    if (HMM_LenSqrV3(v) < 1e-8f) {
        return HMM_V3(0.0f, 0.0f, 0.0f);
    }
    return HMM_NormV3(v);
}

HMM_Vec3 Vec3ProjectOnPlane(HMM_Vec3 v, HMM_Vec3 plane_normal) {
    const HMM_Vec3 n = SafeNormV3(plane_normal);
    return HMM_SubV3(v, HMM_MulV3F(n, HMM_DotV3(v, n)));
}

HMM_Vec3 Vec3Reflect(HMM_Vec3 v, HMM_Vec3 normal) {
    const HMM_Vec3 n = SafeNormV3(normal);
    return HMM_SubV3(v, HMM_MulV3F(n, 2.0f * HMM_DotV3(v, n)));
}

float Vec3Component(HMM_Vec3 v, HMM_Vec3 dir) {
    return HMM_DotV3(v, SafeNormV3(dir));
}

/* rotation helpers --------------------------------------------------------------- */

HMM_Quat QuatFromToRotation(HMM_Vec3 from, HMM_Vec3 to) {
    const HMM_Vec3 f = SafeNormV3(from);
    const HMM_Vec3 t = SafeNormV3(to);
    if (HMM_LenSqrV3(f) < 1e-8f || HMM_LenSqrV3(t) < 1e-8f) {
        return HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
    }
    const float d = ClampF(HMM_DotV3(f, t), -1.0f, 1.0f);
    if (d > 1.0f - 1e-6f) {
        return HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
    }
    if (d < -1.0f + 1e-6f) {
        /* antiparallel: 180 degree turn around any perpendicular axis */
        HMM_Vec3 axis = HMM_Cross(f, HMM_V3(1.0f, 0.0f, 0.0f));
        if (HMM_LenSqrV3(axis) < 1e-6f) {
            axis = HMM_Cross(f, HMM_V3(0.0f, 1.0f, 0.0f));
        }
        if (HMM_LenSqrV3(axis) < 1e-6f) {
            return HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
        }
        axis = HMM_NormV3(axis);
        return HMM_Q(axis.X, axis.Y, axis.Z, 0.0f);
    }
    /* general case: q = normalize((cross(f,t), 1 + dot(f,t))) */
    const HMM_Vec3 c = HMM_Cross(f, t);
    return HMM_NormQ(HMM_Q(c.X, c.Y, c.Z, 1.0f + d));
}

HMM_Quat QuatFromAxisAngle(HMM_Vec3 axis, float angle) {
    const HMM_Vec3 n = SafeNormV3(axis);
    if (HMM_LenSqrV3(n) < 1e-8f) {
        return HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
    }
    /* delegate to HandmadeMath: its right-handed convention matches
       HMM_Rotate_RH and HMM_QToM4, which is what the renderer relies on */
    return HMM_QFromAxisAngle_RH(n, angle);
}

/* builds a unit quaternion from an orthonormal basis supplied as basis columns */
static HMM_Quat fs_quat_from_basis(HMM_Vec3 x_axis, HMM_Vec3 y_axis, HMM_Vec3 z_axis) {
    const float m00 = x_axis.X, m10 = x_axis.Y, m20 = x_axis.Z;
    const float m01 = y_axis.X, m11 = y_axis.Y, m21 = y_axis.Z;
    const float m02 = z_axis.X, m12 = z_axis.Y, m22 = z_axis.Z;
    const float trace = m00 + m11 + m22;
    HMM_Quat q;
    if (trace > 0.0f) {
        const float s = sqrtf(trace + 1.0f) * 2.0f;
        q = HMM_Q((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s);
    } else if (m00 > m11 && m00 > m22) {
        const float s = sqrtf(1.0f + m00 - m11 - m22) * 2.0f;
        q = HMM_Q(0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
    } else if (m11 > m22) {
        const float s = sqrtf(1.0f + m11 - m00 - m22) * 2.0f;
        q = HMM_Q((m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s);
    } else {
        const float s = sqrtf(1.0f + m22 - m00 - m11) * 2.0f;
        q = HMM_Q((m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s);
    }
    return HMM_NormQ(q);
}

HMM_Quat QuatLookRotation(HMM_Vec3 forward, HMM_Vec3 up) {
    const HMM_Vec3 f = SafeNormV3(forward);
    if (HMM_LenSqrV3(f) < 1e-8f) {
        return HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
    }
    HMM_Vec3 u = SafeNormV3(up);
    if (HMM_LenSqrV3(u) < 1e-8f) {
        u = HMM_V3(0.0f, 1.0f, 0.0f);
    }
    /* right-handed basis: right = up x forward, corrected up = forward x right */
    HMM_Vec3 right = SafeNormV3(HMM_Cross(u, f));
    if (HMM_LenSqrV3(right) < 1e-8f) {
        /* forward parallel to up: pick an arbitrary perpendicular reference */
        HMM_Vec3 alt = (fabsf(f.Y) < 0.9f) ? HMM_V3(0.0f, 1.0f, 0.0f) : HMM_V3(1.0f, 0.0f, 0.0f);
        alt = HMM_SubV3(alt, HMM_MulV3F(f, HMM_DotV3(alt, f)));
        right = SafeNormV3(HMM_Cross(alt, f));
    }
    const HMM_Vec3 real_up = HMM_Cross(f, right);
    return fs_quat_from_basis(right, real_up, f);
}

/* interop ------------------------------------------------------------------------ */

sshape_mat4_t SshapeMat4FromHMM(HMM_Mat4 m) {
    sshape_mat4_t result;
    memcpy(&result.m[0][0], &m, sizeof(float) * 16u);
    return result;
}
