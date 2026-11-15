#ifndef FS_MATH_EXT_H
#define FS_MATH_EXT_H

/*
    math_ext.h -- safe wrappers and game math helpers built on HandmadeMath.h.

    Rules enforced here (AGENTS.md section 4):
      - Radians only, never HANDMADE_MATH_USE_DEGREES.
      - Every float literal carries the `f` suffix so C11 _Generic picks the
        float overloads instead of failing on `double`.
      - HMM_Mul() is component-wise (Hadamard) multiplication: always use
        HMM_Dot()/HMM_Cross() for dot/cross products.
      - Never call HMM_NormV3 on unvalidated vectors: use SafeNormV3().
*/

#include "HandmadeMath.h"
/* sokol_shape.h requires sokol_gfx.h to be included first (declaration mode
   only here: the actual implementations live in src/sokol_impl.m) */
#include "sokol_gfx.h"
#include "sokol_shape.h"

#define FS_PI          3.14159265358979323846f
#define FS_TWO_PI      6.28318530717958647692f
#define FS_HALF_PI     1.57079632679489661923f
#define FS_DEG_TO_RAD  0.01745329251994329577f
#define FS_RAD_TO_DEG  57.29577951308232087680f

/* scalar helpers ------------------------------------------------------------------ */

float ClampF(float v, float lo, float hi);
float LerpF(float a, float b, float t);
float DegToRad(float degrees);
float RadToDeg(float radians);

/* smooth 0..1 Hermite ramp; the input is clamped to [0,1] */
float SmoothStepF(float t);

/*
    Critically damped spring-damper (Unity-style SmoothDamp). `velocity` is an
    in/out accumulator that must be zero-initialized when motion starts.
    `smooth_time` is the approximate time (in seconds) to reach the target.
*/
float SmoothDampF(float current, float target, float* velocity, float smooth_time, float dt);

/* vector helpers ---------------------------------------------------------------- */

/* Returns (0,0,0) for degenerate input instead of NaNs (AGENTS.md section 4.5). */
HMM_Vec3 SafeNormV3(HMM_Vec3 v);

/* Removes the component of `v` along `plane_normal` (v - n * dot(v,n)). */
HMM_Vec3 Vec3ProjectOnPlane(HMM_Vec3 v, HMM_Vec3 plane_normal);

/* Mirror reflection: v - 2 * n * dot(v, n). `normal` is expected normalized. */
HMM_Vec3 Vec3Reflect(HMM_Vec3 v, HMM_Vec3 normal);

/* Per-axis component of a vector along a (normalized) direction. */
float Vec3Component(HMM_Vec3 v, HMM_Vec3 dir);

/* rotation helpers ------------------------------------------------------------- */

/*
    Shortest-arc rotation taking `from` to `to` (both are normalized internally).
    Any degenerate or antiparallel case is handled explicitly so the result is
    always a valid unit quaternion (never NaN).
*/
HMM_Quat QuatFromToRotation(HMM_Vec3 from, HMM_Vec3 to);

/*
    Look rotation for an object whose local +X is "right", +Y is "up" and
    +Z is "forward": the resulting quaternion maps local +Z onto `forward`.
*/
HMM_Quat QuatLookRotation(HMM_Vec3 forward, HMM_Vec3 up);

/* Unit quaternion for a rotation of `angle` radians about `axis`. */
HMM_Quat QuatFromAxisAngle(HMM_Vec3 axis, float angle);

/* interop helpers -------------------------------------------------------------- */

/*
    Converts a HandmadeMath column-major matrix (HMM_Mat4) into the matrix
    layout expected by sokol_shape.h.

    HandmadeMath stores columns contiguously (Column[0].X..W, Column[1].X..W, ...)
    which is exactly how sokol_shape indexes its `m[column][row]` matrix, so this
    is a straight 64-byte copy -- assert-guarded so it can never silently break.
*/
sshape_mat4_t SshapeMat4FromHMM(HMM_Mat4 m);

#endif /* FS_MATH_EXT_H */
