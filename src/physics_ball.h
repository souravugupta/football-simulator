#ifndef FS_PHYSICS_BALL_H
#define FS_PHYSICS_BALL_H

/*
    physics_ball.h -- custom analytical football (soccer ball) physics.

    Pure C11 with no rendering or application dependencies, so the simulation can
    be stepped headlessly (see physics_ball_selftest(), driven by the app's
    `--selftest` command line flag). Implements AGENTS.md section 5.A:

      1. gravity + aerodynamic drag with a speed dependent C_d
      2. Magnus effect  F_m = S_m * cross(omega, v)
         (topspin dips, sidespin curls, backspin floats)
      3. turf bounce with a contact-patch friction impulse that couples linear
         and angular velocity (backspin checks the ball, topspin drives it on)
      4. rolling resistance plus the rolling constraint
         omega = cross((0,1,0), v_horiz) / R

    Units are strict SI: metres, seconds, kilograms, radians.
    World space: right-handed, Y up, pitch on the Y = 0 plane.
*/

#include <stdbool.h>
#include "HandmadeMath.h"

#define FS_BALL_RADIUS     0.11f        /* m */
#define FS_BALL_MASS       0.43f        /* kg */
#define FS_BALL_GRAVITY    9.81f        /* m/s^2 */

/* A launch archetype. Spin intent is expressed independently of the travel
   direction so the same preset works for any aim:
     spin_top  > 0 -> topspin (forward roll)   < 0 -> backspin
     spin_side > 0 -> rotation about world +Y (a +X travelling ball curls
                     towards -Z), negative mirrors it                          */
typedef struct fs_ball_preset_t {
    const char* name;
    float speed;        /* m/s          */
    float elevation;    /* radians      */
    float spin_top;     /* rad/s        */
    float spin_side;    /* rad/s        */
} fs_ball_preset_t;

/* the six debug-launcher presets (shared by the app and by the self test) */
#define FS_BALL_PRESET_COUNT 6
extern const fs_ball_preset_t FS_BALL_PRESETS[FS_BALL_PRESET_COUNT];

/* Tunables; the defaults are physically motivated and are validated against
   real-world ranges by physics_ball_selftest(). */
typedef struct fs_ball_params_t {
    float radius;               /* 0.11 m                                    */
    float mass;                 /* 0.43 kg                                   */
    float gravity;              /* 9.81 m/s^2                                */
    float air_density;          /* 1.225 kg/m^3                              */
    float drag_coeff_slow;      /* 0.45 below the drag crisis               */
    float drag_coeff_fast;      /* 0.24 above it                             */
    float drag_crisis_lo;       /* 14.0 m/s                                  */
    float drag_crisis_hi;       /* 20.0 m/s                                  */
    float magnus_coefficient;   /* S_m: F_m = S_m * cross(omega, v)          */
    float restitution;          /* 0.62 normal bounce restitution            */
    float bounce_speed_threshold; /* min |v_y| to bounce instead of settle   */
    float tangential_friction;  /* Coulomb mu for the turf contact patch     */
    float rolling_resistance;   /* deceleration while rolling, in g          */
    float spin_decay_tau;       /* s; exponential spin decay in the air      */
    float rest_speed;           /* m/s below which a grounded ball sleeps    */
    float rest_spin;            /* rad/s below which a sleeping ball spins 0 */
    float ground_tolerance;     /* m: contact band above the turf            */
} fs_ball_params_t;

typedef struct fs_ball_t {
    HMM_Vec3 pos;               /* centre of mass                            */
    HMM_Vec3 vel;               /* linear velocity (m/s)                     */
    HMM_Vec3 omega;             /* angular velocity (rad/s)                  */
    HMM_Quat orientation;       /* rigid body orientation (used for drawing) */
    bool at_rest;               /* sleeping: integration is skipped          */

    /* diagnostics, also used by the self test */
    int bounce_count;
    float last_bounce_speed;    /* |v_horiz| right after the last bounce     */
} fs_ball_t;

fs_ball_params_t physics_ball_default_params(void);

/* Places the ball at rest at `pos` (callers pass y = radius to sit on the turf). */
void physics_ball_reset(fs_ball_t* ball, HMM_Vec3 pos);

/* Impulse based kick entry point (N*s) plus its point of application relative to
   the centre of mass -- used by the launcher now and by the player in M5. */
void physics_ball_apply_impulse(fs_ball_t* ball, HMM_Vec3 impulse, HMM_Vec3 contact_offset);

/* Launches the ball from `from` towards `toward` with the given speed, launch
   elevation and spin intent. `from`/`toward` only supply the horizontal axis. */
void physics_ball_launch(fs_ball_t* ball, HMM_Vec3 from, HMM_Vec3 toward,
                         float speed, float elevation, float spin_top, float spin_side);

/* Same, but driven by a preset with optional power/spin scaling (the debug
   launcher uses 1.0 / 1.0). */
void physics_ball_launch_preset(fs_ball_t* ball, const fs_ball_preset_t* preset,
                                HMM_Vec3 from, HMM_Vec3 toward,
                                float speed_scale, float spin_scale);

/* Advances the ball by one fixed simulation step. Fast balls are split into up
   to four sub-steps so the trajectory stays accurate. */
void physics_ball_step(fs_ball_t* ball, const fs_ball_params_t* params, float dt);

/* Velocity of the material point that touches the ground (zero while rolling). */
HMM_Vec3 physics_ball_contact_patch_velocity(const fs_ball_t* ball, const fs_ball_params_t* params);

/* Mechanical energy (linear + rotational + potential). Drag and friction can
   only decrease it, which is what the self test asserts. */
float physics_ball_energy(const fs_ball_t* ball, const fs_ball_params_t* params);

/*
    Headless verification entry point: runs a set of scripted kicks and checks
    physically meaningful invariants (no NaN, plausible carry distances, curl
    magnitude and mirrored sign, backspin-check vs topspin-drive, rolling
    distance, monotonic energy while airborne). Prints a report and returns the
    number of failed checks (0 == everything passed).
*/
int physics_ball_selftest(void);

#endif /* FS_PHYSICS_BALL_H */
