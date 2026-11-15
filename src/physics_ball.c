#include "physics_ball.h"
#include "math_ext.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* -------------------------------------------------------------------------------
   Debug launcher presets (AGENTS.md section 5.6: fire incoming balls with
   configurable topspin / backspin / sidespin towards the centre spot).
   ------------------------------------------------------------------------------- */
const fs_ball_preset_t FS_BALL_PRESETS[FS_BALL_PRESET_COUNT] = {
    /*  name             speed   elevation   topspin   sidespin  */
    { .name = "ground pass",  .speed = 12.0f, .elevation = 0.0349f, .spin_top =  25.0f, .spin_side =   0.0f },
    { .name = "driven shot",  .speed = 30.0f, .elevation = 0.1396f, .spin_top =  18.0f, .spin_side =   0.0f },
    { .name = "dipping shot", .speed = 26.0f, .elevation = 0.2443f, .spin_top =  90.0f, .spin_side =   0.0f },
    { .name = "backspin lob", .speed = 16.0f, .elevation = 0.5236f, .spin_top = -60.0f, .spin_side =   0.0f },
    /* the curl/cross presets launch higher so the Magnus curve has time to bend
       the flight (a flat 6 degree drive would barely deviate) */
    { .name = "curl left",    .speed = 20.0f, .elevation = 0.3491f, .spin_top =  15.0f, .spin_side =  90.0f },
    { .name = "curl right",   .speed = 20.0f, .elevation = 0.3491f, .spin_top =  15.0f, .spin_side = -90.0f },
};

fs_ball_params_t physics_ball_default_params(void) {
    return (fs_ball_params_t){
        .radius = FS_BALL_RADIUS,
        .mass = FS_BALL_MASS,
        .gravity = FS_BALL_GRAVITY,
        .air_density = 1.225f,
        /* C_d for a football: ~0.45 below the drag crisis, ~0.24 above it. That
           puts the terminal velocity at ~20 m/s (slow branch) / ~27 m/s (fast
           branch), matching real match-play measurements. */
        .drag_coeff_slow = 0.45f,
        .drag_coeff_fast = 0.24f,
        .drag_crisis_lo = 14.0f,
        .drag_crisis_hi = 20.0f,
        /* S_m [kg*m/rad] is the lumped form of 0.5*rho*C_l*A*v^2 with
           C_l ~ 0.9 * (R*omega/v). */
        .magnus_coefficient = 0.0022f,
        .restitution = 0.62f,
        .bounce_speed_threshold = 0.20f,
        /* grass grips a bouncing ball much harder than a hard surface does, and
           a rolling ball on natural turf loses ~1 m/s per second */
        .tangential_friction = 0.70f,
        .rolling_resistance = 0.10f,
        .spin_decay_tau = 15.0f,
        .rest_speed = 0.05f,
        .rest_spin = 0.20f,
        .ground_tolerance = 1e-4f,
    };
}

void physics_ball_reset(fs_ball_t* ball, HMM_Vec3 pos) {
    memset(ball, 0, sizeof(*ball));
    ball->pos = pos;
    ball->orientation = HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
    ball->at_rest = true;
}

void physics_ball_apply_impulse(fs_ball_t* ball, HMM_Vec3 impulse, HMM_Vec3 contact_offset) {
    /* solid sphere: I = 2/5 * m * R^2 */
    const float inertia = 0.4f * FS_BALL_MASS * FS_BALL_RADIUS * FS_BALL_RADIUS;
    ball->vel = HMM_AddV3(ball->vel, HMM_DivV3F(impulse, FS_BALL_MASS));
    ball->omega = HMM_AddV3(ball->omega, HMM_DivV3F(HMM_Cross(contact_offset, impulse), inertia));
    ball->at_rest = false;
}

void physics_ball_launch(fs_ball_t* ball, HMM_Vec3 from, HMM_Vec3 toward,
                         float speed, float elevation, float spin_top, float spin_side) {
    const HMM_Vec3 up = HMM_V3(0.0f, 1.0f, 0.0f);
    HMM_Vec3 forward = SafeNormV3(Vec3ProjectOnPlane(HMM_SubV3(toward, from), up));
    if (HMM_LenSqrV3(forward) < 1e-8f) {
        forward = HMM_V3(1.0f, 0.0f, 0.0f);
    }
    /* topspin rotates about the lateral axis l = up x forward, so a positive
       spin_top always means "forward roll" regardless of the travel direction */
    const HMM_Vec3 lateral = SafeNormV3(HMM_Cross(up, forward));
    const HMM_Vec3 dir = HMM_AddV3(HMM_MulV3F(forward, cosf(elevation)),
                                   HMM_MulV3F(up, sinf(elevation)));

    ball->pos = from;
    ball->vel = HMM_MulV3F(dir, speed);
    ball->omega = HMM_AddV3(HMM_MulV3F(lateral, spin_top), HMM_MulV3F(up, spin_side));
    ball->orientation = HMM_Q(0.0f, 0.0f, 0.0f, 1.0f);
    ball->at_rest = false;
    ball->bounce_count = 0;
    ball->last_bounce_speed = 0.0f;
}

void physics_ball_launch_preset(fs_ball_t* ball, const fs_ball_preset_t* preset,
                                HMM_Vec3 from, HMM_Vec3 toward,
                                float speed_scale, float spin_scale) {
    physics_ball_launch(ball, from, toward,
                        preset->speed * speed_scale,
                        preset->elevation,
                        preset->spin_top * spin_scale,
                        preset->spin_side * spin_scale);
}

/* -------------------------------------------------------------------------------
   internal helpers
   ------------------------------------------------------------------------------- */

static float ball_drag_coefficient(float speed, const fs_ball_params_t* params) {
    if (speed <= params->drag_crisis_lo) {
        return params->drag_coeff_slow;
    }
    if (speed >= params->drag_crisis_hi) {
        return params->drag_coeff_fast;
    }
    const float t = SmoothStepF((speed - params->drag_crisis_lo) /
                                (params->drag_crisis_hi - params->drag_crisis_lo));
    return LerpF(params->drag_coeff_slow, params->drag_coeff_fast, t);
}

HMM_Vec3 physics_ball_contact_patch_velocity(const fs_ball_t* ball, const fs_ball_params_t* params) {
    /* v_patch = v_cm + omega x (centre -> contact point) */
    const HMM_Vec3 contact_offset = HMM_V3(0.0f, -params->radius, 0.0f);
    return HMM_AddV3(ball->vel, HMM_Cross(ball->omega, contact_offset));
}

float physics_ball_energy(const fs_ball_t* ball, const fs_ball_params_t* params) {
    const float inertia = 0.4f * params->mass * params->radius * params->radius;
    const float kinetic_linear = 0.5f * params->mass * HMM_LenSqrV3(ball->vel);
    const float kinetic_spin = 0.5f * inertia * HMM_LenSqrV3(ball->omega);
    /* potential energy referenced to the ball resting on the turf */
    const float potential = params->mass * params->gravity * (ball->pos.Y - params->radius);
    return kinetic_linear + kinetic_spin + potential;
}

static void ball_integrate_orientation(fs_ball_t* ball, float h) {
    const float omega_len = HMM_LenV3(ball->omega);
    if (omega_len < 1e-5f) {
        return;
    }
    const HMM_Vec3 axis = HMM_DivV3F(ball->omega, omega_len);
    const HMM_Quat spin = QuatFromAxisAngle(axis, omega_len * h);
    ball->orientation = HMM_NormQ(HMM_MulQ(spin, ball->orientation));
}

/*
    Turf contact, two regimes:

      - descending fast enough -> bounce: normal restitution reverses v_y and a
        Coulomb-limited tangential impulse is applied at the contact patch. The
        impulse is fed into BOTH the linear and the angular velocity, which is
        what makes backspin check the ball and topspin drive it on (AGENTS 5.A.3).
      - otherwise -> the ball is on the turf: sliding friction bleeds the patch
        velocity down until the rolling condition
        `omega = cross((0,1,0), v_horiz) / R` holds, after which rolling
        resistance decelerates the ball (AGENTS 5.A.4).

    Both friction impulses are energy dissipating, so mechanical energy can only
    ever decrease (the self test asserts this while the ball is airborne).
*/
static void ball_resolve_ground(fs_ball_t* ball, const fs_ball_params_t* params, float h) {
    const float r = params->radius;
    if (ball->pos.Y > (r + params->ground_tolerance)) {
        return;
    }
    ball->pos.Y = r;

    const HMM_Vec3 contact_offset = HMM_V3(0.0f, -r, 0.0f);
    const float inertia = 0.4f * params->mass * r * r;
    /* effective mass for a tangential impulse at the contact point:
       1/m_eff = 1/m + R*R/I  ->  m_eff = m / 3.5 for a solid sphere */
    const float m_eff = params->mass / 3.5f;

    if (ball->vel.Y < -params->bounce_speed_threshold) {
        /* ---- bounce ---- */
        const float v_in = -ball->vel.Y;
        const float jn = params->mass * (1.0f + params->restitution) * v_in;
        ball->vel.Y = v_in * params->restitution;

        const HMM_Vec3 v_patch = physics_ball_contact_patch_velocity(ball, params);
        const HMM_Vec3 v_tangential = HMM_V3(v_patch.X, 0.0f, v_patch.Z);
        const float v_tangential_len = HMM_LenV3(v_tangential);
        if (v_tangential_len > 1e-4f) {
            const float jt = fminf(m_eff * v_tangential_len,
                                   params->tangential_friction * jn);
            const HMM_Vec3 impulse = HMM_MulV3F(HMM_DivV3F(v_tangential, v_tangential_len), -jt);
            ball->vel = HMM_AddV3(ball->vel, HMM_DivV3F(impulse, params->mass));
            ball->omega = HMM_AddV3(ball->omega,
                                    HMM_DivV3F(HMM_Cross(contact_offset, impulse), inertia));
        }
        ball->bounce_count++;
        ball->last_bounce_speed = HMM_LenV3(HMM_V3(ball->vel.X, 0.0f, ball->vel.Z));
        return;
    }

    /* ---- grounded/rolling ---- */
    ball->vel.Y = 0.0f;

    const HMM_Vec3 v_patch = physics_ball_contact_patch_velocity(ball, params);
    const HMM_Vec3 v_tangential = HMM_V3(v_patch.X, 0.0f, v_patch.Z);
    const float v_tangential_len = HMM_LenV3(v_tangential);
    const float rolling_tolerance = 0.02f;

    if (v_tangential_len > rolling_tolerance) {
        /* sliding: Coulomb friction, limited by the normal load over this step */
        const float jt = fminf(m_eff * v_tangential_len,
                               params->tangential_friction * params->mass * params->gravity * h);
        const HMM_Vec3 impulse = HMM_MulV3F(HMM_DivV3F(v_tangential, v_tangential_len), -jt);
        ball->vel = HMM_AddV3(ball->vel, HMM_DivV3F(impulse, params->mass));
        ball->omega = HMM_AddV3(ball->omega,
                                HMM_DivV3F(HMM_Cross(contact_offset, impulse), inertia));
    } else {
        /* rolling: synchronize the spin with the linear velocity */
        ball->omega = HMM_DivV3F(HMM_Cross(HMM_V3(0.0f, 1.0f, 0.0f), ball->vel), r);
    }

    /* rolling resistance */
    const HMM_Vec3 v_horizontal = HMM_V3(ball->vel.X, 0.0f, ball->vel.Z);
    const float v_horizontal_len = HMM_LenV3(v_horizontal);
    if (v_horizontal_len > 1e-5f) {
        const float deceleration = params->rolling_resistance * params->gravity * h;
        const float new_len = (v_horizontal_len > deceleration)
                            ? (v_horizontal_len - deceleration)
                            : 0.0f;
        ball->vel = HMM_MulV3F(HMM_DivV3F(v_horizontal, v_horizontal_len), new_len);
    } else {
        ball->vel = HMM_V3(0.0f, 0.0f, 0.0f);
    }

    /* put a settled ball to sleep */
    if ((HMM_LenV3(ball->vel) < params->rest_speed) &&
        (HMM_LenV3(ball->omega) < params->rest_spin)) {
        ball->vel = HMM_V3(0.0f, 0.0f, 0.0f);
        ball->omega = HMM_V3(0.0f, 0.0f, 0.0f);
        ball->at_rest = true;
    }
}


/* -------------------------------------------------------------------------------
   Fixed-timestep integration (AGENTS.md 5.A): semi-implicit Euler at 120 Hz,
   split into up to four sub-steps for fast balls so the arc stays accurate.
   ------------------------------------------------------------------------------- */
void physics_ball_step(fs_ball_t* ball, const fs_ball_params_t* params, float dt) {
    if ((ball == NULL) || (params == NULL) || (dt <= 0.0f) || ball->at_rest) {
        return;
    }
    const float speed = HMM_LenV3(ball->vel);
    int substeps = 1 + (int)(speed / 20.0f);
    if (substeps < 1) {
        substeps = 1;
    }
    if (substeps > 4) {
        substeps = 4;
    }
    const float h = dt / (float)substeps;
    const float front_area = FS_PI * params->radius * params->radius;

    for (int i = 0; i < substeps; i++) {
        const float v = HMM_LenV3(ball->vel);
        /* gravity + drag (speed dependent C_d) + Magnus */
        const float cd = ball_drag_coefficient(v, params);
        const HMM_Vec3 drag = HMM_MulV3F(ball->vel,
                                         -0.5f * params->air_density * cd * front_area * v);
        const HMM_Vec3 magnus = HMM_MulV3F(HMM_Cross(ball->omega, ball->vel),
                                           params->magnus_coefficient);
        const HMM_Vec3 force = HMM_AddV3(HMM_AddV3(drag, magnus),
                                         HMM_V3(0.0f, -params->mass * params->gravity, 0.0f));
        ball->vel = HMM_AddV3(ball->vel, HMM_MulV3F(force, h / params->mass));
        ball->pos = HMM_AddV3(ball->pos, HMM_MulV3F(ball->vel, h));

        /* slow exponential spin decay in the air */
        if (params->spin_decay_tau > 0.01f) {
            ball->omega = HMM_MulV3F(ball->omega, expf(-h / params->spin_decay_tau));
        }
        ball_integrate_orientation(ball, h);
        ball_resolve_ground(ball, params, h);
        if (ball->at_rest) {
            break;
        }
    }
}

/* -------------------------------------------------------------------------------
   Headless self test (run by the app with --selftest)

   Scripted kicks are simulated and checked against physical invariants: the ball
   must stay finite, lose mechanical energy while airborne, never sink through the
   turf, and produce plausible carry / curl / roll numbers.
   ------------------------------------------------------------------------------- */

typedef struct ball_run_result_t {
    float flight_time;              /* s, launch until the first bounce         */
    float carry;                    /* m, horizontal distance to first bounce   */
    float apex;                     /* m, highest point above the turf          */
    float lateral;                  /* m, signed sideways drift at 1st bounce   */
    float speed_after_first_bounce; /* m/s, horizontal speed after that bounce  */
    float total_distance;           /* m, horizontal distance travelled         */
    float rest_time;                /* s, until the ball fell asleep            */
    float speed_at_30m;             /* m/s, speed once 30 m of ground is covered*/
    bool rested;
    bool finite;
    bool energy_ok;                 /* energy never increases while airborne    */
    bool spin_monotone;             /* |omega| never increases while airborne   */
    bool never_sunk;                /* never penetrates the turf                */
} ball_run_result_t;

static ball_run_result_t ball_run(fs_ball_t ball, const fs_ball_params_t* params,
                                  HMM_Vec3 origin, HMM_Vec3 launch_dir, float max_time) {
    ball_run_result_t res;
    memset(&res, 0, sizeof(res));
    res.finite = true;
    res.energy_ok = true;
    res.spin_monotone = true;
    res.never_sunk = true;

    const float dt = 1.0f / 120.0f;
    const int max_steps = (int)(max_time / dt);
    const HMM_Vec3 up = HMM_V3(0.0f, 1.0f, 0.0f);
    /* positive drift is measured along cross(up, launch_dir) */
    const HMM_Vec3 lateral_axis = SafeNormV3(HMM_Cross(up, launch_dir));
    float prev_air_energy = -1.0f;
    float prev_air_spin = -1.0f;
    int last_bounce_count = ball.bounce_count;

    for (int step = 0; step < max_steps; step++) {
        physics_ball_step(&ball, params, dt);
        const float t = (float)(step + 1) * dt;

        if (!isfinite(ball.pos.X) || !isfinite(ball.pos.Y) || !isfinite(ball.pos.Z) ||
            !isfinite(ball.vel.X) || !isfinite(ball.vel.Y) || !isfinite(ball.vel.Z) ||
            !isfinite(ball.omega.X) || !isfinite(ball.omega.Y) || !isfinite(ball.omega.Z)) {
            res.finite = false;
            break;
        }
        if (ball.pos.Y < (params->radius - 1e-3f)) {
            res.never_sunk = false;
        }

        const bool airborne = ball.pos.Y > (params->radius + 0.02f);
        if (airborne) {
            const float energy = physics_ball_energy(&ball, params);
            if ((prev_air_energy >= 0.0f) && (energy > (prev_air_energy + 1e-3f))) {
                res.energy_ok = false;
            }
            prev_air_energy = energy;

            const float spin = HMM_LenV3(ball.omega);
            if ((prev_air_spin >= 0.0f) && (spin > (prev_air_spin + 1e-4f))) {
                res.spin_monotone = false;
            }
            prev_air_spin = spin;
        } else {
            prev_air_energy = -1.0f;
            prev_air_spin = -1.0f;
        }

        if (ball.bounce_count > last_bounce_count) {
            if (ball.bounce_count == 1) {
                const HMM_Vec3 travelled = HMM_SubV3(ball.pos, origin);
                res.flight_time = t;
                res.carry = HMM_LenV3(HMM_V3(travelled.X, 0.0f, travelled.Z));
                res.lateral = HMM_DotV3(travelled, lateral_axis);
            }
            res.speed_after_first_bounce = ball.last_bounce_speed;
            last_bounce_count = ball.bounce_count;
        }

        const float height = ball.pos.Y - params->radius;
        if (height > res.apex) {
            res.apex = height;
        }
        if (res.speed_at_30m == 0.0f) {
            const HMM_Vec3 so_far = HMM_SubV3(ball.pos, origin);
            if (HMM_LenV3(HMM_V3(so_far.X, 0.0f, so_far.Z)) >= 30.0f) {
                res.speed_at_30m = HMM_LenV3(ball.vel);
            }
        }
        res.rest_time = t;
        if (ball.at_rest) {
            res.rested = true;
            break;
        }
    }

    const HMM_Vec3 travelled = HMM_SubV3(ball.pos, origin);
    res.total_distance = HMM_LenV3(HMM_V3(travelled.X, 0.0f, travelled.Z));
    return res;
}

static int ball_check(int* failures, bool ok, const char* name) {
    printf("  [ %s ] %s\n", ok ? "ok  " : "FAIL", name);
    if (!ok) {
        (*failures)++;
    }
    return ok ? 1 : 0;
}

int physics_ball_selftest(void) {
    const fs_ball_params_t params = physics_ball_default_params();
    const HMM_Vec3 origin = HMM_V3(-30.0f, FS_BALL_RADIUS, 0.0f);
    const HMM_Vec3 target = HMM_V3(0.0f, 0.0f, 0.0f);
    const HMM_Vec3 up = HMM_V3(0.0f, 1.0f, 0.0f);
    const HMM_Vec3 launch_dir = SafeNormV3(Vec3ProjectOnPlane(HMM_SubV3(target, origin), up));
    int failures = 0;
    char detail[160];

    printf("\n=== football physics self test (120 Hz, R=%.2f m, m=%.2f kg, S_m=%.4f) ===\n",
           params.radius, params.mass, params.magnus_coefficient);
    printf("%-16s %5s %5s %8s %8s | %5s %6s %6s %6s | %6s %6s\n",
           "preset", "v0", "elev", "topspin", "sidespin",
           "t1st", "carry", "apex", "drift", "total", "rest");

    ball_run_result_t results[FS_BALL_PRESET_COUNT];
    for (int i = 0; i < FS_BALL_PRESET_COUNT; i++) {
        fs_ball_t ball;
        physics_ball_reset(&ball, origin);
        physics_ball_launch_preset(&ball, &FS_BALL_PRESETS[i], origin, target, 1.0f, 1.0f);
        results[i] = ball_run(ball, &params, origin, launch_dir, 40.0f);
        printf("%-16s %5.1f %5.0f %8.0f %8.0f | %5.2f %6.2f %6.2f %6.2f | %6.2f %6.1f\n",
               FS_BALL_PRESETS[i].name,
               FS_BALL_PRESETS[i].speed,
               RadToDeg(FS_BALL_PRESETS[i].elevation),
               FS_BALL_PRESETS[i].spin_top,
               FS_BALL_PRESETS[i].spin_side,
               results[i].flight_time,
               results[i].carry,
               results[i].apex,
               results[i].lateral,
               results[i].total_distance,
               results[i].rest_time);
    }

    printf("-- state and conservation --\n");
    bool all_finite = true;
    bool all_energy = true;
    bool all_spin = true;
    bool all_above_turf = true;
    bool all_settled = true;
    for (int i = 0; i < FS_BALL_PRESET_COUNT; i++) {
        all_finite = all_finite && results[i].finite;
        all_energy = all_energy && results[i].energy_ok;
        all_spin = all_spin && results[i].spin_monotone;
        all_above_turf = all_above_turf && results[i].never_sunk;
        all_settled = all_settled && results[i].rested;
    }
    ball_check(&failures, all_finite, "no NaN/Inf over 40 s of simulation");
    ball_check(&failures, all_energy, "mechanical energy never increases (airborne)");
    ball_check(&failures, all_spin, "|omega| decays while airborne");
    ball_check(&failures, all_above_turf, "ball never sinks through the turf");
    ball_check(&failures, all_settled, "every kick comes to rest within 40 s");


    printf("-- shot plausibility --\n");
    /* driven shot: AGENTS.md asks for drag tuned so max-power shots decelerate
       realistically over 30-40 m -- carry band plus an explicit speed-decay
       check over the first 30 m of ground */
    snprintf(detail, sizeof(detail), "driven shot: carry %.1f m, total %.1f m, "
                                     "speed after 30 m %.1f m/s (launched at %.0f m/s)",
             results[1].carry, results[1].total_distance, results[1].speed_at_30m,
             FS_BALL_PRESETS[1].speed);
    printf("     %s\n", detail);
    ball_check(&failures, (results[1].carry > 12.0f) && (results[1].carry < 35.0f),
               "driven 30 m/s shot carries 12-35 m before the first bounce");
    ball_check(&failures, (results[1].speed_at_30m > 5.0f) &&
               (results[1].speed_at_30m < (0.70f * FS_BALL_PRESETS[1].speed)),
               "driven shot loses at least 30% of its speed within 30 m");
    /* sanity guard against runaway roll-out (pitch dependent, so deliberately loose) */
    ball_check(&failures, (results[1].total_distance > 20.0f) && (results[1].total_distance < 90.0f),
               "driven shot roll-out stays within plausible bounds");

    /* curl: mirrored sidespin must bend the ball by a few metres */
    const float curl_left = results[4].lateral;
    const float curl_right = results[5].lateral;
    snprintf(detail, sizeof(detail), "curl left %+.2f m, curl right %+.2f m", curl_left, curl_right);
    printf("     %s\n", detail);
    ball_check(&failures, (fabsf(curl_left) > 1.0f) && (fabsf(curl_left) < 6.0f),
               "sidespin curves the ball 1-6 m sideways");
    ball_check(&failures, (curl_left * curl_right) < 0.0f,
               "left/right sidespin curve in opposite directions");
    ball_check(&failures, fabsf(curl_left + curl_right) <
               (0.35f * fmaxf(fabsf(curl_left), fabsf(curl_right))),
               "left/right curl are mirror images");

    /* backspin checks the ball, topspin drives it on: equal speed/elevation pair */
    fs_ball_t backspin_ball;
    fs_ball_t topspin_ball;
    physics_ball_reset(&backspin_ball, origin);
    physics_ball_reset(&topspin_ball, origin);
    physics_ball_launch(&backspin_ball, origin, target, 20.0f, 0.1745f, -60.0f, 0.0f);
    physics_ball_launch(&topspin_ball, origin, target, 20.0f, 0.1745f, 60.0f, 0.0f);
    const ball_run_result_t backspin = ball_run(backspin_ball, &params, origin, launch_dir, 40.0f);
    const ball_run_result_t topspin = ball_run(topspin_ball, &params, origin, launch_dir, 40.0f);
    snprintf(detail, sizeof(detail),
             "backspin: 1st bounce %.2f m/s after %.2f s | topspin: %.2f m/s after %.2f s",
             backspin.speed_after_first_bounce, backspin.flight_time,
             topspin.speed_after_first_bounce, topspin.flight_time);
    printf("     %s\n", detail);
    /* AGENTS 5.A.3: "backspin checks/slows down upon bouncing ... and topspin
       accelerates forward", so backspin must lose MORE speed at the bounce */
    ball_check(&failures, backspin.speed_after_first_bounce < topspin.speed_after_first_bounce,
               "backspin checks at the bounce while topspin drives the ball on");
    /* AGENTS 5.A.2: backspin creates aerodynamic lift, topspin creates dip */
    ball_check(&failures, backspin.flight_time > topspin.flight_time,
               "backspin floats longer in the air than topspin dips");

    /* rolling resistance */
    fs_ball_t roll_ball;
    physics_ball_reset(&roll_ball, origin);
    physics_ball_launch(&roll_ball, origin, target, 5.0f, 0.0f, 0.0f, 0.0f);
    const ball_run_result_t roll = ball_run(roll_ball, &params, origin, launch_dir, 60.0f);
    snprintf(detail, sizeof(detail), "5 m/s roll: %.1f m in %.1f s, rested=%s",
             roll.total_distance, roll.rest_time, roll.rested ? "yes" : "no");
    printf("     %s\n", detail);
    ball_check(&failures, roll.rested, "a 5 m/s ground roll eventually stops");
    ball_check(&failures, (roll.total_distance > 5.0f) && (roll.total_distance < 30.0f),
               "rolling friction gives a 5-30 m roll-out from 5 m/s");

    /* apex sanity: a 30 degree lob must climb higher than a flat drive */
    ball_check(&failures, results[3].apex > results[1].apex,
               "lofted backspin lob climbs higher than the driven shot");

    if (failures == 0) {
        printf("[selftest] ALL CHECKS PASSED\n\n");
    } else {
        printf("[selftest] %d CHECK(S) FAILED\n\n", failures);
    }
    return failures;
}

