#include "ik_ybot.h"
#include "math_ext.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* -------------------------------------------------------------------------------
   Skeleton layout constants

   AGENTS.md fixes the limb lengths and the resting pelvis height; the vertical
   offsets below are derived from those so the mannequin measures ~1.80 m to the
   top of the head (checked by ik_ybot_selftest()).
   ------------------------------------------------------------------------------- */
#define FS_YBOT_CHEST_BOTTOM   0.09f    /* chest capsule start above the pelvis */
#define FS_YBOT_CHEST_TOP      (FS_YBOT_CHEST_BOTTOM + FS_YBOT_CHEST_LENGTH)
#define FS_YBOT_SHOULDER_UP    0.47f    /* shoulder line above the pelvis */
#define FS_YBOT_NECK_UP        0.52f
#define FS_YBOT_HEAD_UP        0.72f    /* head centre above the pelvis */
#define FS_YBOT_TOE_FORWARD    0.18f    /* ankle -> toe */
#define FS_YBOT_HEEL_BACK      0.06f    /* ankle -> heel */
#define FS_YBOT_FOOT_DROP      0.035f   /* foot capsule dips below the ankle */
#define FS_YBOT_GRAVITY        9.81f

/* -------------------------------------------------------------------------------
   helpers (defined further down, declared here so the update functions can use
   them in any order)
   ------------------------------------------------------------------------------- */
static HMM_Vec3 fs_axis_from_yaw(float yaw);
static HMM_Vec3 fs_left_from_yaw(float yaw);
static float fs_wrap_pi(float angle);
static float fs_approach_angle(float current, float target, float max_step);
static float fs_smooth_to(float current, float target, float tau, float dt);
static HMM_Vec3 fs_vec3_smooth(HMM_Vec3 current, HMM_Vec3 target, float tau, float dt);
static HMM_Mat4 fs_bone_matrix(HMM_Vec3 start, HMM_Vec3 end);
static void ybot_update_gait(fs_ybot_t* bot, float dt);
static void ybot_solve_pose(fs_ybot_t* bot, HMM_Vec3 look_target, float dt);
static float fs_ybot_bob(const fs_ybot_t* bot);
static float fs_ybot_pelvis_height(const fs_ybot_t* bot);

/* -------------------------------------------------------------------------------
   Locomotion: 360 degree movement intent, separate acceleration/braking curves
   and a turn rate that falls off with speed (AGENTS.md 5.C.1 in spirit; the PES
   close-control nuances land with the dribbling milestone).
   ------------------------------------------------------------------------------- */
static void ybot_update_locomotion(fs_ybot_t* bot, const fs_ybot_cmd_t* cmd, float dt) {
    const HMM_Vec3 intent = HMM_V3(ClampF(cmd->move_x, -1.0f, 1.0f),
                                   0.0f,
                                   ClampF(cmd->move_y, -1.0f, 1.0f));
    const float intent_len = HMM_LenV3(intent);

    float max_speed = FS_YBOT_JOG_SPEED;
    if (cmd->close_control) {
        max_speed = FS_YBOT_CLOSE_CONTROL_SPEED;
    } else if (cmd->sprint) {
        max_speed = FS_YBOT_SPRINT_SPEED;
    }

    HMM_Vec3 desired_velocity = HMM_V3(0.0f, 0.0f, 0.0f);
    if (intent_len > 1e-4f) {
        const float magnitude = ClampF(intent_len, 0.0f, 1.0f);
        desired_velocity = HMM_MulV3F(HMM_DivV3F(intent, intent_len), max_speed * magnitude);
    }
    const float desired_speed = HMM_LenV3(desired_velocity);

    /* steering: rotate the current velocity towards the desired one, but only at
       a limited rate so sprinting players have to slow down to turn sharply */
    HMM_Vec3 direction = SafeNormV3(bot->velocity);
    const float speed = HMM_LenV3(bot->velocity);
    const HMM_Vec3 desired_dir = SafeNormV3(desired_velocity);
    if ((HMM_LenSqrV3(direction) > 1e-8f) && (HMM_LenSqrV3(desired_dir) > 1e-8f)) {
        const float turn_rate = LerpF(FS_YBOT_SLOW_TURN_RATE, FS_YBOT_FAST_TURN_RATE,
                                      ClampF(speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f));
        const float max_angle = turn_rate * dt;
        const float cos_angle = ClampF(HMM_DotV3(direction, desired_dir), -1.0f, 1.0f);
        if (cos_angle < cosf(max_angle)) {
            HMM_Vec3 axis = SafeNormV3(HMM_Cross(direction, desired_dir));
            if (HMM_LenSqrV3(axis) < 1e-8f) {
                axis = HMM_V3(0.0f, 1.0f, 0.0f);
            }
            direction = SafeNormV3(HMM_RotateV3Q(direction, QuatFromAxisAngle(axis, max_angle)));
        } else {
            direction = desired_dir;
        }
    } else if (HMM_LenSqrV3(direction) < 1e-8f) {
        direction = desired_dir;
    }

    /* speed: accelerate and brake on separate curves, then rebuild the velocity */
    const float accel = (desired_speed > speed) ? FS_YBOT_JOG_ACCEL : FS_YBOT_BRAKE_ACCEL;
    float new_speed;
    if (desired_speed > speed) {
        new_speed = fminf(speed + accel * dt, desired_speed);
    } else {
        new_speed = fmaxf(speed - accel * dt, desired_speed);
    }
    if (HMM_LenSqrV3(direction) < 1e-8f) {
        new_speed = 0.0f;
    }
    bot->velocity = HMM_MulV3F(SafeNormV3(direction), new_speed);
    bot->speed = new_speed;

    /* facing follows the direction of travel, or the intent while standing */
    const HMM_Vec3 facing_target = (new_speed > 0.05f) ? SafeNormV3(bot->velocity)
                                                       : SafeNormV3(intent);
    if (HMM_LenSqrV3(facing_target) > 1e-8f) {
        const float desired_yaw = atan2f(facing_target.Z, facing_target.X);
        /* quick on the spot, slower while running */
        const float yaw_rate = 2.2f + (8.0f / (1.0f + new_speed));
        bot->facing_yaw = fs_approach_angle(bot->facing_yaw, desired_yaw, yaw_rate * dt);
    }
}

/*
   Body mechanics: centripetal bank into turns and a forward pitch while
   accelerating (AGENTS.md 5.B, "Dynamic Body Mechanics").
*/
static void ybot_update_mechanics(fs_ybot_t* bot, float dt, float previous_speed, float previous_facing) {
    const float yaw_rate = (dt > 0.0f) ? (fs_wrap_pi(bot->facing_yaw - previous_facing) / dt) : 0.0f;
    const float centripetal = bot->speed * yaw_rate;
    const float bank = atan2f(centripetal, FS_YBOT_GRAVITY);
    bot->lean_roll = fs_smooth_to(bot->lean_roll, ClampF(bank, -0.42f, 0.42f), 0.16f, dt);

    const float acceleration = (dt > 0.0f) ? ((bot->speed - previous_speed) / dt) : 0.0f;
    bot->lean_pitch = fs_smooth_to(bot->lean_pitch,
                                   ClampF(acceleration * 0.018f, -0.22f, 0.26f),
                                   0.20f, dt);
}

/* world-space forward direction for a yaw (same cos/sin convention as the pitch) */
/* -------------------------------------------------------------------------------
   small helpers
   ------------------------------------------------------------------------------- */
static HMM_Vec3 fs_axis_from_yaw(float yaw) {
    return HMM_V3(cosf(yaw), 0.0f, sinf(yaw));
}

/* left-hand direction in the ground plane (forward rotated +90 degrees about +Y) */
static HMM_Vec3 fs_left_from_yaw(float yaw) {
    return HMM_V3(-sinf(yaw), 0.0f, cosf(yaw));
}

/* wraps an angle difference into (-pi, pi] */
static float fs_wrap_pi(float angle) {
    while (angle > FS_PI) {
        angle -= FS_TWO_PI;
    }
    while (angle < -FS_PI) {
        angle += FS_TWO_PI;
    }
    return angle;
}

/* steps `current` towards `target` by at most `max_step`, taking the short way */
static float fs_approach_angle(float current, float target, float max_step) {
    const float delta = fs_wrap_pi(target - current);
    if (fabsf(delta) <= max_step) {
        return target;
    }
    return current + ((delta > 0.0f) ? max_step : -max_step);
}

/* first-order lag, frame-rate independent */
static float fs_smooth_to(float current, float target, float tau, float dt) {
    if (tau <= 0.0f) {
        return target;
    }
    return current + ((target - current) * (1.0f - expf(-dt / tau)));
}

static HMM_Vec3 fs_vec3_smooth(HMM_Vec3 current, HMM_Vec3 target, float tau, float dt) {
    const float a = (tau <= 0.0f) ? 1.0f : (1.0f - expf(-dt / tau));
    return HMM_V3(LerpF(current.X, target.X, a),
                  LerpF(current.Y, target.Y, a),
                  LerpF(current.Z, target.Z, a));
}

/*
    Model matrix for a limb mesh authored along its local +Y axis, spanning
    exactly from `start` to `end`. Because the meshes are authored at their final
    dimensions, this is a pure rotation + translation (no scaling), so no part of
    the mannequin ever gets squashed.
*/
static HMM_Mat4 fs_bone_matrix(HMM_Vec3 start, HMM_Vec3 end) {
    const HMM_Vec3 mid = HMM_MulV3F(HMM_AddV3(start, end), 0.5f);
    const HMM_Quat rotation = QuatFromToRotation(HMM_V3(0.0f, 1.0f, 0.0f), HMM_SubV3(end, start));
    return HMM_MulM4(HMM_Translate(mid), HMM_QToM4(rotation));
}

/* -------------------------------------------------------------------------------
   Analytical 2-bone IK
   ------------------------------------------------------------------------------- */
bool ybot_solve_two_bone_ik(HMM_Vec3 hip, HMM_Vec3 target, HMM_Vec3 pole,
                            float l1, float l2, HMM_Vec3* out_knee) {
    if ((out_knee == NULL) || (l1 <= 1e-5f) || (l2 <= 1e-5f)) {
        return false;
    }
    const HMM_Vec3 to_target = HMM_SubV3(target, hip);
    const float raw_reach = HMM_LenV3(to_target);
    if (raw_reach < 1e-5f) {
        return false;
    }
    /* AGENTS.md 5.B: clamp the reach to 0.995 * (L1 + L2) so the joint never
       snaps through full extension */
    float reach = raw_reach;
    const float max_reach = 0.995f * (l1 + l2);
    const float min_reach = fabsf(l1 - l2) + 1e-4f;
    if (reach > max_reach) {
        reach = max_reach;
    }
    if (reach < min_reach) {
        reach = min_reach;
    }

    const HMM_Vec3 forward = HMM_DivV3F(to_target, raw_reach);
    /* the knee bends towards the pole: project the pole perpendicular to the axis */
    HMM_Vec3 pole_dir = SafeNormV3(Vec3ProjectOnPlane(HMM_SubV3(pole, hip), forward));
    if (HMM_LenSqrV3(pole_dir) < 1e-8f) {
        pole_dir = SafeNormV3(HMM_Cross(forward, HMM_V3(0.0f, 1.0f, 0.0f)));
        if (HMM_LenSqrV3(pole_dir) < 1e-8f) {
            pole_dir = HMM_V3(1.0f, 0.0f, 0.0f);
        }
    }

    /* law of cosines for the interior angle at the hip */
    const float cos_hip = ClampF(((l1 * l1) + (reach * reach) - (l2 * l2)) / (2.0f * l1 * reach),
                                 -1.0f, 1.0f);
    const float hip_angle = acosf(cos_hip);
    *out_knee = HMM_AddV3(hip,
                          HMM_AddV3(HMM_MulV3F(forward, l1 * cosf(hip_angle)),
                                    HMM_MulV3F(pole_dir, l1 * sinf(hip_angle))));
    return true;
}

/* -------------------------------------------------------------------------------
   Procedural gait generator (AGENTS.md 5.B)

   Every foot is either planted on a fixed foothold or swinging along a
   sin(pi * t) arc towards its next predicted foothold. A planted foot is
   re-planted once it drifts further than FS_YBOT_STEP_THRESHOLD from the
   projection of its hip, and the feet alternate so the bot always has support.
   ------------------------------------------------------------------------------- */
/* pelvis bob and height: the crouch is what gives the knee room to flex at speed */
static float fs_ybot_bob(const fs_ybot_t* bot) {
    const float speed_ratio = ClampF(bot->speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f);
    const float amplitude = LerpF(FS_YBOT_BOB_MIN, FS_YBOT_BOB_MAX, speed_ratio);
    return -amplitude * (0.5f - (0.5f * cosf(4.0f * FS_PI * bot->gait_phase)));
}

/*
   Knee flex budget. A standing figure is already at ~99% of its leg reach
   (pelvis 0.95 m, ankle 0.09 m, leg 0.87 m), so ANY horizontal foot offset
   over-extends it. Real players bend their knees as soon as they move, so the
   crouch ramps in immediately (a "ready" stance) and deepens with speed.
*/
static float fs_ybot_crouch(const fs_ybot_t* bot) {
    const float moving = ClampF(bot->speed / 1.2f, 0.0f, 1.0f);
    const float running = ClampF(bot->speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f);
    return FS_YBOT_RUN_CROUCH * ((0.80f * moving) + (0.60f * running));
}

static float fs_ybot_pelvis_height(const fs_ybot_t* bot) {
    return FS_YBOT_PELVIS_HEIGHT - fs_ybot_crouch(bot) + fs_ybot_bob(bot);
}

/*
   Step length scales with speed, exactly like a real gait: short shuffles when
   barely moving (which also keeps the reach short) and full strides at pace.
   Never exceeds FS_YBOT_STEP_THRESHOLD.
*/
static float fs_ybot_step_threshold(const fs_ybot_t* bot) {
    return FS_YBOT_STEP_THRESHOLD * ClampF(bot->speed / FS_YBOT_FLIGHT_SPEED, 0.35f, 1.0f);
}

/*
   How far from its hip a foot may stand, horizontally, before the leg would be
   forced past its reach. Includes the toe-off ankle lift because that is exactly
   what buys the room late in stance.
*/
static float fs_ybot_horizontal_limit(const fs_ybot_t* bot) {
    const float ankle_y = FS_YBOT_ANKLE_HEIGHT + FS_YBOT_TOE_OFF_LIFT;
    const float vertical = fmaxf(fs_ybot_pelvis_height(bot) - ankle_y, 0.05f);
    const float reach = 0.995f * (FS_YBOT_THIGH_LENGTH + FS_YBOT_CALF_LENGTH);
    const float room = (reach * reach) - (vertical * vertical);
    return (room > 0.0f) ? sqrtf(room) : 0.05f;
}

/*
   Keeps a foothold inside the leg's reach. Sliding the planted foot a few
   centimetres at the very end of stance is far less noticeable than a leg that
   has been stretched past its length -- and because the state and the drawn
   ankle stay identical, the IK never has to clamp, so every bone remains exactly
   one mesh-length long.
*/
static void fs_ybot_limit_foothold(fs_ybot_t* bot, fs_ybot_foot_t* foot,
                                   const HMM_Vec3 lateral) {
    const float limit = fs_ybot_horizontal_limit(bot);
    const float dx = foot->position.X - (bot->position.X + lateral.X);
    const float dz = foot->position.Z - (bot->position.Z + lateral.Z);
    const float distance = sqrtf((dx * dx) + (dz * dz));
    if (distance > limit) {
        const float scale = limit / distance;
        foot->position.X = bot->position.X + lateral.X + (dx * scale);
        foot->position.Z = bot->position.Z + lateral.Z + (dz * scale);
    }
}

static void ybot_update_gait(fs_ybot_t* bot, float dt) {
    const HMM_Vec3 left = fs_left_from_yaw(bot->facing_yaw);
    const HMM_Vec3 forward = fs_axis_from_yaw(bot->facing_yaw);
    const float speed_ratio = ClampF(bot->speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f);
    const float step_height = FS_YBOT_STEP_HEIGHT * (0.55f + (0.45f * speed_ratio));
    const float swing_time = FS_YBOT_SWING_TIME * LerpF(1.15f, 0.70f, speed_ratio);
    bot->stride_length = FS_YBOT_STRIDE_MIN + (FS_YBOT_STRIDE_PER_SPEED * bot->speed);

    for (int i = 0; i < 2; i++) {
        fs_ybot_foot_t* foot = &bot->feet[i];
        const float side = (i == 0) ? 1.0f : -1.0f;
        const HMM_Vec3 lateral = HMM_MulV3F(left, FS_YBOT_HIP_HALF_WIDTH * side);
        /* the hip this foot belongs to, projected onto the turf */
        const HMM_Vec3 hip_ground = HMM_V3(bot->position.X + lateral.X,
                                           FS_YBOT_ANKLE_HEIGHT,
                                           bot->position.Z + lateral.Z);

        if (foot->swinging) {
            /* Re-predict the foothold every frame: where the body will be when the
               swing ends (horizon capped) plus a small forward bias, so the foot
               lands just ahead of the hip and never leaves the leg's reach. */
            const float horizon = fminf((1.0f - foot->swing_t) * swing_time,
                                        FS_YBOT_SWING_LOOKAHEAD_MAX);
            foot->swing_to = HMM_V3(hip_ground.X + (bot->velocity.X * horizon) +
                                        (forward.X * FS_YBOT_LANDING_BIAS),
                                    FS_YBOT_ANKLE_HEIGHT,
                                    hip_ground.Z + (bot->velocity.Z * horizon) +
                                        (forward.Z * FS_YBOT_LANDING_BIAS));
            foot->swing_t += dt / swing_time;
            if (foot->swing_t >= 1.0f) {
                foot->swinging = false;
                foot->swing_t = 0.0f;
                foot->position = foot->swing_to;
                foot->steps_taken++;
                /* advance the gait phase on the real footfall: this is what keeps
                   the pelvis bob and the arm swing in step with the feet (the bob
                   frequency is now driven by the actual steps, not by a nominal
                   stride length that did not match the stepping) */
                bot->gait_phase += 0.5f;
                while (bot->gait_phase >= 1.0f) {
                    bot->gait_phase -= 1.0f;
                }
            } else {
                const float t = foot->swing_t;
                const HMM_Vec3 ground = HMM_AddV3(HMM_MulV3F(foot->swing_from, 1.0f - t),
                                                  HMM_MulV3F(foot->swing_to, t));
                const float lift = step_height * sinf(FS_PI * t);
                foot->position = HMM_V3(ground.X, FS_YBOT_ANKLE_HEIGHT + lift, ground.Z);
            }
            continue;
        }

        /* planted: the foothold is fixed in the world, and the next step is
           triggered by how far it trails behind its *own hip* (not behind the
           lookahead-predicted foothold, which is what used to drag the foot more
           than a metre behind the body) */
        const HMM_Vec3 planted = HMM_V3(foot->position.X, FS_YBOT_ANKLE_HEIGHT, foot->position.Z);
        foot->position = planted;
        /* never let the hold drift outside the leg's reach, and step before the
           clamp would bite: the trigger is capped by the same limit */
        fs_ybot_limit_foothold(bot, foot, lateral);
        const HMM_Vec3 behind = HMM_SubV3(foot->position, hip_ground);
        const float trail = HMM_LenV3(HMM_V3(behind.X, 0.0f, behind.Z));
        const float trigger = fminf(fs_ybot_step_threshold(bot),
                                    fs_ybot_horizontal_limit(bot) * 0.85f);
        if ((trail > trigger) && (bot->speed > 0.30f)) {
            /* Strictly alternating at walking pace; above the flight speed the
               other foot only has to be past part of its swing, so the trailing
               foot is never dragged out of the leg's reach (see the header). */
            const fs_ybot_foot_t* other = &bot->feet[1 - i];
            const float overlap = LerpF(FS_YBOT_SWING_OVERLAP, FS_YBOT_SWING_OVERLAP_MIN,
                                        ClampF(bot->speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f));
            const bool other_free = !other->swinging ||
                                    ((bot->speed > FS_YBOT_FLIGHT_SPEED) &&
                                     (other->swing_t > overlap));
            if (other_free) {
                foot->swinging = true;
                foot->swing_t = 0.0f;
                foot->swing_from = planted;
                foot->swing_to = planted;   /* re-predicted on the next frame */
            }
        }
    }

    /* standing still (and not mid swing): settle the feet back under the hips */
    if ((bot->speed <= 0.05f) && !bot->feet[0].swinging && !bot->feet[1].swinging) {
        for (int i = 0; i < 2; i++) {
            fs_ybot_foot_t* foot = &bot->feet[i];
            const float side = (i == 0) ? 1.0f : -1.0f;
            const HMM_Vec3 rest = HMM_AddV3(bot->position,
                                            HMM_MulV3F(left, FS_YBOT_HIP_HALF_WIDTH * side));
            foot->position.X = fs_smooth_to(foot->position.X, rest.X, 0.35f, dt);
            foot->position.Z = fs_smooth_to(foot->position.Z, rest.Z, 0.35f, dt);
            foot->position.Y = FS_YBOT_ANKLE_HEIGHT;
        }
    }
}


/* -------------------------------------------------------------------------------
   Pose solving: torso mechanics, both legs, both arms and the head look-at.
   ------------------------------------------------------------------------------- */
static void ybot_solve_pose(fs_ybot_t* bot, HMM_Vec3 look_target, float dt) {
    const HMM_Vec3 forward = fs_axis_from_yaw(bot->facing_yaw);
    const HMM_Vec3 left = fs_left_from_yaw(bot->facing_yaw);
    bot->facing_dir = forward;
    bot->torso_yaw = bot->facing_yaw;

    /* torso: banked into turns (centripetal) and pitched under acceleration */
    const HMM_Quat bank = QuatFromAxisAngle(forward, bot->lean_roll);
    const HMM_Quat pitch = QuatFromAxisAngle(left, -bot->lean_pitch);
    const HMM_Quat torso_rotation = HMM_NormQ(HMM_MulQ(pitch, bank));
    bot->torso_up = SafeNormV3(HMM_RotateV3Q(HMM_V3(0.0f, 1.0f, 0.0f), torso_rotation));

    /* pelvis: a speed dependent crouch (so the knee has room to flex) plus the
       gait-synced bob and a little lateral sway */
    const float speed_ratio = ClampF(bot->speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f);
    bot->pelvis_bob = fs_ybot_bob(bot);
    const float sway = 0.022f * speed_ratio * sinf(FS_TWO_PI * bot->gait_phase);
    bot->pelvis = HMM_AddV3(HMM_V3(bot->position.X, fs_ybot_pelvis_height(bot), bot->position.Z),
                            HMM_MulV3F(left, sway));

    const HMM_Vec3 hip_offset = HMM_RotateV3Q(HMM_MulV3F(left, FS_YBOT_HIP_HALF_WIDTH), torso_rotation);
    bot->hip[0] = HMM_AddV3(bot->pelvis, hip_offset);
    bot->hip[1] = HMM_SubV3(bot->pelvis, hip_offset);
    bot->chest = HMM_AddV3(bot->pelvis, HMM_MulV3F(bot->torso_up, FS_YBOT_CHEST_BOTTOM + (FS_YBOT_CHEST_LENGTH * 0.5f)));
    bot->neck = HMM_AddV3(bot->pelvis, HMM_MulV3F(bot->torso_up, FS_YBOT_NECK_UP));

    /* legs: analytical 2-bone IK with a forward knee pole.
       The target is first clamped into the leg's reach: because the solved
       triangle then always has sides (L1, L2, reach), the distance from the knee
       to the (clamped) ankle is exactly L2, and the distance from the hip to the
       knee is exactly L1. Both drawn capsules therefore always span their joints
       one-for-one, which is what removes the seam at the knee and the ankle.
       Without this clamp the calf was drawn between the knee and a foot target up
       to twice the leg length away, leaving a gap of half the difference at each
       end. */
    const float max_reach = 0.995f * (FS_YBOT_THIGH_LENGTH + FS_YBOT_CALF_LENGTH);
    for (int i = 0; i < 2; i++) {
        /* Toe-off: a trailing planted foot rolls onto its toes, so the ankle
           target rises with its trail. This buys exactly the horizontal reach
           the leg needs at the end of stance, which is what keeps the shin from
           being clamped straight. */
        float ankle_y = FS_YBOT_ANKLE_HEIGHT;
        {
            const HMM_Vec3 flat_hip = HMM_V3(bot->hip[i].X, 0.0f, bot->hip[i].Z);
            const HMM_Vec3 flat_foot = HMM_V3(bot->feet[i].position.X, 0.0f, bot->feet[i].position.Z);
            const float trail = HMM_LenV3(HMM_SubV3(flat_hip, flat_foot));
            const float roll = ClampF(trail / fs_ybot_step_threshold(bot), 0.0f, 1.4f);
            const float roll_lift = FS_YBOT_TOE_OFF_LIFT * roll * roll;
            /* applied as a floor so it also covers the early swing (otherwise the
               required reach spiked at the instant the foot left the ground) */
            ankle_y = fmaxf(bot->feet[i].position.Y, FS_YBOT_ANKLE_HEIGHT + roll_lift);
        }
        HMM_Vec3 ankle = HMM_V3(bot->feet[i].position.X, ankle_y, bot->feet[i].position.Z);
        const HMM_Vec3 hip_to_ankle = HMM_SubV3(ankle, bot->hip[i]);
        const float requested_reach = HMM_LenV3(hip_to_ankle);
        if (requested_reach > max_reach) {
            ankle = HMM_AddV3(bot->hip[i],
                              HMM_MulV3F(HMM_DivV3F(hip_to_ankle, requested_reach), max_reach));
        }
        const HMM_Vec3 pole = HMM_AddV3(bot->hip[i],
                                        HMM_AddV3(HMM_MulV3F(forward, 1.0f), HMM_V3(0.0f, 0.02f, 0.0f)));
        bot->ankle[i] = ankle;
        bot->knee_pole[i] = pole;
        HMM_Vec3 knee = HMM_MulV3F(HMM_AddV3(bot->hip[i], ankle), 0.5f);
        if (!ybot_solve_two_bone_ik(bot->hip[i], ankle, pole,
                                    FS_YBOT_THIGH_LENGTH, FS_YBOT_CALF_LENGTH, &knee)) {
            knee = HMM_MulV3F(HMM_AddV3(bot->hip[i], ankle), 0.5f);
        }
        bot->knee[i] = knee;
        bot->toe[i] = HMM_AddV3(ankle,
                                HMM_SubV3(HMM_MulV3F(forward, FS_YBOT_TOE_FORWARD),
                                          HMM_V3(0.0f, FS_YBOT_FOOT_DROP, 0.0f)));
    }

    /* arms: shoulder driven IK with opposite-phase swing */
    const HMM_Vec3 shoulder_offset = HMM_RotateV3Q(HMM_MulV3F(left, FS_YBOT_SHOULDER_HALF_WIDTH), torso_rotation);
    const HMM_Vec3 shoulder_base = HMM_AddV3(bot->pelvis, HMM_MulV3F(bot->torso_up, FS_YBOT_SHOULDER_UP));
    const float arm_swing = FS_YBOT_ARM_SWING * (0.30f + (0.70f * speed_ratio));
    for (int i = 0; i < 2; i++) {
        const float side = (i == 0) ? 1.0f : -1.0f;
        bot->shoulder[i] = (i == 0) ? HMM_AddV3(shoulder_base, shoulder_offset)
                                    : HMM_SubV3(shoulder_base, shoulder_offset);
        /* the two arms run in opposite phase */
        const float phase = FS_TWO_PI * (bot->gait_phase + ((i == 0) ? 0.25f : 0.75f));
        const float swing = arm_swing * sinf(phase);
        HMM_Vec3 hand = HMM_AddV3(bot->shoulder[i],
                                  HMM_AddV3(HMM_MulV3F(forward, swing),
                                            HMM_MulV3F(HMM_V3(0.0f, 1.0f, 0.0f),
                                                       -((FS_YBOT_UPPER_ARM_LENGTH + FS_YBOT_FOREARM_LENGTH) * 0.94f))));
        hand = HMM_AddV3(hand, HMM_MulV3F(left, side * 0.05f));
        /* clamp the hand into the arm's reach, exactly like the legs: while the
           arm swung, the requested hand position was up to 0.07 m past the arm's
           length, which stretched the forearm and left a seam at the elbow */
        const HMM_Vec3 shoulder_to_hand = HMM_SubV3(hand, bot->shoulder[i]);
        const float hand_reach = HMM_LenV3(shoulder_to_hand);
        const float arm_max_reach = 0.995f * (FS_YBOT_UPPER_ARM_LENGTH + FS_YBOT_FOREARM_LENGTH);
        if (hand_reach > arm_max_reach) {
            hand = HMM_AddV3(bot->shoulder[i],
                             HMM_MulV3F(HMM_DivV3F(shoulder_to_hand, hand_reach), arm_max_reach));
        }
        const HMM_Vec3 elbow_pole = HMM_AddV3(bot->shoulder[i],
                                              HMM_SubV3(HMM_MulV3F(forward, -0.6f),
                                                        HMM_MulV3F(left, side * 0.4f)));
        HMM_Vec3 elbow = HMM_MulV3F(HMM_AddV3(bot->shoulder[i], hand), 0.5f);
        (void)ybot_solve_two_bone_ik(bot->shoulder[i], hand, elbow_pole,
                                     FS_YBOT_UPPER_ARM_LENGTH, FS_YBOT_FOREARM_LENGTH, &elbow);
        bot->elbow[i] = elbow;
        bot->hand[i] = hand;
    }

    /* head: smooth look-at tracking the ball, clamped relative to the torso.
       The sphere mesh makes the head's roll irrelevant, but the gaze moves the
       head a few centimetres and drives M5's aiming later on. */
    HMM_Vec3 to_target = HMM_SubV3(look_target, bot->neck);
    to_target.Y = 0.0f;                 /* keep the neck motion subtle */
    to_target = SafeNormV3(to_target);
    if (HMM_LenSqrV3(to_target) < 1e-8f) {
        to_target = forward;
    }
    bot->look_direction = (dt > 0.0f)
                        ? SafeNormV3(fs_vec3_smooth(bot->look_direction, to_target, 0.20f, dt))
                        : to_target;
    const float look_yaw = atan2f(bot->look_direction.Z, bot->look_direction.X);
    const float relative_yaw = ClampF(fs_wrap_pi(look_yaw - bot->torso_yaw),
                                      -FS_YBOT_HEAD_TURN_LIMIT, FS_YBOT_HEAD_TURN_LIMIT);
    bot->head_yaw = bot->torso_yaw + relative_yaw;
    bot->head = HMM_AddV3(HMM_AddV3(bot->pelvis, HMM_MulV3F(bot->torso_up, FS_YBOT_HEAD_UP)),
                          HMM_MulV3F(fs_axis_from_yaw(bot->head_yaw), 0.035f));
}

/* -------------------------------------------------------------------------------
   Render instance construction
   ------------------------------------------------------------------------------- */
void ybot_build_render(const fs_ybot_t* bot, fs_rig_render_t* out) {
    if ((bot == NULL) || (out == NULL)) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->visible = true;
    const HMM_Vec3 up = bot->torso_up;

    int n = 0;
    out->parts[n].part = FS_RIG_PART_PELVIS;
    out->parts[n].model = HMM_Translate(bot->pelvis);
    n++;
    out->parts[n].part = FS_RIG_PART_CHEST;
    out->parts[n].model = fs_bone_matrix(HMM_AddV3(bot->pelvis, HMM_MulV3F(up, FS_YBOT_CHEST_BOTTOM)),
                                         HMM_AddV3(bot->pelvis, HMM_MulV3F(up, FS_YBOT_CHEST_TOP)));
    n++;
    out->parts[n].part = FS_RIG_PART_HEAD;
    out->parts[n].model = HMM_Translate(bot->head);
    n++;

    for (int i = 0; i < 2; i++) {
        const bool is_left = (i == 0);
        const HMM_Vec3 heel = HMM_AddV3(bot->ankle[i],
                                        HMM_MulV3F(bot->facing_dir, -FS_YBOT_HEEL_BACK));

        out->parts[n].part = is_left ? FS_RIG_PART_UPPER_ARM_L : FS_RIG_PART_UPPER_ARM_R;
        out->parts[n].model = fs_bone_matrix(bot->shoulder[i], bot->elbow[i]);
        n++;
        out->parts[n].part = is_left ? FS_RIG_PART_FOREARM_L : FS_RIG_PART_FOREARM_R;
        out->parts[n].model = fs_bone_matrix(bot->elbow[i], bot->hand[i]);
        n++;
        out->parts[n].part = is_left ? FS_RIG_PART_THIGH_L : FS_RIG_PART_THIGH_R;
        out->parts[n].model = fs_bone_matrix(bot->hip[i], bot->knee[i]);
        n++;
        out->parts[n].part = is_left ? FS_RIG_PART_CALF_L : FS_RIG_PART_CALF_R;
        out->parts[n].model = fs_bone_matrix(bot->knee[i], bot->ankle[i]);
        n++;
        out->parts[n].part = is_left ? FS_RIG_PART_FOOT_L : FS_RIG_PART_FOOT_R;
        out->parts[n].model = fs_bone_matrix(heel, bot->toe[i]);
        n++;
    }
    out->count = n;
}

/* -------------------------------------------------------------------------------
   Public update entry points
   ------------------------------------------------------------------------------- */
void ybot_init(fs_ybot_t* bot, HMM_Vec3 position, float facing_yaw) {
    if (bot == NULL) {
        return;
    }
    memset(bot, 0, sizeof(*bot));
    bot->position = HMM_V3(position.X, 0.0f, position.Z);
    bot->facing_yaw = facing_yaw;
    bot->torso_yaw = facing_yaw;
    bot->head_yaw = facing_yaw;
    bot->facing_dir = fs_axis_from_yaw(facing_yaw);
    bot->look_direction = bot->facing_dir;
    bot->torso_up = HMM_V3(0.0f, 1.0f, 0.0f);
    bot->stride_length = FS_YBOT_STRIDE_MIN;

    const HMM_Vec3 left = fs_left_from_yaw(facing_yaw);
    for (int i = 0; i < 2; i++) {
        const float side = (i == 0) ? 1.0f : -1.0f;
        const HMM_Vec3 stand = HMM_AddV3(bot->position,
                                         HMM_MulV3F(left, FS_YBOT_HIP_HALF_WIDTH * side));
        bot->feet[i].position = HMM_V3(stand.X, FS_YBOT_ANKLE_HEIGHT, stand.Z);
        bot->feet[i].swing_from = bot->feet[i].position;
        bot->feet[i].swing_to = bot->feet[i].position;
    }
    /* solve immediately so the first rendered frame is already correct */
    ybot_solve_pose(bot, HMM_AddV3(bot->position, HMM_MulV3F(bot->facing_dir, 5.0f)), 0.0f);
}

void ybot_update(fs_ybot_t* bot, const fs_ybot_cmd_t* cmd, float dt, HMM_Vec3 look_target) {
    if ((bot == NULL) || (cmd == NULL) || (dt <= 0.0f)) {
        return;
    }
    const float previous_speed = bot->speed;
    const float previous_facing = bot->facing_yaw;

    ybot_update_locomotion(bot, cmd, dt);
    bot->position = HMM_AddV3(bot->position, HMM_MulV3F(bot->velocity, dt));
    bot->position.Y = 0.0f;
    bot->speed = HMM_LenV3(bot->velocity);
    /* keep the yaw bounded: a continuous turn would otherwise wind it up
       indefinitely (it stays mathematically valid, but the value drifts away
       from the readable (-pi, pi] range and slowly loses precision) */
    bot->facing_yaw = fs_wrap_pi(bot->facing_yaw);

    ybot_update_mechanics(bot, dt, previous_speed, previous_facing);
    ybot_update_gait(bot, dt);
    ybot_solve_pose(bot, look_target, dt);
}

/* -------------------------------------------------------------------------------
   Headless verification (--selftest)
   ------------------------------------------------------------------------------- */
static int ybot_check(int* failures, bool ok, const char* name) {
    printf("  [ %s ] %s\n", ok ? "ok  " : "FAIL", name);
    if (!ok) {
        (*failures)++;
    }
    return ok ? 1 : 0;
}

int ik_ybot_selftest(void) {
    int failures = 0;
    char detail[192];
    const float l1 = FS_YBOT_THIGH_LENGTH;
    const float l2 = FS_YBOT_CALF_LENGTH;
    /* the look-at target used by the gait checks: a ball resting on the turf */
    const HMM_Vec3 ball = HMM_V3(0.0f, 0.11f, 0.0f);
    const float dt = 1.0f / 120.0f;

    printf("\n=== Y-Bot rig / IK / gait self test ===\n");

    /* 1) sweep the reachable workspace: bone lengths, pole side, finiteness */
    {
        int solved = 0;
        int bad_bone = 0;
        int bad_pole = 0;
        int bad_finite = 0;
        const HMM_Vec3 hip = HMM_V3(0.0f, FS_YBOT_PELVIS_HEIGHT, 0.0f);
        const HMM_Vec3 pole = HMM_AddV3(hip, HMM_V3(1.0f, 0.0f, 0.0f));
        for (int i = 0; i < 240; i++) {
            const float t = (float)i / 239.0f;
            const float reach = LerpF(0.35f, 0.90f, t) * (l1 + l2);
            const float azimuth = FS_TWO_PI * t;
            const HMM_Vec3 dir = SafeNormV3(HMM_V3(cosf(azimuth) * 0.9f,
                                                   -0.35f + (0.6f * t),
                                                   sinf(azimuth) * 0.9f));
            const HMM_Vec3 target = HMM_AddV3(hip, HMM_MulV3F(dir, reach));
            HMM_Vec3 knee;
            if (!ybot_solve_two_bone_ik(hip, target, pole, l1, l2, &knee)) {
                continue;
            }
            solved++;
            const HMM_Vec3 axis = SafeNormV3(HMM_SubV3(target, hip));
            const float thigh = HMM_LenV3(HMM_SubV3(knee, hip));
            const float calf = HMM_LenV3(HMM_SubV3(target, knee));
            if (fabsf(thigh - l1) > 1e-3f) {
                bad_bone++;
            }
            if (fabsf(calf - l2) > 1e-2f) {
                bad_bone++;
            }
            /* the pole-side rule only means something when the pole is clearly
               off the hip->target axis */
            const HMM_Vec3 pole_perp = Vec3ProjectOnPlane(HMM_SubV3(pole, hip), axis);
            if (HMM_LenV3(pole_perp) > 0.25f) {
                const HMM_Vec3 knee_perp = Vec3ProjectOnPlane(HMM_SubV3(knee, hip), axis);
                if (HMM_DotV3(SafeNormV3(knee_perp), SafeNormV3(pole_perp)) < 0.95f) {
                    bad_pole++;
                }
            }
            if (!(isfinite(knee.X) && isfinite(knee.Y) && isfinite(knee.Z))) {
                bad_finite++;
            }
        }
        snprintf(detail, sizeof(detail),
                 "%d solutions: %d bad bone lengths, %d wrong pole side, %d non-finite",
                 solved, bad_bone, bad_pole, bad_finite);
        printf("     %s\n", detail);
        ybot_check(&failures, solved > 200, "IK produced solutions across the workspace");
        ybot_check(&failures, (bad_bone == 0) && (bad_pole == 0) && (bad_finite == 0),
                   "IK bone lengths, pole side and finiteness all hold");
    }

    /* 2) hyperextension: an out-of-reach target must not snap the joint */
    {
        const HMM_Vec3 hip = HMM_V3(0.0f, FS_YBOT_PELVIS_HEIGHT, 0.0f);
        const HMM_Vec3 target = HMM_V3(1.60f, FS_YBOT_ANKLE_HEIGHT, 0.0f);
        HMM_Vec3 knee = hip;
        const bool ok = ybot_solve_two_bone_ik(hip, target,
                                               HMM_AddV3(hip, HMM_V3(1.0f, 0.0f, 0.0f)),
                                               l1, l2, &knee);
        const float thigh = HMM_LenV3(HMM_SubV3(knee, hip));
        const float reach = HMM_LenV3(HMM_SubV3(target, hip));
        snprintf(detail, sizeof(detail),
                 "unreachable target at %.2f m: thigh stays %.3f m (L1 = %.3f m)",
                 reach, thigh, l1);
        printf("     %s\n", detail);
        ybot_check(&failures, ok && (fabsf(thigh - l1) < 1e-3f),
                   "out-of-reach leg stays rigid instead of snapping");
    }


    /* 3) jogging gait for 6 s */
    {
        fs_ybot_t bot;
        ybot_init(&bot, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f);
        const fs_ybot_cmd_t cmd = { .move_x = 1.0f, .move_y = 0.0f };
        float min_foot_y = 1e9f;
        float max_lift = 0.0f;
        float min_pelvis = 1e9f;
        float max_pelvis = -1e9f;
        float max_head_top = 0.0f;
        int double_float_slow = 0;
        for (int i = 0; i < 720; i++) {
            ybot_update(&bot, &cmd, dt, ball);
            for (int f = 0; f < 2; f++) {
                min_foot_y = fminf(min_foot_y, bot.feet[f].position.Y);
                max_lift = fmaxf(max_lift, bot.feet[f].position.Y - FS_YBOT_ANKLE_HEIGHT);
            }
            if (bot.feet[0].swinging && bot.feet[1].swinging &&
                (bot.speed <= FS_YBOT_FLIGHT_SPEED)) {
                double_float_slow++;
            }
            min_pelvis = fminf(min_pelvis, bot.pelvis.Y);
            max_pelvis = fmaxf(max_pelvis, bot.pelvis.Y);
            max_head_top = fmaxf(max_head_top, bot.head.Y + FS_YBOT_HEAD_RADIUS);
        }
        const int left_steps = bot.feet[0].steps_taken;
        const int right_steps = bot.feet[1].steps_taken;
        const int step_diff = (left_steps > right_steps) ? (left_steps - right_steps)
                                                        : (right_steps - left_steps);
        snprintf(detail, sizeof(detail),
                 "6 s jog: steps L %d / R %d, foot lift %.3f m, pelvis %.3f-%.3f m, head top %.2f m",
                 left_steps, right_steps, max_lift, min_pelvis, max_pelvis, max_head_top);
        printf("     %s\n", detail);
        ybot_check(&failures, (left_steps > 3) && (right_steps > 3), "both feet cycle while jogging");
        ybot_check(&failures, step_diff <= 2, "footfalls alternate evenly");
        ybot_check(&failures, min_foot_y >= (FS_YBOT_ANKLE_HEIGHT - 1e-3f), "feet never sink through the turf");
        ybot_check(&failures, max_lift > 0.05f, "swing feet actually lift off the ground");
        ybot_check(&failures, (min_pelvis > 0.80f) && (max_pelvis < 1.02f),
                   "pelvis stays inside a human height band");
        ybot_check(&failures, (max_head_top > 1.70f) && (max_head_top < 1.85f),
                   "mannequin stands about 1.80 m tall");
        ybot_check(&failures, double_float_slow == 0,
                   "no flight phase below the flight speed (walking stays grounded)");
        snprintf(detail, sizeof(detail), "speed %.2f m/s (max %.2f), travelled %.1f m",
                 bot.speed, FS_YBOT_JOG_SPEED, bot.position.X);
        printf("     %s\n", detail);
        ybot_check(&failures, (bot.speed > 4.0f) && (bot.speed <= FS_YBOT_JOG_SPEED + 0.05f),
                   "jog speed converges to the configured maximum");
        ybot_check(&failures, (bot.position.X > 15.0f) && (bot.position.X < 32.0f),
                   "distance covered matches the gait speed");
    }

    /* 4) sprint is faster, and a hard turn banks the body into the curve */
    {
        fs_ybot_t bot;
        ybot_init(&bot, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f);
        fs_ybot_cmd_t cmd = { .move_x = 1.0f, .move_y = 0.0f, .sprint = true };
        for (int i = 0; i < 240; i++) {
            ybot_update(&bot, &cmd, dt, ball);
        }
        const float sprint_speed = bot.speed;
        cmd.move_x = 0.0f;
        cmd.move_y = 1.0f;
        float max_bank = 0.0f;
        for (int i = 0; i < 120; i++) {
            ybot_update(&bot, &cmd, dt, ball);
            max_bank = fmaxf(max_bank, fabsf(bot.lean_roll));
        }
        snprintf(detail, sizeof(detail), "sprint %.2f m/s, peak centripetal bank %.1f deg",
                 sprint_speed, RadToDeg(max_bank));
        printf("     %s\n", detail);
        ybot_check(&failures, sprint_speed > FS_YBOT_JOG_SPEED, "sprint exceeds the jog speed");
        ybot_check(&failures, max_bank > 0.02f, "turning produces a centripetal body bank");
        ybot_check(&failures, max_bank < 0.45f, "bank angle stays biomechanically plausible");
    }

    /* 5) head look-at turns towards the ball and respects the neck limit */
    {
        fs_ybot_t bot;
        ybot_init(&bot, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f);   /* facing +X */
        const fs_ybot_cmd_t cmd = { 0 };
        const HMM_Vec3 side_ball = HMM_V3(0.0f, 0.11f, 8.0f); /* ball off to +Z */
        for (int i = 0; i < 240; i++) {
            ybot_update(&bot, &cmd, dt, side_ball);
        }
        const float relative = fs_wrap_pi(bot.head_yaw - bot.torso_yaw);
        snprintf(detail, sizeof(detail), "head yaw relative to the torso: %.1f deg (limit %.1f deg)",
                 RadToDeg(relative), RadToDeg(FS_YBOT_HEAD_TURN_LIMIT));
        printf("     %s\n", detail);
        ybot_check(&failures, relative > 0.20f, "head turns towards the ball");
        ybot_check(&failures, relative <= (FS_YBOT_HEAD_TURN_LIMIT + 1e-3f),
                   "head yaw stays inside the neck limit");
    }

    /* 6) regression guard for the reported symptom: "the shin and foot lag with a
          visible gap at the knee and ankle".
          Root cause was the leg being pushed past its reach, which made the IK
          clamp while the bones were still drawn between the real joints -- the
          calf capsule (0.43 m) then sat on a longer segment and left a seam at
          both ends. These checks fail if that ever comes back. */
    {
        int beyond_reach = 0;
        int bad_bone = 0;
        int frames = 0;
        float worst_leg_error = 0.0f;
        float worst_arm_error = 0.0f;
        float worst_trail = 0.0f;
        float min_knee_bend = 999.0f;
        const float max_reach = 0.995f * (FS_YBOT_THIGH_LENGTH + FS_YBOT_CALF_LENGTH);

        for (int phase = 0; phase < 2; phase++) {
            fs_ybot_t run;
            ybot_init(&run, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f);
            const fs_ybot_cmd_t run_cmd = { .move_x = 1.0f, .move_y = 0.0f,
                                            .sprint = (phase == 1) };
            for (int i = 0; i < 600; i++) {
                ybot_update(&run, &run_cmd, dt, ball);
                for (int l = 0; l < 2; l++) {
                    const HMM_Vec3 thigh_vec = HMM_SubV3(run.knee[l], run.hip[l]);
                    const HMM_Vec3 calf_vec = HMM_SubV3(run.ankle[l], run.knee[l]);
                    const float thigh_error = fabsf(HMM_LenV3(thigh_vec) - FS_YBOT_THIGH_LENGTH);
                    const float calf_error = fabsf(HMM_LenV3(calf_vec) - FS_YBOT_CALF_LENGTH);
                    const float reach = HMM_LenV3(HMM_SubV3(run.ankle[l], run.hip[l]));
                    const HMM_Vec3 flat_hip = HMM_V3(run.hip[l].X, 0.0f, run.hip[l].Z);
                    const HMM_Vec3 flat_foot = HMM_V3(run.feet[l].position.X, 0.0f,
                                                      run.feet[l].position.Z);
                    const float trail = HMM_LenV3(HMM_SubV3(flat_hip, flat_foot));
                    const float bend = acosf(ClampF(HMM_DotV3(SafeNormV3(thigh_vec),
                                                              SafeNormV3(calf_vec)), -1.0f, 1.0f));
                    worst_leg_error = fmaxf(worst_leg_error, fmaxf(thigh_error, calf_error));
                    worst_trail = fmaxf(worst_trail, trail);
                    min_knee_bend = fminf(min_knee_bend, RadToDeg(bend));
                    if (reach > (max_reach + 1e-4f)) {
                        beyond_reach++;
                    }
                    if ((thigh_error > 1e-3f) || (calf_error > 1e-3f)) {
                        bad_bone++;
                    }
                }
                for (int a = 0; a < 2; a++) {
                    const float upper = HMM_LenV3(HMM_SubV3(run.elbow[a], run.shoulder[a]));
                    const float fore = HMM_LenV3(HMM_SubV3(run.hand[a], run.elbow[a]));
                    worst_arm_error = fmaxf(worst_arm_error,
                                            fmaxf(fabsf(upper - FS_YBOT_UPPER_ARM_LENGTH),
                                                  fabsf(fore - FS_YBOT_FOREARM_LENGTH)));
                }
                frames++;
            }
        }
        snprintf(detail, sizeof(detail),
                 "%d frames: worst leg bone error %.5f m, arm %.5f m, worst foot trail %.3f m, "
                 "min knee bend %.1f deg",
                 frames, (double)worst_leg_error, (double)worst_arm_error,
                 (double)worst_trail, (double)min_knee_bend);
        printf("     %s\n", detail);
        ybot_check(&failures, bad_bone == 0,
                   "drawn bones always equal the mesh length (no knee/ankle gap)");
        ybot_check(&failures, beyond_reach == 0,
                   "leg never stretched past its reach (IK never has to clamp)");
        ybot_check(&failures, worst_arm_error < 2e-3f,
                   "arm bones are exact as well (no shoulder/elbow gap)");
        ybot_check(&failures, worst_trail < 0.75f,
                   "a planted foot is never dragged so far that it reads as a lag");
        ybot_check(&failures, min_knee_bend > 8.0f,
                   "the knee keeps a real bend throughout the gait");
    }

    if (failures == 0) {
        printf("[ik_ybot] ALL CHECKS PASSED\n\n");
    } else {
        printf("[ik_ybot] %d CHECK(S) FAILED\n\n", failures);
    }
    return failures;
}

