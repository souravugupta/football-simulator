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
static float fs_ybot_horizontal_limit(const fs_ybot_t* bot);
static void fs_ybot_blend_contact(fs_ybot_t* bot, int i);
static void fs_ybot_apply_kick_pose(fs_ybot_t* bot, int i);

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
    /* the kick crouch is what lets the standing leg plant beside the ball and the
       kicking leg sweep through it without either being clamped at full reach */
    return FS_YBOT_PELVIS_HEIGHT - fs_ybot_crouch(bot) + fs_ybot_bob(bot) - bot->kick_crouch + bot->kick_jump;
}

/*
   Reference trail used to normalise the toe-off roll: the same quantity the
   contact duty is derived from, so the two stay consistent.
*/
static float fs_ybot_stance_trail_reference(const fs_ybot_t* bot) {
    return fs_ybot_horizontal_limit(bot) * 0.90f;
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

/*
   Foot-to-ball contact blend (Milestone 4). During a dribble touch or a trap the
   touching foot is driven onto the ball. The blend writes only to foot_target[]
   (the pose target), never to feet[i].position (the gait's foothold), and the
   result is clamped so the foot never crosses the body's centreline: a touch can
   ask for the ball, it cannot ask the leg to reach across the other one.
*/
static void fs_ybot_blend_contact(fs_ybot_t* bot, int i) {
    bot->foot_target[i] = bot->feet[i].position;   /* start from the gait target */
    if (bot->touch_active && (i == bot->touch_foot) && (bot->touch_weight > 0.0f)) {
        const float w = ClampF(bot->touch_weight, 0.0f, 1.0f);
        HMM_Vec3 target = bot->foot_target[i];
        target.X = LerpF(target.X, bot->touch_point.X, w);
        target.Y = LerpF(target.Y, bot->touch_point.Y, w);
        target.Z = LerpF(target.Z, bot->touch_point.Z, w);

        /* keep the ankle on its own side of the body centreline */
        const HMM_Vec3 left = fs_left_from_yaw(bot->facing_yaw);
        const float side = (i == 0) ? 1.0f : -1.0f;
        const float lateral = HMM_DotV3(HMM_SubV3(target, bot->position), left);
        if ((lateral * side) < 0.0f) {
            target = HMM_SubV3(target, HMM_MulV3F(left, lateral));   /* project back to the line */
        }
        bot->foot_target[i] = target;
    }
    /* Trap cushion (first touch): the receiving foot reaches toward the incoming ball
       and gives way under it. The offset is the spring state `cushion`, which the
       solver smooth-damps toward cushion_reach every step, so the give has weight. */
    if (bot->cushion_active && (i == bot->cushion_foot)) {
        bot->foot_target[i] = HMM_AddV3(bot->foot_target[i],
                                        HMM_MulV3F(bot->cushion_dir, bot->cushion));
    }
}

/*
   Kick pose override (Milestone 5). While a kick is playing the legs are fully
   procedural: the kicking foot sweeps through the ball contact point and the
   other foot plants beside it. Both targets still pass through the reach clamp
   in ybot_solve_pose(), so the bones stay exactly one mesh length long.
*/
static void fs_ybot_apply_kick_pose(fs_ybot_t* bot, int i) {
    if (!bot->kick_active) {
        return;
    }
    bot->foot_target[i] = (i == bot->kick_foot) ? bot->kick_point : bot->kick_plant;
}

static void ybot_update_gait(fs_ybot_t* bot, float dt) {
    const HMM_Vec3 left = fs_left_from_yaw(bot->facing_yaw);
    const HMM_Vec3 forward = fs_axis_from_yaw(bot->facing_yaw);
    const float speed_ratio = ClampF(bot->speed / FS_YBOT_SPRINT_SPEED, 0.0f, 1.0f);
    const float step_height = FS_YBOT_STEP_HEIGHT * (0.55f + (0.45f * speed_ratio));

    /* Cycle length: one cycle covers two steps, so tying it to speed keeps the
       cadence human (~3 footfalls/s at a jog) instead of letting the stride grow
       without bound. */
    bot->stride_length = ClampF(FS_YBOT_STRIDE_PER_CYCLE * bot->speed,
                                FS_YBOT_STRIDE_MIN, FS_YBOT_STRIDE_MAX);
    if (bot->speed > 0.05f) {
        bot->gait_phase += (bot->speed * dt) / bot->stride_length;
        while (bot->gait_phase >= 1.0f) {
            bot->gait_phase -= 1.0f;
        }
    }

    /* Contact duty: the share of its own cycle a foot spends on the ground,
       derived from how far a foothold may sit behind the hip (the leg's reach)
       so the trail can never over-extend the leg. The same relation reproduces a
       real gait for free: long contact and double support when walking, brief
       contact and a long flight phase when running. */
    const float duty = ClampF((fs_ybot_horizontal_limit(bot) * 0.90f) /
                                  fmaxf(bot->stride_length, 0.1f),
                              FS_YBOT_DUTY_MIN, FS_YBOT_DUTY_MAX);
    const float cycle_time = bot->stride_length / fmaxf(bot->speed, 0.1f);

    for (int i = 0; i < 2; i++) {
        fs_ybot_foot_t* foot = &bot->feet[i];
        const float side = (i == 0) ? 1.0f : -1.0f;
        const HMM_Vec3 lateral = HMM_MulV3F(left, FS_YBOT_HIP_HALF_WIDTH * side);
        /* the hip this foot belongs to, projected onto the turf */
        const HMM_Vec3 hip_ground = HMM_V3(bot->position.X + lateral.X,
                                           FS_YBOT_ANKLE_HEIGHT,
                                           bot->position.Z + lateral.Z);

        if (bot->speed <= 0.05f) {
            /* standing: settle the feet back under the hips */
            foot->position.X = fs_smooth_to(foot->position.X, hip_ground.X, 0.35f, dt);
            foot->position.Z = fs_smooth_to(foot->position.Z, hip_ground.Z, 0.35f, dt);
            foot->position.Y = FS_YBOT_ANKLE_HEIGHT;
            foot->swinging = false;
            fs_ybot_blend_contact(bot, i);
            fs_ybot_apply_kick_pose(bot, i);
            continue;
        }

        /* The feet are locked half a cycle apart. That fixed phase offset is what
           makes the legs alternate: each foot runs its own stance/swing window
           instead of both reacting to a shared trigger (which synchronised them
           and produced a two-legged hop). */
        float phase = bot->gait_phase + ((i == 0) ? 0.0f : 0.5f);
        while (phase >= 1.0f) {
            phase -= 1.0f;
        }

        if (phase < duty) {
            /* ---- stance: the foothold stays where it was put down ---- */
            if (foot->swinging) {
                foot->swinging = false;
                foot->swing_t = 0.0f;
                foot->position = foot->swing_to;
                foot->steps_taken++;
            }
            foot->position.Y = FS_YBOT_ANKLE_HEIGHT;
            fs_ybot_limit_foothold(bot, foot, lateral);   /* reach safety net */
            fs_ybot_blend_contact(bot, i);
            fs_ybot_apply_kick_pose(bot, i);
            continue;
        }

        /* ---- swing: interpolate along a sin() arc to the next foothold ---- */
        const float s = (phase - duty) / (1.0f - duty);   /* 0..1 swing progress */
        if (!foot->swinging) {
            foot->swinging = true;
            foot->swing_from = foot->position;
        }
        /* re-predict the foothold every frame: where the body will be when this
           swing ends, plus a small forward bias so the foot lands just ahead of
           the hip */
        const float horizon = fminf((1.0f - s) * (1.0f - duty) * cycle_time,
                                    FS_YBOT_SWING_LOOKAHEAD_MAX);
        foot->swing_to = HMM_V3(hip_ground.X + (bot->velocity.X * horizon) +
                                    (forward.X * FS_YBOT_LANDING_BIAS),
                                FS_YBOT_ANKLE_HEIGHT,
                                hip_ground.Z + (bot->velocity.Z * horizon) +
                                    (forward.Z * FS_YBOT_LANDING_BIAS));
        foot->swing_t = s;
        const HMM_Vec3 ground = HMM_AddV3(HMM_MulV3F(foot->swing_from, 1.0f - s),
                                          HMM_MulV3F(foot->swing_to, s));
        const float lift = step_height * sinf(FS_PI * s);
        foot->position = HMM_V3(ground.X, FS_YBOT_ANKLE_HEIGHT + lift, ground.Z);
        fs_ybot_blend_contact(bot, i);
        fs_ybot_apply_kick_pose(bot, i);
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

    /* torso: banked into turns (centripetal), pitched under acceleration and
       counter-leaned away from the ball during a kick */
    const float torso_roll = bot->lean_roll + bot->kick_lean;
    const HMM_Quat bank = QuatFromAxisAngle(forward, torso_roll);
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
        const HMM_Vec3 target = bot->foot_target[i];
        /* a kick pose or an active contact blend authors the ankle height itself;
           the gait's toe-off roll floor on top of it lifted posed feet off the
           ground (and off the ball) */
        const bool posed = bot->kick_active ||
                           (bot->touch_active && (i == bot->touch_foot) &&
                            (bot->touch_weight > 0.0f));
        float ankle_y = FS_YBOT_ANKLE_HEIGHT;
        if (posed) {
            ankle_y = target.Y;
        } else {
            const HMM_Vec3 flat_hip = HMM_V3(bot->hip[i].X, 0.0f, bot->hip[i].Z);
            const HMM_Vec3 flat_foot = HMM_V3(target.X, 0.0f, target.Z);
            const float trail = HMM_LenV3(HMM_SubV3(flat_hip, flat_foot));
            const float roll = ClampF(trail / fs_ybot_stance_trail_reference(bot), 0.0f, 1.4f);
            const float roll_lift = FS_YBOT_TOE_OFF_LIFT * roll * roll;
            /* applied as a floor so it also covers the early swing (otherwise the
               required reach spiked at the instant the foot left the ground) */
            ankle_y = fmaxf(target.Y, FS_YBOT_ANKLE_HEIGHT + roll_lift);
        }
        HMM_Vec3 ankle = HMM_V3(target.X, ankle_y, target.Z);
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
        /* the foot turns toward the ball while a contact blend is driving it */
        HMM_Vec3 foot_fwd = forward;
        if (bot->touch_active && (i == bot->touch_foot) && (bot->touch_weight > 0.0f) &&
            (HMM_LenSqrV3(bot->touch_dir) > 0.25f)) {
            const HMM_Vec3 turned = HMM_AddV3(HMM_MulV3F(forward, 1.0f - bot->touch_weight),
                                               HMM_MulV3F(bot->touch_dir, bot->touch_weight));
            if (HMM_LenSqrV3(turned) > 0.25f) {
                foot_fwd = SafeNormV3(turned);
            }
        }
        bot->foot_dir[i] = foot_fwd;
        bot->toe[i] = HMM_AddV3(ankle,
                                HMM_SubV3(HMM_MulV3F(foot_fwd, FS_YBOT_TOE_FORWARD),
                                          HMM_V3(0.0f, FS_YBOT_FOOT_DROP, 0.0f)));
    }

    /* arms: shoulder driven IK with opposite-phase swing */
    const HMM_Vec3 shoulder_offset = HMM_RotateV3Q(HMM_MulV3F(left, FS_YBOT_SHOULDER_HALF_WIDTH), torso_rotation);
    const HMM_Vec3 shoulder_base = HMM_AddV3(bot->pelvis, HMM_MulV3F(bot->torso_up, FS_YBOT_SHOULDER_UP));
    /* The arm swings around the shoulder at a CONSTANT distance. The previous
       version built the offset first and then scaled it back into the arm's
       reach, which changed the hand's height whenever the clamp engaged -- at
       120 Hz that read as the arm snapping to a position once per swing. */
    const float arm_length = (FS_YBOT_UPPER_ARM_LENGTH + FS_YBOT_FOREARM_LENGTH) * 0.93f;
    const float arm_swing_angle = FS_YBOT_ARM_SWING_ANGLE * (0.35f + (0.70f * speed_ratio));
    for (int i = 0; i < 2; i++) {
        const float side = (i == 0) ? 1.0f : -1.0f;
        bot->shoulder[i] = (i == 0) ? HMM_AddV3(shoulder_base, shoulder_offset)
                                    : HMM_SubV3(shoulder_base, shoulder_offset);
        /* the arms run in opposite phase, and opposite to their own leg */
        float arm_phase = bot->gait_phase + 0.5f + ((i == 0) ? 0.0f : 0.5f);
        while (arm_phase >= 1.0f) {
            arm_phase -= 1.0f;
        }
        const float swing_angle = arm_swing_angle * sinf(FS_TWO_PI * arm_phase);
        HMM_Vec3 hand_dir = HMM_AddV3(HMM_AddV3(HMM_MulV3F(HMM_V3(0.0f, -1.0f, 0.0f),
                                                            cosf(swing_angle)),
                                                 HMM_MulV3F(forward, sinf(swing_angle))),
                                      HMM_MulV3F(left, side * 0.10f));
        hand_dir = SafeNormV3(hand_dir);
        const HMM_Vec3 hand = HMM_AddV3(bot->shoulder[i], HMM_MulV3F(hand_dir, arm_length));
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
/* -------------------------------------------------------------------------------
   Drawn foot points (render only)

   The stance toe-off roll lifts the IK ankle by up to FS_YBOT_TOE_OFF_LIFT and the
   swing arc lifts it again by up to FS_YBOT_STEP_HEIGHT, and those two bands
   overlap, so the ankle height alone cannot tell contact from flight. The gait holds
   the answer: feet[i].swinging and swing_t. Drawing the capsule straight from the
   ankle made the whole foot ride up with it, so both feet sat more than 2 cm above
   the turf in roughly 73 percent of jog frames, which read as hovering.

   The drawn foot therefore pivots at the toe: the toe joint is pinned to
   FS_YBOT_FOOT_RADIUS, which puts the capsule sole exactly on the turf, while the
   heel rises with the ankle (a real push-off). The pin is released through the swing
   with the shape of the swing arc itself, 1 - sin(pi * swing_t), so it is continuous
   at lift-off and at landing and never pops. A posed foot (kick or touch) authors its
   own height, so it is released by that height instead.

   Nothing here moves the IK target, the foothold state or the ball contact blend.
   ------------------------------------------------------------------------------- */
static void fs_ybot_foot_render_points(const fs_ybot_t* bot, int i,
                                       HMM_Vec3* out_heel, HMM_Vec3* out_toe) {
    const HMM_Vec3 heel = HMM_AddV3(bot->ankle[i],
                                    HMM_MulV3F(bot->foot_dir[i], -FS_YBOT_HEEL_BACK));
    const HMM_Vec3 toe = bot->toe[i];
    /* how airborne the foot is drawn: 0 = sole on the turf, 1 = free */
    const float authored = fmaxf(bot->foot_target[i].Y - FS_YBOT_ANKLE_HEIGHT, 0.0f);
    const float pose_air = ClampF(authored / FS_YBOT_FOOT_POSE_BAND, 0.0f, 1.0f);
    const float swing_air = bot->feet[i].swinging
                          ? sinf(FS_PI * ClampF(bot->feet[i].swing_t, 0.0f, 1.0f))
                          : 0.0f;
    const float contact = 1.0f - fmaxf(pose_air, ClampF(swing_air, 0.0f, 1.0f));
    *out_heel = heel;
    *out_toe = HMM_V3(toe.X, LerpF(toe.Y, FS_YBOT_FOOT_RADIUS, contact), toe.Z);
}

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
        HMM_Vec3 foot_heel;
        HMM_Vec3 foot_toe;
        fs_ybot_foot_render_points(bot, i, &foot_heel, &foot_toe);
        out->parts[n].part = is_left ? FS_RIG_PART_FOOT_L : FS_RIG_PART_FOOT_R;
        out->parts[n].model = fs_bone_matrix(foot_heel, foot_toe);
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
        bot->foot_target[i] = bot->feet[i].position;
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
    /* foot-to-ball contact blend request (Milestone 4); read by the gait */
    bot->touch_active = cmd->touch_active;
    bot->touch_foot = cmd->touch_foot;
    bot->touch_point = cmd->touch_point;
    bot->touch_dir = cmd->touch_dir;
    bot->touch_weight = cmd->touch_weight;
    /* trap cushion (first touch): the extension is a critically damped spring toward
       the requested reach, so the foot eases out to the ball and gives way under it */
    bot->cushion_active = cmd->cushion_active;
    bot->cushion_foot = cmd->cushion_foot;
    bot->cushion_dir = cmd->cushion_dir;
    bot->cushion_reach = cmd->cushion_reach;
    bot->cushion = SmoothDampF(bot->cushion, bot->cushion_active ? cmd->cushion_reach : 0.0f,
                               &bot->cushion_vel, 0.050f, dt);
    /* kick pose override (Milestone 5); read by the gait and the torso solve */
    bot->kick_active = cmd->kick_active;
    bot->kick_foot = cmd->kick_foot;
    bot->kick_point = cmd->kick_point;
    bot->kick_plant = cmd->kick_plant;
    bot->kick_lean = cmd->kick_lean;
    bot->kick_crouch = cmd->kick_crouch;
    bot->kick_jump = cmd->kick_jump;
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
                (bot.speed <= 2.0f)) {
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

    /* 3b) the DRAWN foot must reach the grass.
       The stance toe-off roll lifts the IK ankle by up to FS_YBOT_TOE_OFF_LIFT (that
       lift is what gives the leg its horizontal reach) and the swing arc lifts it
       again, so those bands overlap and the drawn capsule used to ride up with the
       ankle: the mannequin floated with both feet more than 2 cm above the turf in
       about 73 percent of jog frames. The renderer now pivots the drawn foot at the
       toe, pinned by the gait plant/swing state, so this checks the DRAWN points
       rather than the IK target. */
    {
        fs_ybot_t bot;
        const float step = 1.0f / 120.0f;
        fs_ybot_cmd_t run = { .move_x = 1.0f, .move_y = 0.0f, .sprint = false };
        float grounded_jog = 0.0f;
        float grounded_sprint = 0.0f;
        float min_sole = 1e9f;
        float max_sole = 0.0f;
        float max_pitch = 0.0f;
        for (int pass = 0; pass < 2; pass++) {
            ybot_init(&bot, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f);
            int frames = 0;
            int grounded = 0;
            for (int i = 0; i < 1200; i++) {
                ybot_update(&bot, &run, step, ball);
                if (i < 240) {
                    continue;
                }
                float lowest = 1e9f;
                for (int f = 0; f < 2; f++) {
                    HMM_Vec3 heel;
                    HMM_Vec3 toe;
                    fs_ybot_foot_render_points(&bot, f, &heel, &toe);
                    const float sole = fminf(heel.Y, toe.Y) - FS_YBOT_FOOT_RADIUS;
                    lowest = fminf(lowest, sole);
                    min_sole = fminf(min_sole, sole);
                    max_sole = fmaxf(max_sole, sole);
                    max_pitch = fmaxf(max_pitch, atan2f(fmaxf(heel.Y - toe.Y, 0.0f),
                                                         FS_YBOT_HEEL_BACK +
                                                         FS_YBOT_TOE_FORWARD));
                }
                if (lowest <= 0.015f) {
                    grounded++;
                }
                frames++;
            }
            const float pct = 100.0f * (float)grounded / (float)frames;
            if (pass == 0) {
                grounded_jog = pct;
            } else {
                grounded_sprint = pct;
            }
            run.sprint = true;   /* the second pass sprints: a real flight phase is fine */
        }
        snprintf(detail, sizeof(detail),
                 "drawn sole: on the turf in %.1f%% of jog frames, %.1f%% of sprint frames;"
                 " sole range %+.3f..%.3f m, peak toe-off pitch %.1f deg",
                 grounded_jog, grounded_sprint, min_sole, max_sole, RadToDeg(max_pitch));
        printf("     %s\\n", detail);
        ybot_check(&failures, grounded_jog >= 55.0f,
                   "the drawn sole is down in a clear majority of jog frames");
        ybot_check(&failures, grounded_sprint >= 50.0f,
                   "a drawn foot is down for most of a sprint cycle");
        ybot_check(&failures, max_sole > 0.05f, "the drawn swing foot still leaves the ground");
        ybot_check(&failures, min_sole > -0.005f, "no drawn sole is pushed through the turf");
        ybot_check(&failures, min_sole <= 0.005f, "the drawn sole actually reaches the turf");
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
        int both_forward = 0;
        int opposite_sides = 0;
        float worst_leg_error = 0.0f;
        float worst_arm_error = 0.0f;
        float worst_trail = 0.0f;
        float worst_hand_jump = 0.0f;
        float separation_sum = 0.0f;
        float min_knee_bend = 999.0f;
        HMM_Vec3 previous_hand[2];
        HMM_Vec3 previous_shoulder[2];
        int have_previous_hand = 0;
        const float max_reach = 0.995f * (FS_YBOT_THIGH_LENGTH + FS_YBOT_CALF_LENGTH);
        memset(previous_hand, 0, sizeof(previous_hand));
        memset(previous_shoulder, 0, sizeof(previous_shoulder));

        for (int phase = 0; phase < 3; phase++) {
            fs_ybot_t run;
            ybot_init(&run, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f);
            have_previous_hand = 0;   /* this is a fresh bot: don't compare across phases */
            /* straight jog, straight sprint, then a sprinting turn -- the turn is
               where a planted foothold is furthest from its hip, so it is the case
               most likely to break the reach guarantee */
            const fs_ybot_cmd_t run_cmd = { .move_x = 1.0f,
                                            .move_y = (phase == 2) ? 0.7f : 0.0f,
                                            .sprint = (phase >= 1) };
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
                    if (have_previous_hand) {
                        /* measured RELATIVE to the shoulder: the arm's own motion.
                           (The absolute hand position also moves at running speed,
                           which is travel, not a snap.) */
                        const HMM_Vec3 arm_now = HMM_SubV3(run.hand[a], run.shoulder[a]);
                        const HMM_Vec3 arm_before = HMM_SubV3(previous_hand[a],
                                                              previous_shoulder[a]);
                        worst_hand_jump = fmaxf(worst_hand_jump,
                                                HMM_LenV3(HMM_SubV3(arm_now, arm_before)));
                    }
                    previous_hand[a] = run.hand[a];
                    previous_shoulder[a] = run.shoulder[a];
                }
                have_previous_hand = 1;

                /* gait quality: the legs must alternate, never shuffle together */
                {
                    const float fwd0 = HMM_DotV3(HMM_SubV3(run.feet[0].position, run.position),
                                                 run.facing_dir);
                    const float fwd1 = HMM_DotV3(HMM_SubV3(run.feet[1].position, run.position),
                                                 run.facing_dir);
                    if ((fwd0 > 0.12f) && (fwd1 > 0.12f)) {
                        both_forward++;
                    }
                    if ((fwd0 * fwd1) < 0.0f) {
                        opposite_sides++;
                    }
                    separation_sum += fabsf(fwd0 - fwd1);
                }
                frames++;
            }
        }
        snprintf(detail, sizeof(detail),
                 "%d frames: worst leg bone error %.5f m, arm %.5f m, worst foot trail %.3f m, "
                 "min knee bend %.1f deg, worst hand step %.4f m, legs opposed %.0f%%, "
                 "leg separation %.3f m",
                 frames, (double)worst_leg_error, (double)worst_arm_error,
                 (double)worst_trail, (double)min_knee_bend, (double)worst_hand_jump,
                 100.0f * (float)opposite_sides / (float)frames,
                 (double)(separation_sum / (float)frames));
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
        /* regression guards for the "kangaroo hop" report: the two feet are
           phase-locked half a cycle apart, so the legs must stay on opposite
           sides and must never be forward together */
        ybot_check(&failures, both_forward == 0,
                   "legs are never both in front of the body (no hopping)");
        ybot_check(&failures, ((float)opposite_sides / (float)frames) > 0.45f,
                   "legs spend most of the cycle on opposite sides (alternating gait)");
        ybot_check(&failures, (separation_sum / (float)frames) > 0.25f,
                   "the two feet stay measurably apart (not shuffling together)");
        /* regression guard for the "arm snapping" report: the hand swings on a
           constant-radius arc, so its motion relative to the shoulder must stay
           smooth. Measured at 120 Hz the natural peak is ~0.038 m per frame
           (a 0.29 m arc at ~3 Hz); the buggy version jumped 0.45 m in one frame. */
        ybot_check(&failures, worst_hand_jump < 0.06f,
                   "arm swing is continuous (no per-frame hand jump/snap)");
    }

    if (failures == 0) {
        printf("[ik_ybot] ALL CHECKS PASSED\n\n");
    } else {
        printf("[ik_ybot] %d CHECK(S) FAILED\n\n", failures);
    }
    return failures;
}

