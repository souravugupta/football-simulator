#ifndef FS_IK_YBOT_H
#define FS_IK_YBOT_H

/*
    ik_ybot.h -- procedural "Y-Bot" mannequin: hierarchical transform rig,
    analytical 2-bone IK, procedural gait, centripetal lean, arm swing and head
    look-at (AGENTS.md section 5.B).

    This module is strictly pure C11: it never touches sokol_gfx or sokol_app.
    It solves the pose and emits a list of (part, model matrix) instances that
    src/renderer.c uploads and draws, which keeps all IK/body maths testable
    headlessly (see ik_ybot_selftest()).

    Bone convention: every limb capsule mesh is authored along its local +Y axis,
    so a bone from `start` to `end` is placed with
        model = translate((start + end) / 2) * QuatFromToRotation(+Y, end - start)
    Body facing: `facing_yaw` measures the forward direction in the XZ plane as
    forward = (cos(yaw), 0, sin(yaw)); the same (cos, sin) convention the pitch
    markings use.
*/

#include <stdbool.h>
#include "HandmadeMath.h"

/* ---- proportions (AGENTS.md section 5.B, total height 1.80 m) ---- */
#define FS_YBOT_TOTAL_HEIGHT        1.80f
#define FS_YBOT_PELVIS_RADIUS       0.13f
#define FS_YBOT_PELVIS_HEIGHT       0.95f   /* resting pelvis centre above turf */
#define FS_YBOT_CHEST_RADIUS        0.14f
#define FS_YBOT_CHEST_LENGTH        0.42f
#define FS_YBOT_HEAD_RADIUS         0.11f
#define FS_YBOT_THIGH_LENGTH        0.44f   /* L1 */
#define FS_YBOT_CALF_LENGTH         0.43f   /* L2 */
#define FS_YBOT_FOOT_LENGTH         0.24f
#define FS_YBOT_UPPER_ARM_LENGTH    0.30f
#define FS_YBOT_FOREARM_LENGTH      0.27f
#define FS_YBOT_THIGH_RADIUS        0.075f
#define FS_YBOT_CALF_RADIUS         0.060f
#define FS_YBOT_FOOT_RADIUS         0.050f
#define FS_YBOT_UPPER_ARM_RADIUS    0.055f
#define FS_YBOT_FOREARM_RADIUS      0.045f
#define FS_YBOT_HIP_HALF_WIDTH      0.090f
#define FS_YBOT_SHOULDER_HALF_WIDTH 0.180f
#define FS_YBOT_ANKLE_HEIGHT        0.090f  /* ankle target height above turf */
/* RENDER ONLY. The IK ankle must stay this high: the stance toe-off roll raises it
   further, and that lift is what gives the leg its horizontal reach. The drawn foot
   is pivoted at the toe instead so its sole stays on the turf through the whole of
   stance. Nothing here lowers the IK target, the foothold state or the ball contact
   blend. */
/* foot geometry (shared with the ball-contact code, which needs the toe length) */
#define FS_YBOT_TOE_FORWARD         0.18f   /* ankle -> toe */
#define FS_YBOT_HEEL_BACK           0.06f   /* ankle -> heel */
#define FS_YBOT_FOOT_DROP           0.035f  /* foot capsule dips below the ankle */
#define FS_YBOT_FOOT_POSE_BAND      0.240f  /* m of authored target lift at which a
                                               posed (kick or touch) foot is drawn free */

/* ---- gait / locomotion tuning ---- */
#define FS_YBOT_JOG_SPEED           4.6f    /* m/s */
#define FS_YBOT_SPRINT_SPEED        7.6f    /* m/s */
#define FS_YBOT_CLOSE_CONTROL_SPEED 2.6f    /* m/s (M4 shields the ball at this pace) */
#define FS_YBOT_JOG_ACCEL           9.0f    /* m/s^2 */
#define FS_YBOT_BRAKE_ACCEL        14.0f    /* m/s^2 */
#define FS_YBOT_SLOW_TURN_RATE      7.0f    /* rad/s at low speed */
#define FS_YBOT_FAST_TURN_RATE      2.4f    /* rad/s at full sprint */
#define FS_YBOT_STRIDE_PER_CYCLE    0.66f   /* s of cycle per m/s (stride = 0.66*v) */
#define FS_YBOT_STRIDE_MIN          0.90f   /* m per gait cycle at a walk */
#define FS_YBOT_STRIDE_MAX          3.20f   /* m per gait cycle at a sprint */
#define FS_YBOT_STEP_HEIGHT         0.16f   /* m, peak of the swing arc */
#define FS_YBOT_LANDING_BIAS        0.16f   /* m, foot lands slightly ahead */
#define FS_YBOT_SWING_LOOKAHEAD_MAX 0.16f   /* s, cap on the footstep prediction */
/* Contact duty (the fraction of its own cycle a foot spends on the ground) is
   derived at runtime from how far a foothold may sit behind the hip, i.e. from
   the leg's reach. That both bounds the trail and reproduces a real gait: long
   contact with double support at walking pace, brief contact plus a long flight
   phase when running. These are the clamps on that derivation. */
#define FS_YBOT_DUTY_MIN            0.15f
#define FS_YBOT_DUTY_MAX            0.65f
/* Toe-off: as a planted foot trails behind, the ankle rises (the foot rolls onto
   the toes). This is what buys the horizontal room needed at the end of stance --
   without it the leg is dragged straight and the IK has to clamp. */
#define FS_YBOT_TOE_OFF_LIFT        0.170f  /* m of ankle lift at full trail */
/* a real runner drops the hips: this is what gives the knee room to flex */
#define FS_YBOT_RUN_CROUCH          0.060f  /* m at full sprint */
#define FS_YBOT_BOB_MIN             0.018f  /* m, pelvis bob at walking pace */
#define FS_YBOT_BOB_MAX             0.070f  /* m, pelvis bob at full sprint */
#define FS_YBOT_ARM_SWING_ANGLE     0.55f   /* rad, ramped in with speed */
#define FS_YBOT_HEAD_TURN_LIMIT     1.35f   /* rad, head yaw relative to torso */

/* -------------------------------------------------------------------------------
   Render instances

   The rig emits one instance per visible part; mirrored parts (arms, legs) share
   a single mesh and are mirrored purely through their model matrix.
   ------------------------------------------------------------------------------- */
typedef enum fs_rig_part_t {
    FS_RIG_PART_PELVIS = 0,
    FS_RIG_PART_CHEST,
    FS_RIG_PART_HEAD,
    FS_RIG_PART_UPPER_ARM_L,
    FS_RIG_PART_UPPER_ARM_R,
    FS_RIG_PART_FOREARM_L,
    FS_RIG_PART_FOREARM_R,
    FS_RIG_PART_THIGH_L,
    FS_RIG_PART_THIGH_R,
    FS_RIG_PART_CALF_L,
    FS_RIG_PART_CALF_R,
    FS_RIG_PART_FOOT_L,
    FS_RIG_PART_FOOT_R,
    FS_RIG_PART_COUNT
} fs_rig_part_t;

typedef struct fs_rig_part_instance_t {
    fs_rig_part_t part;
    HMM_Mat4 model;
} fs_rig_part_instance_t;

typedef struct fs_rig_render_t {
    bool visible;
    int count;
    fs_rig_part_instance_t parts[FS_RIG_PART_COUNT];
} fs_rig_render_t;

/* -------------------------------------------------------------------------------
   Simulation state
   ------------------------------------------------------------------------------- */

/* movement intent in WORLD space (the app rotates the stick by the camera yaw) */
typedef struct fs_ybot_cmd_t {
    float move_x;               /* -1..1, world +X */
    float move_y;               /* -1..1, world +Z */
    bool sprint;                /* R1 */
    bool close_control;         /* R2 held */

    /* Optional foot-to-ball contact blend (Milestone 4). When `touch_active` is
       set, the chosen foot's ankle target is blended towards `touch_point`, so
       the foot is procedurally driven onto the ball for a touch or a trap. */
    bool touch_active;
    int touch_foot;             /* 0 = left, 1 = right */
    HMM_Vec3 touch_point;       /* ankle target where the foot meets the ball */
    HMM_Vec3 touch_dir;         /* player -> ball at the contact (the foot turns) */
    float touch_weight;         /* 0..1 blend amount */

    /* Trap cushion (Milestone 4, first touch). The receiving foot reaches out along
       `cushion_dir` toward the incoming ball before it arrives and gives way as it
       absorbs the impact: `cushion_reach` is the desired extension in metres
       (+ out toward the ball, - recoil away from it) and the solver spring-damps the
       actual offset toward it, so the give is a spring, not a snap. */
    bool cushion_active;
    int cushion_foot;           /* 0 = left, 1 = right */
    HMM_Vec3 cushion_dir;       /* world, unit: player -> ball */
    float cushion_reach;        /* m, desired extension (+ out, - recoil) */

    /* Optional kick pose override (Milestone 5). While `kick_active`, the
       kicking foot is placed at `kick_point` (sweeping through the ball during a
       strike), the other foot plants at `kick_plant` beside the ball, and the
       torso counter-leans by `kick_lean` radians. */
    bool kick_active;
    int kick_foot;              /* 0 = left, 1 = right */
    HMM_Vec3 kick_point;        /* kicking foot ankle target */
    HMM_Vec3 kick_plant;        /* plant foot ankle target */
    float kick_lean;            /* rad, torso counter-lean away from the ball */
    float kick_crouch;          /* m, extra pelvis drop so the legs can reach */
    float kick_jump;            /* m, pelvis rise for a header */
} fs_ybot_cmd_t;

typedef struct fs_ybot_foot_t {
    HMM_Vec3 position;          /* current ankle position */
    HMM_Vec3 swing_from;
    HMM_Vec3 swing_to;
    float swing_t;              /* 0 = planted, 0..1 while swinging */
    bool swinging;
    int steps_taken;            /* diagnostics: completed swings */
} fs_ybot_foot_t;

typedef struct fs_ybot_t {
    /* rigid body state */
    HMM_Vec3 position;          /* ground contact point (y = 0) */
    HMM_Vec3 velocity;
    float facing_yaw;           /* radians, see the convention at the top */
    float speed;                /* |velocity| */

    /* gait state */
    float gait_phase;           /* 0..1, one full cycle = two steps */
    float stride_length;
    float pelvis_bob;
    float lean_roll;            /* centripetal bank into turns */
    float lean_pitch;           /* forward pitch under acceleration */
    fs_ybot_foot_t feet[2];     /* 0 = left, 1 = right */

    /* IK/display ankle targets. These start as feet[i].position (the gait's own
       foothold) and are then modified by the foot-to-ball contact blend and the
       kick pose. Keeping them separate means a touch can never permanently
       displace the gait's foothold state, which previously left a foot stranded
       on the wrong side of the body after the touch ended. */
    HMM_Vec3 foot_target[2];

    /* smoothed head aim */
    HMM_Vec3 look_direction;

    /* foot-to-ball contact blend (Milestone 4), copied from the command each step */
    bool touch_active;
    int touch_foot;
    HMM_Vec3 touch_point;
    HMM_Vec3 touch_dir;
    HMM_Vec3 foot_dir[2];       /* solved foot direction (turns toward the ball) */
    float touch_weight;

    /* trap cushion (first touch), copied from the command each step */
    bool cushion_active;
    int cushion_foot;
    HMM_Vec3 cushion_dir;
    float cushion_reach;        /* m, target extension this step */
    float cushion;              /* m, smoothed extension (the spring state) */
    float cushion_vel;

    /* kick pose override (Milestone 5), copied from the command each step */
    bool kick_active;
    int kick_foot;
    HMM_Vec3 kick_point;
    HMM_Vec3 kick_plant;
    float kick_lean;
    float kick_crouch;
    float kick_jump;            /* m, pelvis rise for a header */

    /* solved pose (public so the debug overlay can draw IK targets and poles) */
    HMM_Vec3 pelvis;
    HMM_Vec3 chest;
    HMM_Vec3 neck;
    HMM_Vec3 head;
    HMM_Vec3 hip[2];
    HMM_Vec3 knee[2];
    HMM_Vec3 ankle[2];
    HMM_Vec3 toe[2];
    HMM_Vec3 knee_pole[2];
    HMM_Vec3 shoulder[2];
    HMM_Vec3 elbow[2];
    HMM_Vec3 hand[2];
    HMM_Vec3 torso_up;
    HMM_Vec3 facing_dir;
    float torso_yaw;
    float head_yaw;             /* absolute, already clamped to the torso */
} fs_ybot_t;

/* Places the bot at rest on the turf at `position` (y is forced to 0). */
void ybot_init(fs_ybot_t* bot, HMM_Vec3 position, float facing_yaw);

/* Advances locomotion, the gait generator, body mechanics and the IK pose. Must
   be called with the fixed simulation step (1/120 s). */
void ybot_update(fs_ybot_t* bot, const fs_ybot_cmd_t* cmd, float dt, HMM_Vec3 look_target);

/* Fills the render instance list from the solved pose. */
void ybot_build_render(const fs_ybot_t* bot, fs_rig_render_t* out);

/*
    Analytical 2-bone IK (also used by the self test and by M4/M5, where the
    kicking leg must be driven straight through the ball contact point).

    Given the hip `h`, the ankle target `t` and a `pole` hint, solves the knee
    position. |t - h| is clamped to 0.995 * (l1 + l2) so the limb can never
    hyperextend/snap, and the knee is placed on the pole side of the hip-target
    axis. Returns false for degenerate input (the pose then stays a straight leg).
*/
bool ybot_solve_two_bone_ik(HMM_Vec3 hip, HMM_Vec3 target, HMM_Vec3 pole,
                            float l1, float l2, HMM_Vec3* out_knee);

/*
    Headless verification of the IK solver and gait generator: bone lengths, pole
    side, hyperextension clamping, finite output, alternating footfalls,
    non-penetrating feet and a sane pelvis height. Prints a report and returns the
    number of failed checks (0 == everything passed).
*/
int ik_ybot_selftest(void);

#endif /* FS_IK_YBOT_H */
