/*
    main.c -- sokol_app entry points, the fixed-timestep (120 Hz) simulation
    loop, and the smooth-damped broadcast camera.

    Milestone 1 scope: this file deliberately contains no ball physics, no
    player controller and no IK yet (those are Milestones 2-5). What it *does*
    establish is the frame/time infrastructure every later milestone plugs
    into: a 120 Hz fixed-substep accumulator (AGENTS.md section 5) plus the
    camera the Y-Bot will be followed with.

    Units: strict SI. Angles: radians. Coordinate system: right-handed, Y up,
    +X towards the right touchline, +Z towards the near touchline, pitch on the
    Y = 0 plane centred on the origin.
*/

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_time.h"

#include "HandmadeMath.h"

#include "log.h"
#include "input.h"
#include "ik_ybot.h"
#include "player_ctrl.h"
#include "math_ext.h"
#include "physics_ball.h"
#include "renderer.h"

#define FS_FIXED_DT      (1.0f / 120.0f)    /* simulation substep (AGENTS.md 5.A) */
#define FS_MAX_SUBSTEPS  8                  /* spiral-of-death guard */
#define FS_MAX_FRAME_DT  0.25f
#define FS_NUM_KEYS      512                /* sapp_keycode values top out at 348 */

/* -------------------------------------------------------------------------------
   Smooth-damped broadcast camera

   The input drives a *target* (focus point + spherical offset); the actual eye
   position and look-at point follow it through SmoothDampF killers, which is
   what gives the camera its weight. `L1` (recentring behind the player) arrives
   with src/input_macos.m in Milestone 3 -- until then `R` performs the reset.
   ------------------------------------------------------------------------------- */
/* Framing weights: the ball carries the frame (70%) and the player the rest (30%),
   with velocity lead on both so the view opens up ahead of a run. The ball's pull is
   capped in metres so a struck ball leaving the player cannot drag him out of shot. */
#define FS_CAM_BALL_WEIGHT      0.70f
#define FS_CAM_BALL_LEAD        0.16f
#define FS_CAM_PLAYER_LEAD      0.22f
#define FS_CAM_BALL_PULL_MAX    4.0f

typedef struct fs_camera_t {
    HMM_Vec3 focus;         /* framing target on the pitch (input driven) */
    float yaw;              /* orbit around the focus; 0 = standing on +Z */
    float pitch;            /* downward tilt in radians */
    float distance;         /* metres between eye and focus */
    float fov_deg;
    HMM_Vec3 eye;           /* smoothed camera position */
    HMM_Vec3 eye_vel;
    HMM_Vec3 look_at;       /* smoothed look-at point */
    HMM_Vec3 look_at_vel;
} fs_camera_t;

typedef struct fs_app_t {
    fs_camera_t cam;
    bool keys[FS_NUM_KEYS];
    bool debug_overlay;
    bool auto_orbit;
    uint64_t last_time;
    float accumulator;
    int64_t sim_steps;

    /* Milestone 2: the ball plus the debug launcher state */
    fs_ball_t ball;
    fs_ball_params_t ball_params;
    int preset_index;
    float speed_scale;
    float spin_scale;

    /* Milestone 3: gamepad state and the procedural player (Milestone 4: ball control) */
    fs_input_t input;
    fs_player_t player;
    fs_rig_render_t rig;
    bool demo_mode;             /* scripted circular run, for testing without a pad */
    float demo_time;
    bool prev_debug_button;     /* edge detection for the polled pad buttons */
    bool prev_recentre_button;
    /* goals: score, the last plane crossing and the result banner */
    int   score;
    float prev_ball_x;
    float goal_flash;           /* s remaining on the result banner */
    char  last_result[24];
} fs_app_t;

static fs_app_t g_app;

/* set from the command line before the app graph is created */
static bool g_requested_demo = false;

/* logging callback shared by sokol_app and sokol_gfx (see src/log.h) */
void fs_log(const char* tag,
            uint32_t log_level,
            uint32_t log_item_id,
            const char* message_or_null,
            uint32_t line_nr,
            const char* filename_or_null,
            void* user_data) {
    (void)user_data;
    static const char* levels[4] = { "panic", "error", "warning", "info" };
    const char* level = (log_level < 4u) ? levels[log_level] : "log";
    if (message_or_null != NULL) {
        fprintf(stderr, "[%s][%s] %s (%s:%u)\n", tag, level, message_or_null,
                (filename_or_null != NULL) ? filename_or_null : "?", line_nr);
    } else {
        fprintf(stderr, "[%s][%s] log item %u (%s:%u)\n", tag, level, log_item_id,
                (filename_or_null != NULL) ? filename_or_null : "?", line_nr);
    }
    fflush(stderr);
    if (log_level == 0u) {
        /* sokol panics mean the API was used illegally: stop immediately */
        abort();
    }
}

/* -------------------------------------------------------------------------------
   camera helpers
   ------------------------------------------------------------------------------- */

static HMM_Vec3 fs_camera_offset(const fs_camera_t* cam) {
    const float cp = cosf(cam->pitch);
    return HMM_V3(sinf(cam->yaw) * cam->distance * cp,
                  sinf(cam->pitch) * cam->distance,
                  cosf(cam->yaw) * cam->distance * cp);
}

static void fs_camera_reset(fs_camera_t* cam) {
    memset(cam, 0, sizeof(*cam));
    cam->focus = HMM_V3(0.0f, 0.0f, 0.0f);
    cam->yaw = 0.0f;
    cam->pitch = DegToRad(30.0f);
    cam->distance = 36.0f;
    cam->fov_deg = 34.0f;
    cam->eye = HMM_AddV3(cam->focus, fs_camera_offset(cam));
    cam->look_at = cam->focus;
}

static bool fs_key(const sapp_keycode key) {
    const int index = (int)key;
    if ((index < 0) || (index >= FS_NUM_KEYS)) {
        return false;
    }
    return g_app.keys[index];
}

/* -------------------------------------------------------------------------------
   Milestone 2: ball debug launcher

   Incoming balls are fired from 30 m out towards the centre spot so the flight,
   the bounce and the spin behaviour all read clearly from the broadcast camera.
   The presets live in src/physics_ball.c and are shared with the headless self
   test, so what you fire here is exactly what gets verified by --selftest.
   ------------------------------------------------------------------------------- */

#define FS_LAUNCH_DISTANCE 30.0f

static HMM_Vec3 app_launch_origin(void) {
    return HMM_V3(-FS_LAUNCH_DISTANCE, FS_BALL_RADIUS + 0.05f, 0.0f);
}

static HMM_Vec3 app_launch_target(void) {
    return HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f);
}

static void app_select_preset(int index) {
    if ((index < 0) || (index >= FS_BALL_PRESET_COUNT)) {
        return;
    }
    g_app.preset_index = index;
    printf("[ball] preset %d/%d: %s\n", index + 1, FS_BALL_PRESET_COUNT,
           FS_BALL_PRESETS[index].name);
    fflush(stdout);
}

static void app_fire_launcher(void) {
    const fs_ball_preset_t* preset = &FS_BALL_PRESETS[g_app.preset_index];
    physics_ball_reset(&g_app.ball, app_launch_origin());
    physics_ball_launch_preset(&g_app.ball, preset, app_launch_origin(), app_launch_target(),
                               g_app.speed_scale, g_app.spin_scale);
    printf("[ball] fired '%s': %.1f m/s, %.0f deg, topspin %.0f rad/s, sidespin %.0f rad/s"
           " [power x%.2f spin x%.2f]\n",
           preset->name,
           preset->speed * g_app.speed_scale,
           RadToDeg(preset->elevation),
           preset->spin_top * g_app.spin_scale,
           preset->spin_side * g_app.spin_scale,
           g_app.speed_scale,
           g_app.spin_scale);
    fflush(stdout);
}

static void app_reset_ball(void) {
    physics_ball_reset(&g_app.ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
    printf("[ball] reset to the centre spot\n");
    fflush(stdout);
}

/*
    Ball debug visualisation (AGENTS.md section 7): velocity vector, angular
    velocity vector and a predicted trajectory arc computed by stepping a
    throw-away copy of the ball state, plus a marker on the predicted landing
    point.
*/
static void app_queue_ball_debug(const fs_ball_t* ball, const fs_ball_params_t* params) {
    renderer_debug_vector(ball->pos, ball->vel, 0.35f, 12.0f, HMM_V4(0.30f, 1.00f, 0.35f, 1.0f));
    renderer_debug_vector(ball->pos, ball->omega, 0.03f, 6.0f, HMM_V4(1.00f, 0.35f, 1.00f, 1.0f));
    renderer_debug_marker(ball->pos, 0.25f, HMM_V4(1.00f, 1.00f, 1.00f, 1.0f));

    if (ball->at_rest) {
        return;
    }
    fs_ball_t predicted = *ball;
    HMM_Vec3 points[48];
    int count = 0;
    /* 5 fixed steps per sample -> 24 Hz samples across a 2.0 s window */
    for (int i = 0; i < 48; i++) {
        for (int k = 0; k < 5; k++) {
            physics_ball_step(&predicted, params, FS_FIXED_DT);
        }
        points[count++] = predicted.pos;
    }
    const HMM_Vec4 arc = HMM_V4(1.0f, 0.90f, 0.20f, 1.0f);
    renderer_debug_polyline(points, count, arc);
    renderer_debug_marker(points[count - 1], 0.5f, arc);
}

/* -------------------------------------------------------------------------------
   Milestone 3: input mapping, the procedural player and the follow camera
   ------------------------------------------------------------------------------- */

static HMM_Vec3 app_player_spawn(void) {
    /* a few metres off the centre spot, facing it */
    return HMM_V3(-7.0f, 0.0f, 4.0f);
}

/* Recentres the broadcast camera behind the player (the L1 / R binding). */
static void app_camera_recentre(void) {
    fs_camera_t* cam = &g_app.cam;
    fs_camera_reset(cam);
    /* the camera offset is (sin yaw, 0, cos yaw) * distance, so "behind the
       player" means yaw = -(facing + 90 degrees) */
    cam->yaw = -(g_app.player.ybot.facing_yaw + FS_HALF_PI);
    cam->focus = HMM_AddV3(g_app.player.ybot.position, HMM_V3(0.0f, 1.05f, 0.0f));
    cam->eye = HMM_AddV3(cam->focus, fs_camera_offset(cam));
    cam->look_at = cam->focus;
}

/*
    Builds the movement command for this step: gamepad first, keyboard fallback
    when no pad is attached (WASD/arrows move, Space sprints, ctrl closes down),
    and a scripted circle in --demo mode. The stick is camera-relative, so the
    intent is rotated into world space here.

    Kick buttons (pass / through / cross / shoot) are wired now but acted on in
    Milestone 5 -- the power gauge and launch logic live there.
*/
static fs_player_cmd_t app_build_command(void) {
    fs_player_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));

    float stick_x = g_app.input.move_x;
    float stick_y = g_app.input.move_y;
    bool sprint = g_app.input.sprint;
    bool close_control = (g_app.input.close_control > FS_INPUT_TRIGGER_THRESHOLD);

    const float key_x = ((fs_key(SAPP_KEYCODE_D) || fs_key(SAPP_KEYCODE_RIGHT)) ? 1.0f : 0.0f) -
                        ((fs_key(SAPP_KEYCODE_A) || fs_key(SAPP_KEYCODE_LEFT)) ? 1.0f : 0.0f);
    const float key_y = ((fs_key(SAPP_KEYCODE_W) || fs_key(SAPP_KEYCODE_UP)) ? 1.0f : 0.0f) -
                        ((fs_key(SAPP_KEYCODE_S) || fs_key(SAPP_KEYCODE_DOWN)) ? 1.0f : 0.0f);
    stick_x = ClampF(stick_x + key_x, -1.0f, 1.0f);
    stick_y = ClampF(stick_y + key_y, -1.0f, 1.0f);
    sprint = sprint || fs_key(SAPP_KEYCODE_SPACE);
    close_control = close_control || fs_key(SAPP_KEYCODE_LEFT_CONTROL);
    /* right stick / Q E T G: manual aim, rotated by the camera yaw like movement */
    float aim_x = g_app.input.aim_x;
    float aim_y = g_app.input.aim_y;
    aim_x = ClampF(aim_x + ((fs_key(SAPP_KEYCODE_E) ? 1.0f : 0.0f) -
                            (fs_key(SAPP_KEYCODE_Q) ? 1.0f : 0.0f)), -1.0f, 1.0f);
    aim_y = ClampF(aim_y + ((fs_key(SAPP_KEYCODE_T) ? 1.0f : 0.0f) -
                            (fs_key(SAPP_KEYCODE_G) ? 1.0f : 0.0f)), -1.0f, 1.0f);

    if (g_app.demo_mode) {
        /* scripted run: a slow circle so the gait can be judged hands-free, plus
           a periodic charged shot so the kick animation and the power-gauge /
           aim-indicator feedback are exercised too */
        const float orbit = (fmodf(g_app.demo_time, 6.0f) < 3.0f) ? 0.12f : 0.55f;
        stick_x = sinf(g_app.demo_time * orbit);
        stick_y = cosf(g_app.demo_time * orbit);
        close_control = (fmodf(g_app.demo_time, 6.0f) < 3.0f);   /* dribble phase: R2 */
    }

    /* camera-relative -> world intent (the camera looks along -forward) */
    const float yaw = g_app.cam.yaw;
    const HMM_Vec3 forward = HMM_V3(-sinf(yaw), 0.0f, -cosf(yaw));
    const HMM_Vec3 right = HMM_V3(cosf(yaw), 0.0f, -sinf(yaw));
    const HMM_Vec3 world = HMM_AddV3(HMM_MulV3F(forward, stick_y), HMM_MulV3F(right, stick_x));
    const HMM_Vec3 aim_world = HMM_AddV3(HMM_MulV3F(forward, aim_y),
                                          HMM_MulV3F(right, aim_x));
    cmd.aim_x = aim_world.X;
    cmd.aim_y = aim_world.Z;

    cmd.move_x = world.X;
    cmd.move_y = world.Z;
    cmd.sprint = sprint;
    cmd.close_control = close_control;
    /* kick buttons: gamepad first, then keyboard test bindings (J/K/L/I) */
    cmd.pass = g_app.input.pass || fs_key(SAPP_KEYCODE_J);
    cmd.through_ball = g_app.input.through_ball || fs_key(SAPP_KEYCODE_K);
    cmd.cross_loft = g_app.input.cross_loft || fs_key(SAPP_KEYCODE_L);
    cmd.shoot = g_app.input.shoot || fs_key(SAPP_KEYCODE_I);
    cmd.loft_modifier = (g_app.input.manual_modifier > FS_INPUT_TRIGGER_THRESHOLD) ||
                        fs_key(SAPP_KEYCODE_O);
    if (g_app.demo_mode) {
        /* 6 s cycle: 3 s of sustained dribbling (the ball is left alone, so the stride
           taps have to keep up), then a charge and a shot */
        const float phase6 = fmodf(g_app.demo_time, 6.0f);
        cmd.shoot = (phase6 > 3.0f) && (phase6 < 3.5f);
    }
    return cmd;
}

/* AGENTS.md section 7: visualise the IK foot targets, the knee poles and gaze */
static void app_queue_bot_debug(const fs_ybot_t* bot) {
    const HMM_Vec4 cyan = HMM_V4(0.25f, 0.85f, 1.00f, 1.0f);
    const HMM_Vec4 yellow = HMM_V4(1.00f, 0.85f, 0.20f, 1.0f);
    const HMM_Vec4 orange = HMM_V4(1.00f, 0.55f, 0.15f, 1.0f);
    const HMM_Vec4 red = HMM_V4(1.00f, 0.30f, 0.30f, 1.0f);

    for (int i = 0; i < 2; i++) {
        renderer_debug_marker(bot->ankle[i], 0.14f, cyan);   /* IK target */
        renderer_debug_marker(bot->knee[i], 0.10f, yellow);  /* solved joint */
        renderer_debug_line(bot->hip[i], bot->knee_pole[i], orange);
        if (bot->feet[i].swinging) {
            renderer_debug_marker(bot->feet[i].swing_to, 0.18f, red); /* foothold */
        }
    }
    renderer_debug_line(bot->head, HMM_AddV3(bot->head, HMM_MulV3F(bot->look_direction, 1.2f)),
                        HMM_V4(0.60f, 1.00f, 0.60f, 1.0f));
}

/* Milestone 4: the ball-control radius, the link to the ball and the procedural
   foot-to-ball contact point, so the dribble/trap behaviour can be inspected. */
static void app_queue_player_debug(const fs_player_t* p) {
    const HMM_Vec4 cyan = HMM_V4(0.25f, 0.85f, 1.00f, 1.0f);
    const HMM_Vec4 yellow = HMM_V4(1.00f, 0.85f, 0.20f, 1.0f);
    const HMM_Vec4 red = HMM_V4(1.00f, 0.30f, 0.30f, 1.0f);
    const HMM_Vec4 green = HMM_V4(0.35f, 1.00f, 0.45f, 1.0f);

    /* control radius ring on the turf */
    const int segments = 40;
    HMM_Vec3 prev = HMM_V3(p->ybot.position.X + FS_PLAYER_CONTROL_RADIUS, 0.0f,
                           p->ybot.position.Z);
    for (int i = 1; i <= segments; i++) {
        const float a = FS_TWO_PI * ((float)i / (float)segments);
        const HMM_Vec3 cur = HMM_V3(p->ybot.position.X + (cosf(a) * FS_PLAYER_CONTROL_RADIUS),
                                    0.0f,
                                    p->ybot.position.Z + (sinf(a) * FS_PLAYER_CONTROL_RADIUS));
        renderer_debug_line(prev, cur, cyan);
        prev = cur;
    }

    /* player -> ball link, tinted while the ball is under control */
    const HMM_Vec4 link = (p->ball != NULL) &&
                          (HMM_LenV3(HMM_SubV3(p->ball->pos, p->ybot.position)) <
                           FS_PLAYER_CONTROL_RADIUS)
                        ? green : yellow;
    if (p->ball != NULL) {
        renderer_debug_line(HMM_AddV3(p->ybot.position, HMM_V3(0.0f, 0.05f, 0.0f)),
                            p->ball->pos, link);
    }

    /* the procedural contact point while a touch is playing (stored body-relative) */
    if (p->touch_timer > 0.0f) {
        renderer_debug_marker(HMM_AddV3(p->ybot.position, p->touch_point), 0.14f, red);
    }
}

/* Milestone 5: minimalist world-space feedback -- a power-gauge ring around the
   player's feet and a ground aim indicator that fades after release. */
static void app_queue_kick_feedback(const fs_player_t* p) {
    const bool charging = (p->charge_kind != FS_KICK_NONE);
    const float fade = (p->aim_fade > 0.0f) ? (p->aim_fade / FS_PLAYER_AIM_FADE_TIME) : 0.0f;
    if (!charging && (fade <= 0.0f)) {
        return;
    }
    const HMM_Vec3 feet = HMM_AddV3(p->ybot.position, HMM_V3(0.0f, 0.01f, 0.0f));
    const HMM_Vec3 aim = p->aim;
    const float alpha = charging ? 1.0f : fade;

    /* aim indicator: length reads the power, it dims away after the kick */
    const float len = FS_PLAYER_AIM_LINE_LENGTH * (0.30f + (0.70f * p->power));
    const HMM_Vec3 tip = HMM_AddV3(feet, HMM_MulV3F(aim, len));
    const HMM_Vec4 aim_col = HMM_V4(1.0f, 0.95f, 0.35f, 0.75f * alpha);
    renderer_debug_line(feet, tip, aim_col);
    /* a few dashes along the line so it reads as a ground indicator */
    const HMM_Vec3 side = HMM_V3(-aim.Z, 0.0f, aim.X);
    for (int i = 1; i <= 5; i++) {
        const float t = (float)i / 6.0f;
        const HMM_Vec3 c = HMM_AddV3(feet, HMM_MulV3F(aim, len * t));
        renderer_debug_line(HMM_AddV3(c, HMM_MulV3F(side, -0.16f)),
                            HMM_AddV3(c, HMM_MulV3F(side, 0.16f)), aim_col);
    }

    /* power gauge: full ring in a dim tint with the charged arc drawn bright */
    if (charging) {
        const int segments = 32;
        const float radius = FS_PLAYER_POWER_RING_RADIUS;
        const float base = atan2f(aim.Z, aim.X);
        HMM_Vec3 prev = HMM_V3(feet.X + (cosf(base) * radius), feet.Y,
                               feet.Z + (sinf(base) * radius));
        for (int i = 1; i <= segments; i++) {
            const float t = (float)i / (float)segments;
            const float angle = base + (FS_TWO_PI * t);
            const HMM_Vec3 cur = HMM_V3(feet.X + (cosf(angle) * radius), feet.Y,
                                        feet.Z + (sinf(angle) * radius));
            const HMM_Vec4 col = (t <= p->power)
                               ? HMM_V4(1.00f, 0.80f, 0.20f, 0.95f)
                               : HMM_V4(0.85f, 0.85f, 0.85f, 0.22f);
            renderer_debug_line(prev, cur, col);
            prev = cur;
        }
    }
}

/* -------------------------------------------------------------------------------
   fixed-timestep simulation update (always called with FS_FIXED_DT)
   ------------------------------------------------------------------------------- */

/* Goal detection and scoring. A goal is the plane at x = +-FS_PITCH_LENGTH/2, 7.32 m
   wide and 2.44 m tall; points reward placement, which is what makes the shot
   archetypes worth choosing. */
/* Points for a ball that crossed the goal plane at (z, y): 3 for a top corner, 1 for
   any other goal, 0 for a miss. Kept separate so the rule itself can be asserted. */
static int app_goal_points(float z, float y) {
    if ((fabsf(z) >= (FS_GOAL_WIDTH * 0.5f)) || (y >= FS_GOAL_HEIGHT)) {
        return 0;
    }
    const bool high = (y > (FS_GOAL_HEIGHT * 0.6f));
    const bool wide = (fabsf(z) > (FS_GOAL_WIDTH * 0.3f));
    return (high && wide) ? 3 : 1;
}
static void app_check_goal(float dt) {
    g_app.goal_flash = fmaxf(g_app.goal_flash - dt, 0.0f);
    const float plane = FS_PITCH_LENGTH * 0.5f;
    const float x = g_app.ball.pos.X;
    const float prev = g_app.prev_ball_x;
    const bool crossed = ((prev < plane) && (x >= plane)) ||
                         ((prev > -plane) && (x <= -plane));
    if (!crossed) {
        g_app.prev_ball_x = x;
        return;
    }
    const float z = g_app.ball.pos.Z;
    const float y = g_app.ball.pos.Y;
    const bool in_mouth = (fabsf(z) < (FS_GOAL_WIDTH * 0.5f)) && (y < FS_GOAL_HEIGHT);
    if (in_mouth) {
        const bool high = (y > (FS_GOAL_HEIGHT * 0.6f));
        const bool wide = (fabsf(z) > (FS_GOAL_WIDTH * 0.3f));
        const int points = app_goal_points(z, y);
        g_app.score += points;
        snprintf(g_app.last_result, sizeof(g_app.last_result), "%s +%d",
                 (high && wide) ? "TOP CORNER" : "GOAL", points);
        g_app.goal_flash = 2.5f;
    } else {
        snprintf(g_app.last_result, sizeof(g_app.last_result), "MISS");
        g_app.goal_flash = 1.5f;
    }
    printf("[goal] %s | score %d\n", g_app.last_result, g_app.score);
    fflush(stdout);
    physics_ball_reset(&g_app.ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));   /* kick-off */
    g_app.prev_ball_x = g_app.ball.pos.X;
}
static void app_update(float dt) {
    fs_camera_t* cam = &g_app.cam;

    /* --- Milestone 2: ball physics on the fixed 120 Hz substep --- */
    physics_ball_step(&g_app.ball, &g_app.ball_params, dt);
    app_check_goal(dt);

    /* --- Milestone 3+4: procedural player + ball control --- */
    const fs_player_cmd_t cmd = app_build_command();
    player_update(&g_app.player, &cmd, dt, g_app.ball.pos);
    if (g_app.demo_mode) {
        g_app.demo_time += dt;
        /* the scripted run circles away from the centre spot, so the ball is
           placed at the player's feet at the start of each kick cycle: the
           charge, the strike and the follow-through all get exercised */
        if (fmodf(g_app.demo_time, 6.0f) < 0.05f) {
            const HMM_Vec3 front = HMM_AddV3(g_app.player.ybot.position,
                                             HMM_MulV3F(g_app.player.ybot.facing_dir, 0.45f));
            physics_ball_reset(&g_app.ball, HMM_V3(front.X, FS_BALL_RADIUS, front.Z));
        }
        /* keep the scripted demo framed behind the player (smoothly). The
           interactive camera is deliberately left alone here: it only recentres
           when the player asks for it with L1 / R, per AGENTS.md. */
        const float desired_yaw = -(g_app.player.ybot.facing_yaw + FS_HALF_PI);
        float delta = desired_yaw - cam->yaw;
        while (delta > FS_PI) {
            delta -= FS_TWO_PI;
        }
        while (delta < -FS_PI) {
            delta += FS_TWO_PI;
        }
        cam->yaw += delta * (1.0f - expf(-dt / 0.65f));
    }

    /* PES Wide / Broadcast framing: the ball carries the frame (70%) and the player
       holds the near third (30%), each with a little velocity lead so the view opens
       up ahead of a run. The ball's pull is capped, so a struck ball that leaves the
       player does not drag him out of shot. */
    const HMM_Vec3 ball_focus = HMM_AddV3(g_app.ball.pos,
                                          HMM_MulV3F(g_app.ball.vel, FS_CAM_BALL_LEAD));
    const HMM_Vec3 player_focus =
        HMM_AddV3(HMM_AddV3(g_app.player.ybot.position,
                            HMM_MulV3F(g_app.player.ybot.velocity, FS_CAM_PLAYER_LEAD)),
                  HMM_V3(0.0f, 1.05f, 0.0f));
    HMM_Vec3 pull = HMM_MulV3F(HMM_SubV3(ball_focus, player_focus), FS_CAM_BALL_WEIGHT);
    pull.Y = 0.0f;
    const float pull_len = HMM_LenV3(pull);
    if (pull_len > FS_CAM_BALL_PULL_MAX) {
        pull = HMM_MulV3F(pull, FS_CAM_BALL_PULL_MAX / pull_len);
    }
    cam->focus = HMM_AddV3(player_focus, pull);

    /* orbit, tilt and zoom */
    const float orbit_speed = 1.1f * dt;
    if (fs_key(SAPP_KEYCODE_Q)) {
        cam->yaw += orbit_speed;
    }
    if (fs_key(SAPP_KEYCODE_E)) {
        cam->yaw -= orbit_speed;
    }
    const float zoom_speed = 26.0f * dt;
    if (fs_key(SAPP_KEYCODE_Z)) {
        cam->distance -= zoom_speed;
    }
    if (fs_key(SAPP_KEYCODE_X)) {
        cam->distance += zoom_speed;
    }
    cam->distance = ClampF(cam->distance, 12.0f, 95.0f);
    const float pitch_speed = 0.55f * dt;
    if (fs_key(SAPP_KEYCODE_C)) {
        cam->pitch -= pitch_speed;
    }
    if (fs_key(SAPP_KEYCODE_V)) {
        cam->pitch += pitch_speed;
    }
    cam->pitch = ClampF(cam->pitch, DegToRad(6.0f), DegToRad(78.0f));
    if (g_app.auto_orbit) {
        cam->yaw += 0.10f * dt;
    }

    /* critically damped follow: gives the broadcast camera its weight */
    const HMM_Vec3 desired_eye = HMM_AddV3(cam->focus, fs_camera_offset(cam));
    cam->eye.X = SmoothDampF(cam->eye.X, desired_eye.X, &cam->eye_vel.X, 0.25f, dt);
    cam->eye.Y = SmoothDampF(cam->eye.Y, desired_eye.Y, &cam->eye_vel.Y, 0.25f, dt);
    cam->eye.Z = SmoothDampF(cam->eye.Z, desired_eye.Z, &cam->eye_vel.Z, 0.25f, dt);
    cam->look_at.X = SmoothDampF(cam->look_at.X, cam->focus.X, &cam->look_at_vel.X, 0.20f, dt);
    cam->look_at.Y = SmoothDampF(cam->look_at.Y, cam->focus.Y, &cam->look_at_vel.Y, 0.20f, dt);
    cam->look_at.Z = SmoothDampF(cam->look_at.Z, cam->focus.Z, &cam->look_at_vel.Z, 0.20f, dt);

    g_app.sim_steps++;
    if (g_app.debug_overlay && ((g_app.sim_steps % 240) == 0)) {
        const fs_ball_t* ball = &g_app.ball;
        printf("[cam] focus(%.1f %.1f %.1f) eye(%.1f %.1f %.1f) yaw %.1f deg pitch %.1f deg dist %.1f m\n",
               cam->focus.X, cam->focus.Y, cam->focus.Z,
               cam->eye.X, cam->eye.Y, cam->eye.Z,
               RadToDeg(cam->yaw), RadToDeg(cam->pitch), cam->distance);
        printf("[ball] pos(%.2f %.2f %.2f) vel(%.2f %.2f %.2f) |v|=%.2f omega(%.1f %.1f %.1f) |w|=%.1f bounces=%d%s\n",
               ball->pos.X, ball->pos.Y, ball->pos.Z,
               ball->vel.X, ball->vel.Y, ball->vel.Z, HMM_LenV3(ball->vel),
               ball->omega.X, ball->omega.Y, ball->omega.Z, HMM_LenV3(ball->omega),
               ball->bounce_count, ball->at_rest ? " (at rest)" : "");
        printf("[ball] distance %.2f m height %.2f speed %.2f m/s\n",
               HMM_LenV3(HMM_SubV3(g_app.ball.pos, g_app.player.ybot.position)),
               g_app.ball.pos.Y, HMM_LenV3(g_app.ball.vel));
        printf("[bot] pos(%.1f %.1f) speed %.2f m/s facing %.0f deg gait %.2f steps L%d/R%d lean %.1f deg%s\n",
               g_app.player.ybot.position.X, g_app.player.ybot.position.Z, g_app.player.ybot.speed,
               RadToDeg(g_app.player.ybot.facing_yaw), g_app.player.ybot.gait_phase,
               g_app.player.ybot.feet[0].steps_taken, g_app.player.ybot.feet[1].steps_taken,
               RadToDeg(g_app.player.ybot.lean_roll),
               g_app.input.connected ? " [gamepad]" : " [keyboard]");
        printf("[kick] %s | gauge %.2f | last: %s %.1f m/s %.1f deg (top %.0f side %.0f)\n",
               (g_app.player.charge_kind != FS_KICK_NONE) ? "charging" : "idle",
               g_app.player.power, player_kick_name(g_app.player.last_kick_kind),
               g_app.player.last_kick_speed, RadToDeg(g_app.player.last_kick_elevation),
               g_app.player.last_kick_topspin, g_app.player.last_kick_sidespin);
        fflush(stdout);
    }
}

/* -------------------------------------------------------------------------------
   debug overlay: pitch outline + centre circle as world-space lines
   ------------------------------------------------------------------------------- */

static void app_queue_debug_overlay(const fs_camera_t* cam) {
    const float hl = FS_PITCH_LENGTH * 0.5f;
    const float hw = FS_PITCH_WIDTH * 0.5f;
    const HMM_Vec4 white = HMM_V4(1.0f, 1.0f, 1.0f, 1.0f);
    const HMM_Vec4 magenta = HMM_V4(1.0f, 0.35f, 1.0f, 1.0f);

    /* origin gizmo + pitch boundary */
    renderer_debug_axes(HMM_V3(0.0f, 0.0f, 0.0f), 6.0f);
    renderer_debug_line(HMM_V3(-hl, 0.0f, -hw), HMM_V3(hl, 0.0f, -hw), white);
    renderer_debug_line(HMM_V3(hl, 0.0f, -hw), HMM_V3(hl, 0.0f, hw), white);
    renderer_debug_line(HMM_V3(hl, 0.0f, hw), HMM_V3(-hl, 0.0f, hw), white);
    renderer_debug_line(HMM_V3(-hl, 0.0f, hw), HMM_V3(-hl, 0.0f, -hw), white);

    /* centre circle polyline */
    const int segments = 48;
    HMM_Vec3 prev = HMM_V3(FS_CENTRE_CIRCLE_R, 0.0f, 0.0f);
    for (int i = 1; i <= segments; i++) {
        const float a = FS_TWO_PI * ((float)i / (float)segments);
        const HMM_Vec3 p = HMM_V3(cosf(a) * FS_CENTRE_CIRCLE_R, 0.0f, sinf(a) * FS_CENTRE_CIRCLE_R);
        renderer_debug_line(prev, p, white);
        prev = p;
    }

    /* camera framing marker */
    renderer_debug_axes(cam->focus, 3.0f);
    renderer_debug_line(cam->eye, cam->focus, magenta);
    renderer_debug_line(cam->focus, HMM_AddV3(cam->focus, HMM_V3(0.0f, 2.0f, 0.0f)), magenta);
}

/* -------------------------------------------------------------------------------
   sokol_app callbacks
   ------------------------------------------------------------------------------- */

static void app_init(void) {
    stm_setup();
    memset(&g_app, 0, sizeof(g_app));
    renderer_init();
    fs_camera_reset(&g_app.cam);
    g_app.last_time = stm_now();
    g_app.accumulator = 0.0f;

    /* Milestone 2: ball at rest on the centre spot, driven shot preselected */
    g_app.ball_params = physics_ball_default_params();
    physics_ball_reset(&g_app.ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
    g_app.preset_index = 1;
    g_app.speed_scale = 1.0f;
    g_app.spin_scale = 1.0f;

    /* Milestone 3: input bridge and the procedural player (Milestone 4: ball control) */
    fs_input_reset(&g_app.input);
    player_init(&g_app.player, app_player_spawn(), 0.35f, &g_app.ball);
    memset(&g_app.rig, 0, sizeof(g_app.rig));
    g_app.demo_mode = g_requested_demo;
    g_app.demo_time = 0.0f;
    g_app.prev_debug_button = false;
    g_app.prev_recentre_button = false;
    g_app.score = 0;
    g_app.prev_ball_x = g_app.ball.pos.X;
    g_app.goal_flash = 0.0f;
    g_app.last_result[0] = '\0';
    /* the scripted demo is a testing aid: show the debug visualisation with it
       so the gait, the IK targets and the ball trajectory are all visible */
    if (g_app.demo_mode) {
        g_app.debug_overlay = true;
    }
    app_camera_recentre();

    printf("[app] Football Simulator -- Milestone 5 (FullControl: dribble, first touch, passing, crosses, shooting)\n");
    printf("[app] fixed timestep: %.1f Hz | camera: Q/E orbit, Z/X zoom, C/V tilt, R recentre\n",
           1.0f / FS_FIXED_DT);
    printf("[app] player: WASD/arrows move, SPACE sprint, LEFT CTRL close control\n");
    printf("[app] controls: stride-synced dribble taps | double-tap SPACE to knock the ball on\n");
    printf("[app] first touch: run onto a pass | hold LEFT CTRL (R2) to trap it dead\n");
    printf("[app] kicking (hold to charge, direction = movement): J pass, K through, "
           "L cross, I shot, I+R2 finesse\n");
    printf("[app] gamepad: left stick move, R1 sprint, R2 close control, L1 recentre camera, Select debug\n");
    printf("[app] TAB debug overlay | O auto-orbit | ESC quit\n");
    printf("[app] launcher: 1-6 preset, ENTER fire at the centre spot, [ ] spin, - = power, B reset ball\n");
    printf("[app] current preset: %s%s\n", FS_BALL_PRESETS[g_app.preset_index].name,
           g_app.demo_mode ? "  (--demo: scripted run active)" : "");
    /* stdout is block-buffered when redirected; flush so a crash can't swallow
       the startup diagnostics */
    fflush(stdout);
}

static void app_frame(void) {
    const uint64_t now = stm_now();
    const float frame_dt = ClampF((float)stm_sec(stm_diff(now, g_app.last_time)), 0.0f, FS_MAX_FRAME_DT);
    g_app.last_time = now;

    /* Poll the gamepad once per rendered frame (the keyboard fallback is merged
       per simulation step in app_build_command). Polled buttons are edge
       detected here so a held button only fires once. */
    fs_input_poll(&g_app.input);
    if (g_app.input.debug_overlay != g_app.prev_debug_button) {
        g_app.prev_debug_button = g_app.input.debug_overlay;
        if (g_app.input.debug_overlay) {
            g_app.debug_overlay = !g_app.debug_overlay;
            printf("[app] debug overlay %s (Select/Share)\n", g_app.debug_overlay ? "on" : "off");
            fflush(stdout);
        }
    }
    if (g_app.input.recentre_camera != g_app.prev_recentre_button) {
        g_app.prev_recentre_button = g_app.input.recentre_camera;
        if (g_app.input.recentre_camera) {
            app_camera_recentre();
            printf("[app] camera recentred behind the player (L1)\n");
            fflush(stdout);
        }
    }

    /* The simulation advances in whole 1/120 s steps no matter what the display
       refresh rate is; the leftover time stays in the accumulator. Ball physics
       and player control (Milestones 2+) will run inside this same loop. */
    g_app.accumulator += frame_dt;
    int steps = 0;
    while ((g_app.accumulator >= FS_FIXED_DT) && (steps < FS_MAX_SUBSTEPS)) {
        app_update(FS_FIXED_DT);
        g_app.accumulator -= FS_FIXED_DT;
        steps++;
    }
    if (steps == FS_MAX_SUBSTEPS) {
        /* rather than spiralling, drop the backlog */
        g_app.accumulator = 0.0f;
    }

    const fs_camera_t* cam = &g_app.cam;
    const float width = (float)sapp_width();
    const float height = (float)sapp_height();
    const float aspect = (height > 0.0f) ? (width / height) : 1.0f;

    /* Metal clip space is [0,1]: always the _ZO projections (AGENTS.md 4.1) */
    const HMM_Mat4 view = HMM_LookAt_RH(cam->eye, cam->look_at, HMM_V3(0.0f, 1.0f, 0.0f));
    const HMM_Mat4 proj = HMM_Perspective_RH_ZO(DegToRad(cam->fov_deg), aspect, 0.1f, 600.0f);
    const HMM_Mat4 view_proj = HMM_MulM4(proj, view);

    if (g_app.debug_overlay) {
        app_queue_debug_overlay(cam);
        app_queue_ball_debug(&g_app.ball, &g_app.ball_params);
        app_queue_bot_debug(&g_app.player.ybot);
        app_queue_player_debug(&g_app.player);
    }

    /* solve the Y-Bot pose for this frame and hand it to the renderer */
    player_build_render(&g_app.player, &g_app.rig);

    /* gameplay feedback (power gauge / aim indicator) is drawn from the same line
       batch as the debug overlay, but independently of its toggle */
    app_queue_kick_feedback(&g_app.player);
    const bool show_feedback = (g_app.player.charge_kind != FS_KICK_NONE) ||
                               (g_app.player.aim_fade > 0.0f) ||
                               (g_app.player.kick_kind != FS_KICK_NONE);

    /* controls legend, bottom-left, always on (PlayStation layout, with combinations) */
    const float hud_scale = 3.0f;
    const float hud_line = 28.0f;
    const float hud_y = (float)sapp_height() - (hud_line * 5.4f);
    const HMM_Vec4 hud_ink = HMM_V4(0.95f, 0.97f, 1.0f, 1.0f);
    const char* const hud_help[5] = {
        "L STICK MOVE   R STICK AIM   R1 SPRINT   R2 CLOSE CONTROL   L2 CHIP",
        "CROSS PASS   TRIANGLE THROUGH   CIRCLE CROSS   SQUARE SHOOT",
        "SQUARE+R2 FINESSE   SQUARE+L2 CHIP   SQUARE+CROSS FAKE SHOT",
        "R1+R2 SUPER CANCEL   DOUBLE TAP R1 KNOCK ON   R2 TRAP",
        "L1 RECENTRE CAMERA   OPTIONS DEBUG   KEYBOARD J K L I",
    };
    for (int i = 0; i < 5; i++) {
        renderer_hud_text(18.0f, hud_y + (hud_line * (float)i), hud_scale, hud_help[i], hud_ink);

    /* score + result banner, top-left */
    char score_text[32];
    snprintf(score_text, sizeof(score_text), "SCORE %02d", g_app.score);
    renderer_hud_text(18.0f, 18.0f, 3.0f, score_text, hud_ink);
    if (g_app.goal_flash > 0.0f) {
        const HMM_Vec4 gold = HMM_V4(1.0f, 0.85f, 0.30f, 1.0f);
        renderer_hud_text(18.0f, 48.0f, 3.0f, g_app.last_result, gold);
    }
    }
    renderer_draw(&(fs_frame_desc_t){
        .view_proj = view_proj,
        .cam_pos = cam->eye,
        .debug_overlay = g_app.debug_overlay,
        .show_feedback = show_feedback,
        .screen_w = (float)sapp_width(),
        .screen_h = (float)sapp_height(),
        .ball = {
            .pos = g_app.ball.pos,
            .orientation = g_app.ball.orientation,
            .visible = true,
        },
        .rig = g_app.rig,
    });
}

static void app_cleanup(void) {
    renderer_shutdown();
    printf("[app] shutdown after %lld simulation steps\n", (long long)g_app.sim_steps);
}

static void app_event(const sapp_event* ev) {
    const int index = (int)ev->key_code;
    if (ev->type == SAPP_EVENTTYPE_KEY_DOWN) {
        if ((index >= 0) && (index < FS_NUM_KEYS)) {
            g_app.keys[index] = true;
        }
        if (!ev->key_repeat) {
            switch (ev->key_code) {
                case SAPP_KEYCODE_ESCAPE:
                    sapp_request_quit();
                    break;
                case SAPP_KEYCODE_TAB:
                    g_app.debug_overlay = !g_app.debug_overlay;
                    printf("[app] debug overlay %s\n", g_app.debug_overlay ? "on" : "off");
                    break;
                case SAPP_KEYCODE_R:
                    app_camera_recentre();
                    printf("[app] camera recentred behind the player\n");
                    break;
                case SAPP_KEYCODE_O:
                    g_app.auto_orbit = !g_app.auto_orbit;
                    printf("[app] camera auto-orbit %s\n", g_app.auto_orbit ? "on" : "off");
                    break;
                /* Milestone 2 ball debug launcher */
                case SAPP_KEYCODE_1:
                    app_select_preset(0);
                    break;
                case SAPP_KEYCODE_2:
                    app_select_preset(1);
                    break;
                case SAPP_KEYCODE_3:
                    app_select_preset(2);
                    break;
                case SAPP_KEYCODE_4:
                    app_select_preset(3);
                    break;
                case SAPP_KEYCODE_5:
                    app_select_preset(4);
                    break;
                case SAPP_KEYCODE_6:
                    app_select_preset(5);
                    break;
                case SAPP_KEYCODE_ENTER:
                    app_fire_launcher();
                    break;
                case SAPP_KEYCODE_B:
                    app_reset_ball();
                    break;
                case SAPP_KEYCODE_LEFT_BRACKET:
                    g_app.spin_scale = ClampF(g_app.spin_scale - 0.25f, 0.0f, 3.0f);
                    printf("[ball] spin scale x%.2f\n", g_app.spin_scale);
                    fflush(stdout);
                    break;
                case SAPP_KEYCODE_RIGHT_BRACKET:
                    g_app.spin_scale = ClampF(g_app.spin_scale + 0.25f, 0.0f, 3.0f);
                    printf("[ball] spin scale x%.2f\n", g_app.spin_scale);
                    fflush(stdout);
                    break;
                case SAPP_KEYCODE_MINUS:
                    g_app.speed_scale = ClampF(g_app.speed_scale - 0.10f, 0.20f, 1.50f);
                    printf("[ball] power scale x%.2f\n", g_app.speed_scale);
                    fflush(stdout);
                    break;
                case SAPP_KEYCODE_EQUAL:
                    g_app.speed_scale = ClampF(g_app.speed_scale + 0.10f, 0.20f, 1.50f);
                    printf("[ball] power scale x%.2f\n", g_app.speed_scale);
                    fflush(stdout);
                    break;
                default:
                    break;
            }
        }
    } else if (ev->type == SAPP_EVENTTYPE_KEY_UP) {
        if ((index >= 0) && (index < FS_NUM_KEYS)) {
            g_app.keys[index] = false;
        }
    }
}

/* --shots: the launch table for every archetype, simulated with the real ball physics,
   so the feel of each one is reviewable without running the game. */
static void app_print_shots(void) {
    const fs_ball_params_t params = physics_ball_default_params();
    const fs_kick_kind_t kinds[] = { FS_KICK_PASS, FS_KICK_THROUGH, FS_KICK_CROSS,
                                     FS_KICK_SHOT, FS_KICK_FINESSE, FS_KICK_CHIP };
    printf("%-13s %5s %10s %9s %8s %9s %8s\n", "archetype", "power", "speed", "elev",
           "apex", "at 18 m", "bounce");
    for (int k = 0; k < 6; k++) {
        const fs_kick_kind_t kind = kinds[k];
        const fs_kick_profile_t* prof = &FS_KICK_PROFILES[kind];
        for (int step = 0; step < 3; step++) {
            const float power = (float)step * 0.5f;
            const float speed = LerpF(prof->speed_min, prof->speed_max, power);
            const float elev = player_kick_elevation(kind, power);
            fs_ball_t b;
            physics_ball_reset(&b, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
            physics_ball_launch(&b, b.pos, HMM_AddV3(b.pos, HMM_V3(1.0f, 0.0f, 0.0f)),
                                speed, elev, prof->spin_top, 0.0f);
            float apex = 0.0f, at18 = -1.0f, bounce = 0.0f;
            for (int i = 0; i < 900; i++) {
                physics_ball_step(&b, &params, FS_FIXED_DT);
                apex = fmaxf(apex, b.pos.Y);
                if ((at18 < 0.0f) && (b.pos.X >= 18.0f)) {
                    at18 = b.pos.Y;
                }
                if ((b.pos.Y <= FS_BALL_RADIUS + 1e-3f) && (i > 6)) {
                    bounce = b.pos.X;
                    break;
                }
            }
            printf("%-13s %5.2f %7.1f m/s %6.1f deg %6.2f m %7.2f m %6.1f m\n",
                   prof->name, (double)power, (double)speed, (double)RadToDeg(elev),
                   (double)apex, (double)at18, (double)bounce);
        }
    }
}
sapp_desc sokol_main(int argc, char* argv[]) {
    /* Headless verification mode: runs the physics, IK and gait checks and exits
       before a window is ever created, so it is safe to use in scripts/CI. */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--selftest") == 0) {
            const int physics_failures = physics_ball_selftest();
            const int ik_failures = ik_ybot_selftest();
            /* the goal-zone rule: top corner 3, any other goal 1, miss 0 */
            const bool zones_ok = (app_goal_points(0.0f, 1.0f) == 1) &&
                                  (app_goal_points(3.0f, 2.0f) == 3) &&
                                  (app_goal_points(-3.0f, 2.2f) == 3) &&
                                  (app_goal_points(4.0f, 1.0f) == 0) &&
                                  (app_goal_points(0.0f, 2.6f) == 0);
            printf("  [%s] goal zone scoring (top corner 3, goal 1, miss 0)\n",
                   zones_ok ? " ok   " : " FAIL ");
            if (!zones_ok) {
                exit(1);
            }
            const int player_failures = player_ctrl_selftest();
            fflush(stdout);
            exit((physics_failures + ik_failures + player_failures) == 0 ? 0 : 1);
        }
        if (strcmp(argv[i], "--demo") == 0) {
            g_requested_demo = true;
        }
        if (strcmp(argv[i], "--shots") == 0) {
            app_print_shots();
            fflush(stdout);
            exit(0);
        }
        if ((strcmp(argv[i], "--help") == 0) || (strcmp(argv[i], "-h") == 0)) {
            printf("usage: football_simulator [--selftest] [--demo] [--shots]\n"
                   "  --selftest   run the headless physics/IK/gait checks and exit\n"
                   "  --demo       drive the player with a scripted run (no pad needed)\n"
                   "  --shots      print the kick archetype flight table and exit\n");
            exit(0);
        }
    }
    return (sapp_desc){
        .init_cb = app_init,
        .frame_cb = app_frame,
        .cleanup_cb = app_cleanup,
        .event_cb = app_event,
        .width = 1280,
        .height = 720,
        .sample_count = 4,
        .high_dpi = true,
        .window_title = "Football Simulator - PES 2013 FullControl prototype (Milestone 5)",
        .logger.func = fs_log,
    };
}
