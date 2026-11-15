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
} fs_app_t;

static fs_app_t g_app;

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
   fixed-timestep simulation update (always called with FS_FIXED_DT)
   ------------------------------------------------------------------------------- */

static void app_update(float dt) {
    fs_camera_t* cam = &g_app.cam;

    /* --- Milestone 2: ball physics on the fixed 120 Hz substep --- */
    physics_ball_step(&g_app.ball, &g_app.ball_params, dt);

    const float pan_speed = 18.0f * dt;

    /* pan the framing point: W/S along the shooting axis, A/D across it */
    const HMM_Vec3 forward = HMM_V3(-sinf(cam->yaw), 0.0f, -cosf(cam->yaw));
    const HMM_Vec3 right = HMM_V3(cosf(cam->yaw), 0.0f, -sinf(cam->yaw));
    HMM_Vec3 pan = HMM_V3(0.0f, 0.0f, 0.0f);
    if (fs_key(SAPP_KEYCODE_W) || fs_key(SAPP_KEYCODE_UP)) {
        pan = HMM_AddV3(pan, forward);
    }
    if (fs_key(SAPP_KEYCODE_S) || fs_key(SAPP_KEYCODE_DOWN)) {
        pan = HMM_SubV3(pan, forward);
    }
    if (fs_key(SAPP_KEYCODE_D) || fs_key(SAPP_KEYCODE_RIGHT)) {
        pan = HMM_AddV3(pan, right);
    }
    if (fs_key(SAPP_KEYCODE_A) || fs_key(SAPP_KEYCODE_LEFT)) {
        pan = HMM_SubV3(pan, right);
    }
    cam->focus = HMM_AddV3(cam->focus, HMM_MulV3F(SafeNormV3(pan), pan_speed));
    cam->focus.X = ClampF(cam->focus.X, -75.0f, 75.0f);
    cam->focus.Z = ClampF(cam->focus.Z, -60.0f, 60.0f);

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

    printf("[app] Football Simulator -- Milestone 2 (ball physics: drag, Magnus spin, bounce, roll)\n");
    printf("[app] fixed timestep: %.1f Hz | camera: WASD/arrows, Q/E orbit, Z/X zoom, C/V tilt\n",
           1.0f / FS_FIXED_DT);
    printf("[app] R: recentre | SPACE: auto-orbit | TAB: debug overlay | ESC: quit\n");
    printf("[app] launcher: 1-6 preset, ENTER fire at the centre spot, [ ] spin, - = power, B reset ball\n");
    printf("[app] current preset: %s\n", FS_BALL_PRESETS[g_app.preset_index].name);
    /* stdout is block-buffered when redirected; flush so a crash can't swallow
       the startup diagnostics */
    fflush(stdout);
}

static void app_frame(void) {
    const uint64_t now = stm_now();
    const float frame_dt = ClampF((float)stm_sec(stm_diff(now, g_app.last_time)), 0.0f, FS_MAX_FRAME_DT);
    g_app.last_time = now;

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
    }

    renderer_draw(&(fs_frame_desc_t){
        .view_proj = view_proj,
        .cam_pos = cam->eye,
        .debug_overlay = g_app.debug_overlay,
        .ball = {
            .pos = g_app.ball.pos,
            .orientation = g_app.ball.orientation,
            .visible = true,
        },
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
                    fs_camera_reset(&g_app.cam);
                    printf("[app] camera recentred on the centre spot\n");
                    break;
                case SAPP_KEYCODE_SPACE:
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

sapp_desc sokol_main(int argc, char* argv[]) {
    /* Headless verification mode: runs the ball physics checks and exits before
       a window is ever created, so it is safe to use in scripts/CI. */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--selftest") == 0) {
            const int failures = physics_ball_selftest();
            fflush(stdout);
            exit((failures == 0) ? 0 : 1);
        }
        if ((strcmp(argv[i], "--help") == 0) || (strcmp(argv[i], "-h") == 0)) {
            printf("usage: football_simulator [--selftest]\n"
                   "  --selftest   run the headless ball physics checks and exit\n");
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
        .window_title = "Football Simulator - PES 2013 FullControl prototype (Milestone 1)",
        .logger.func = fs_log,
    };
}
