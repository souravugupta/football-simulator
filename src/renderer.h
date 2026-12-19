#ifndef FS_RENDERER_H
#define FS_RENDERER_H

/*
    renderer.h -- native MSL Metal renderer: directional shadow mapping plus the
    procedural pitch (turf with mowing stripes, field markings, goal frames) and
    a lightweight world-space debug line batch.

    All geometry is generated procedurally through sokol_shape.h: there are no
    asset files anywhere in this project (AGENTS.md zero-asset mandate).

    World space (AGENTS.md section 7): right-handed, Y up, +X towards the right
    touchline, +Z towards the near touchline, pitch on the Y = 0 plane centred
    on the origin, SI units (metres).
*/

#include <stdbool.h>
#include "HandmadeMath.h"
#include "ik_ybot.h"

/* pitch dimensions in metres (FIFA standard) */
#define FS_PITCH_LENGTH   105.0f
#define FS_PITCH_WIDTH     68.0f
#define FS_GOAL_WIDTH       7.32f
#define FS_GOAL_HEIGHT      2.44f
#define FS_PENALTY_AREA_DEPTH   16.5f
#define FS_PENALTY_AREA_WIDTH   40.32f
#define FS_GOAL_AREA_DEPTH       5.5f
#define FS_GOAL_AREA_WIDTH      18.32f
#define FS_PENALTY_SPOT_DIST    11.0f
#define FS_CENTRE_CIRCLE_R       9.15f
#define FS_MARKING_WIDTH         0.12f

/* sky / clear colour (flat prototyping backdrop) */
#define FS_SKY_R 0.36f
#define FS_SKY_G 0.52f
#define FS_SKY_B 0.72f

/* the ball that should be drawn this frame */
typedef struct fs_ball_render_t {
    HMM_Vec3 pos;
    HMM_Quat orientation;
    bool     visible;
} fs_ball_render_t;

/*
    Everything the renderer needs to draw one frame. Bundling it keeps the
    signature stable as later milestones add actors (the M3 Y-Bot).
*/
typedef struct fs_frame_desc_t {
    HMM_Mat4 view_proj;         /* broadcast camera */
    HMM_Vec3 cam_pos;
    bool     debug_overlay;     /* the developer overlay (Tab / Select) */
    bool     show_feedback;     /* always-on gameplay feedback (M5: power gauge,
                                   aim indicator); drawn from the same line batch */
    float    screen_w, screen_h; /* viewport size in pixels (HUD text) */
    fs_ball_render_t ball;
    fs_rig_render_t rig;        /* the procedural Y-Bot pose for this frame */
} fs_frame_desc_t;

void renderer_init(void);
void renderer_shutdown(void);

/*
    Renders one frame: shadow pass (pitch + goals + ball), then the swapchain
    pass. Debug primitives queued with renderer_debug_*() before this call are
    uploaded, drawn when `debug_overlay` or `show_feedback` is true, and cleared
    either way (the caller queues gameplay feedback such as the power gauge
    unconditionally, so it stays visible with the overlay off).
*/
void renderer_draw(const fs_frame_desc_t* frame);

/* queue a world-space debug line (consumed by the next renderer_draw call) */
void renderer_debug_line(HMM_Vec3 a, HMM_Vec3 b, HMM_Vec4 color);

/* queue vector `vec * scale`, capped at `max_length` (physics visualisation) */
void renderer_debug_vector(HMM_Vec3 origin, HMM_Vec3 vec, float scale,
                           float max_length, HMM_Vec4 color);

/* queue a connected polyline (e.g. a predicted ball trajectory) */
void renderer_debug_polyline(const HMM_Vec3* points, int count, HMM_Vec4 color);

/* queue a small cross marker centred on `pos` */
void renderer_debug_marker(HMM_Vec3 pos, float size, HMM_Vec4 color);

/* queue HUD text in screen pixels (top-left origin); scale = pixel size of one cell */
void renderer_hud_text(float x, float y, float scale, const char* text, HMM_Vec4 color);

/* queue a 3-axis gizmo (useful for origin/aim/target visualisation) */
void renderer_debug_axes(HMM_Vec3 origin, float size);

/* number of queued debug vertices (for the HUD/debug print) */
int renderer_debug_vertex_count(void);

#endif /* FS_RENDERER_H */
