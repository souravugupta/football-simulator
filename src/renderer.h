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

void renderer_init(void);
void renderer_shutdown(void);

/*
    Renders one frame: shadow pass, then the swapchain pass with the pitch,
    markings, goals and the pending debug lines.

    `view_proj` and `cam_pos` describe the broadcast camera. Debug lines queued
    with renderer_debug_line() before this call are uploaded, drawn when
    `debug_overlay` is true, and cleared at the end of the frame regardless.
*/
void renderer_draw(const HMM_Mat4* view_proj, HMM_Vec3 cam_pos, bool debug_overlay);

/* queue a world-space debug line (consumed by the next renderer_draw call) */
void renderer_debug_line(HMM_Vec3 a, HMM_Vec3 b, HMM_Vec4 color);

/* queue a 3-axis gizmo (useful for origin/aim/target visualisation) */
void renderer_debug_axes(HMM_Vec3 origin, float size);

/* number of queued debug vertices (for the HUD/debug print) */
int renderer_debug_vertex_count(void);

#endif /* FS_RENDERER_H */
