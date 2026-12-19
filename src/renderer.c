#include "renderer.h"
#include "math_ext.h"
#include "log.h"
/* FS_BALL_RADIUS comes from the physics module: one source of truth for the
   ball size shared by the simulation and the mesh */
#include "physics_ball.h"

#include "sokol_app.h"
#include "sokol_gfx.h"
#include "sokol_glue.h"
#include "sokol_shape.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/*
    =================================================================================
    Native MSL shaders (AGENTS.md section 2.3): the source strings are handed
    straight to sg_make_shader(), so no sokol-shdc and no shader toolchain is
    required. Resource bindings match the sg_shader_desc further down:
      - vertex uniform block   -> [[buffer(0)]]
      - fragment uniform block -> [[buffer(0)]]
      - shadow depth texture   -> [[texture(0)]] as depth2d<float>
      - comparison sampler     -> [[sampler(0)]]
    Vertex inputs use [[stage_in]] + [[attribute(i)]], where `i` is the index
    into sg_pipeline_desc.layout.attrs[] (that is what sokol maps onto the
    MTLVertexDescriptor). NOTE: with SOKOL_METAL the *default* entry point name
    is "_main", therefore every entry point is named explicitly.
    =================================================================================
*/

static const char* FS_MSL_MAIN =
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "\n"
    "struct vs_params_t { float4x4 view_proj; float4x4 model; };\n"
    "\n"
    "struct fs_params_t {\n"
    "    float4x4 light_view_proj;\n"
    "    float4 light_dir;      // direction the sunlight travels (sky -> ground)\n"
    "    float4 light_color;\n"
    "    float4 cam_pos;\n"
    "    float4 material;       // x: 1 = mowing stripes, 0 = flat surface\n"
    "};\n"
    "\n"
    "struct vs_in_t {\n"
    "    float3 position [[attribute(0)]];\n"
    "    float4 normal   [[attribute(1)]];\n"
    "    float2 uv       [[attribute(2)]];\n"
    "    float4 color    [[attribute(3)]];\n"
    "};\n"
    "\n"
    "struct vs_out_t {\n"
    "    float4 position [[position]];\n"
    "    float3 world_pos;\n"
    "    float3 normal;\n"
    "    float4 color;\n"
    "    float2 uv;\n"
    "};\n"
    "\n"
    "vertex vs_out_t vs_main(vs_in_t in [[stage_in]],\n"
    "                        constant vs_params_t& vs_params [[buffer(0)]]) {\n"
    "    vs_out_t out;\n"
    "    float4 world = vs_params.model * float4(in.position, 1.0);\n"
    "    out.position = vs_params.view_proj * world;\n"
    "    out.world_pos = world.xyz;\n"
    "    out.normal = (vs_params.model * float4(in.normal.xyz, 0.0)).xyz;\n"
    "    out.color = in.color;\n"
    "    out.uv = in.uv;\n"
    "    return out;\n"
    "}\n"
    "\n"
    "fragment float4 fs_main(vs_out_t in [[stage_in]],\n"
    "                        constant fs_params_t& fs_params [[buffer(0)]],\n"
    "                        depth2d<float> shadow_map [[texture(0)]],\n"
    "                        sampler shadow_smp [[sampler(0)]]) {\n"
    "    float3 n = normalize(in.normal);\n"
    "    float3 to_light = normalize(-fs_params.light_dir.xyz);\n"
    "    float ndl = max(dot(n, to_light), 0.0);\n"
    "\n"
    "    // project into the light frustum for the shadow lookup\n"
    "    float4 light_clip = fs_params.light_view_proj * float4(in.world_pos, 1.0);\n"
    "    float3 light_ndc = light_clip.xyz / light_clip.w;\n"
    "    float2 shadow_uv = float2(light_ndc.x * 0.5 + 0.5, 0.5 - light_ndc.y * 0.5);\n"
    "\n"
    "    float visibility = 1.0;\n"
    "    bool inside = (shadow_uv.x > 0.0) && (shadow_uv.x < 1.0) &&\n"
    "                  (shadow_uv.y > 0.0) && (shadow_uv.y < 1.0) && (light_ndc.z < 1.0);\n"
    "    if (inside) {\n"
    "        const float texel = 1.0 / 2048.0;\n"
    "        const float ref_depth = light_ndc.z - 0.0006;\n"
    "        float sum = 0.0;\n"
    "        for (int y = -1; y <= 1; ++y) {\n"
    "            for (int x = -1; x <= 1; ++x) {\n"
    "                float2 offset = float2(float(x), float(y)) * texel;\n"
    "                sum += shadow_map.sample_compare(shadow_smp, shadow_uv + offset, ref_depth);\n"
    "            }\n"
    "        }\n"
    "        visibility = sum / 9.0;\n"
    "    }\n"
    "\n"
    "    // material.x: 0 = flat colour (markings/goals), 1 = turf, 2 = ball panels\n"
    "    float3 albedo = in.color.rgb;\n"
    "    if (fs_params.material.x < 0.5) {\n"
    "        albedo = in.color.rgb;\n"
    "    } else if (fs_params.material.x < 1.5) {\n"
    "        // procedural mowing stripes: 5 m bands derived from the world-space X\n"
    "        float band = floor(in.world_pos.x / 5.0);\n"
    "        albedo *= (fmod(fabs(band), 2.0) < 0.5) ? 1.0 : 0.90;\n"
    "    } else {\n"
    "        // paneled ball: a procedural black/white truncated-icosahedron stand-in\n"
    "        float2 panels = in.uv * float2(9.0, 5.0);\n"
    "        bool panel_x = fract(panels.x) > 0.5;\n"
    "        bool panel_y = fract(panels.y) > 0.5;\n"
    "        albedo = (panel_x != panel_y) ? float3(0.07) : float3(0.94);\n"
    "    }\n"
    "\n"
    "    float3 ambient = albedo * float3(0.34, 0.37, 0.42);\n"
    "    float3 direct = albedo * fs_params.light_color.rgb * ndl * visibility;\n"
    "    return float4(ambient + direct, 1.0);\n"
    "}\n";

static const char* FS_MSL_SHADOW =
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "\n"
    "struct vs_params_t { float4x4 view_proj; float4x4 model; };\n"
    "\n"
    "struct vs_in_t {\n"
    "    float3 position [[attribute(0)]];\n"
    "    float4 normal   [[attribute(1)]];\n"
    "    float2 uv       [[attribute(2)]];\n"
    "    float4 color    [[attribute(3)]];\n"
    "};\n"
    "\n"
    "struct shadow_out_t { float4 position [[position]]; };\n"
    "\n"
    "vertex shadow_out_t vs_shadow(vs_in_t in [[stage_in]],\n"
    "                              constant vs_params_t& vs_params [[buffer(0)]]) {\n"
    "    shadow_out_t out;\n"
    "    out.position = vs_params.view_proj * vs_params.model * float4(in.position, 1.0);\n"
    "    return out;\n"
    "}\n"
    "\n"
    "// Depth-only pass: sokol-gfx still requires a fragment function to exist.\n"
    "fragment void fs_shadow() {}\n";

static const char* FS_MSL_LINE =
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "\n"
    "struct vs_params_t { float4x4 view_proj; float4x4 model; };\n"
    "\n"
    "struct vs_in_t {\n"
    "    float3 position [[attribute(0)]];\n"
    "    float4 color    [[attribute(1)]];\n"
    "};\n"
    "\n"
    "struct vs_out_t {\n"
    "    float4 position [[position]];\n"
    "    float4 color;\n"
    "};\n"
    "\n"
    "vertex vs_out_t vs_line(vs_in_t in [[stage_in]],\n"
    "                        constant vs_params_t& vs_params [[buffer(0)]]) {\n"
    "    vs_out_t out;\n"
    "    out.position = vs_params.view_proj * float4(in.position, 1.0);\n"
    "    out.color = in.color;\n"
    "    return out;\n"
    "}\n"
    "\n"
    "fragment float4 fs_line(vs_out_t in [[stage_in]]) {\n"
    "    return in.color;\n"
    "}\n";

/* ================================================================================
   Uniform mirrors: the C struct layout must match the MSL declaration byte for
   byte (SG_UNIFORMLAYOUT_NATIVE). HMM_Mat4 is a column-major float4x4, which is
   exactly how MSL lays out float4x4.
   ================================================================================ */

typedef struct fs_vs_params_t {
    HMM_Mat4 view_proj;
    HMM_Mat4 model;             /* per-draw object transform (identity for the pitch) */
} fs_vs_params_t;

typedef struct fs_fs_params_t {
    HMM_Mat4 light_view_proj;
    HMM_Vec4 light_dir;
    HMM_Vec4 light_color;
    HMM_Vec4 cam_pos;
    HMM_Vec4 material;
} fs_fs_params_t;

typedef struct fs_line_vertex_t {
    float position[3];
    uint8_t color[4];
} fs_line_vertex_t;

_Static_assert(sizeof(fs_vs_params_t) == 128, "vs_params must be two float4x4 matrices");
_Static_assert(sizeof(fs_fs_params_t) == 128, "fs_params must be 64 + 4*16 bytes");
_Static_assert(sizeof(fs_line_vertex_t) == 16, "debug line vertex must be 16 bytes");
/* -------------------------------------------------------------------------------
   HUD text. A 3x5 bitmap font drawn as horizontal bars through the existing debug
   line pipeline: no texture, no new pipeline, and it keeps the zero-asset rule.
   Each glyph is 5 rows of 3 bits, stored row-major. Order: A-Z, 0-9, then - / + : .
   ------------------------------------------------------------------------------- */
#define FS_MAX_HUD_VERTS (16 * 1024)
#define FS_HUD_GLYPH_COUNT 41
static const char* const FS_HUD_GLYPHS[FS_HUD_GLYPH_COUNT] = {
    "010101111101101", "110101110101110", "011100100100011", "110101101101110",   /* A B C D */
    "111100110100111", "111100110100100", "011100101101011", "101101111101101",   /* E F G H */
    "111010010010111", "001001001101010", "101101110101101", "100100100100111",   /* I J K L */
    "101111111101101", "101111101101101", "010101101101010", "110101110100100",   /* M N O P */
    "010101101110011", "110101110101101", "011100010001110", "111010010010010",   /* Q R S T */
    "101101101101111", "101101101101010", "101101111111101", "101101010101101",   /* U V W X */
    "101101010010010", "111001010100111", "111101101101111", "010110010010111",   /* Y Z 0 1 */
    "110001010100111", "110001010001110", "101101111001001", "111100110001110",   /* 2 3 4 5 */
    "011100110101010", "111001010010010", "010101010101010", "010101011001110",   /* 6 7 8 9 */
    "000000111000000", "001001010100100", "000010111010000", "000010000010000",   /* - / + : */
    "000000000000010",                                                             /* . */
};
static const char* fs_hud_glyph(char c) {
    if ((c >= 0x61) && (c <= 0x7a)) {
        c = (char)(c - 0x20);   /* lower case folds to upper */
    }
    if ((c >= 0x41) && (c <= 0x5a)) {
        return FS_HUD_GLYPHS[c - 0x41];
    }
    if ((c >= 0x30) && (c <= 0x39)) {
        return FS_HUD_GLYPHS[26 + (c - 0x30)];
    }
    switch (c) {
        case 0x2d: return FS_HUD_GLYPHS[36];   /* - */
        case 0x2f: return FS_HUD_GLYPHS[37];   /* / */
        case 0x2b: return FS_HUD_GLYPHS[38];   /* + */
        case 0x3a: return FS_HUD_GLYPHS[39];   /* : */
        case 0x2e: return FS_HUD_GLYPHS[40];   /* . */
        default:   return NULL;                /* space, unsupported */
    }
}
static fs_line_vertex_t g_hud_lines[FS_MAX_HUD_VERTS];
static int g_hud_num_verts;

#define FS_SHADOW_SIZE      2048
#define FS_MAX_VERTICES     (16 * 1024)
#define FS_MAX_INDICES      (32 * 1024)
#define FS_MAX_DEBUG_VERTS  (8 * 1024)

/* base turf colour (the mowing stripes modulate this in the fragment shader) */
#define FS_TURF_R 0.17f
#define FS_TURF_G 0.46f
#define FS_TURF_B 0.18f

/* ------------------------------------------------------------------------------
   Y-Bot rig meshes (AGENTS.md 5.B)

   sokol_shape has no capsule primitive, so a capsule is built as a cylinder body
   plus two spherical caps merged into a single mesh with its axis along +Y. Each
   part is authored at its final dimensions, which lets the rig place limbs with
   pure rotation + translation (no non-uniform scaling, so nothing gets squashed).
   ------------------------------------------------------------------------------ */
enum {
    FS_RIG_MESH_PELVIS = 0,
    FS_RIG_MESH_CHEST,
    FS_RIG_MESH_HEAD,
    FS_RIG_MESH_UPPER_ARM,
    FS_RIG_MESH_FOREARM,
    FS_RIG_MESH_THIGH,
    FS_RIG_MESH_CALF,
    FS_RIG_MESH_FOOT,
    FS_RIG_MESH_COUNT
};

static const uint8_t FS_RIG_MESH_BY_PART[FS_RIG_PART_COUNT] = {
    FS_RIG_MESH_PELVIS,
    FS_RIG_MESH_CHEST,
    FS_RIG_MESH_HEAD,
    FS_RIG_MESH_UPPER_ARM, FS_RIG_MESH_UPPER_ARM,
    FS_RIG_MESH_FOREARM,   FS_RIG_MESH_FOREARM,
    FS_RIG_MESH_THIGH,     FS_RIG_MESH_THIGH,
    FS_RIG_MESH_CALF,      FS_RIG_MESH_CALF,
    FS_RIG_MESH_FOOT,      FS_RIG_MESH_FOOT,
};

typedef struct fs_mesh_t {
    sg_buffer vbuf;
    sg_buffer ibuf;
    sg_vertex_buffer_layout_state layout;
    sg_vertex_attr_state attrs[4];
    int base_element;
    int num_elements;
    const char* label;
} fs_mesh_t;
static struct {
    sg_shader shd_main;
    sg_shader shd_shadow;
    sg_shader shd_line;
    sg_pipeline pip_main;
    sg_pipeline pip_shadow;
    sg_pipeline pip_line;
    sg_image shadow_img;
    sg_view shadow_dsv;
    sg_view shadow_tex;
    sg_sampler shadow_smp;
    sg_buffer line_vbuf;
    sg_buffer hud_vbuf;
    fs_mesh_t turf;
    fs_mesh_t props;
    fs_mesh_t ball;
    fs_mesh_t contact_disc;     /* contact patch under each planted foot */
    fs_mesh_t rig_meshes[FS_RIG_MESH_COUNT];
    sg_pixel_format color_format;
    sg_pixel_format depth_format;
    int sample_count;
    bool valid;
} g_r;

static HMM_Vec3 g_light_dir;            /* normalized, points sky -> ground */
static HMM_Vec4 g_light_color;
static HMM_Mat4 g_light_view_proj;

static fs_line_vertex_t g_debug_lines[FS_MAX_DEBUG_VERTS];
static int g_debug_num_verts;

/* Scratch memory reused by every mesh build. sokol copies vertex/index data at
   sg_make_buffer() time, so a single pool can back all procedural meshes. */
static uint8_t g_vertex_pool[FS_MAX_VERTICES * SSHAPE_MAX_VERTEX_SIZE];
static uint16_t g_index_pool[FS_MAX_INDICES];

/* planar marking geometry constants: the markings sit just above the turf to
   avoid z-fighting, and are thin boxes rather than lines so they stay crisp
   under any camera angle */
#define FS_MARKING_Y       0.004f
#define FS_MARKING_HEIGHT  0.008f

/* colour helpers ------------------------------------------------------------------ */
#define FS_COLOR_WHITE   sshape_color_4f(1.0f, 1.0f, 1.0f, 1.0f)
#define FS_COLOR_TURF    sshape_color_4f(FS_TURF_R, FS_TURF_G, FS_TURF_B, 1.0f)

/* shape building helpers ---------------------------------------------------------- */

static sshape_state_t fs_begin_shape(void) {
    return (sshape_state_t){
        .vertices.buffer = SSHAPE_RANGE(g_vertex_pool),
        .indices.buffer = SSHAPE_RANGE(g_index_pool),
    };
}

/* sokol_shape reports ranges relative to the last non-merged shape, so the index
   range of a complete mesh is simply "everything written into the pool". */
static fs_mesh_t fs_create_mesh(const sshape_state_t* st, const char* label) {
    fs_mesh_t m;
    memset(&m, 0, sizeof(m));
    sg_buffer_desc vbd = sshape_vertex_buffer_desc(st);
    vbd.label = label;
    m.vbuf = sg_make_buffer(&vbd);
    sg_buffer_desc ibd = sshape_index_buffer_desc(st);
    ibd.label = label;
    m.ibuf = sg_make_buffer(&ibd);
    m.layout = sshape_vertex_buffer_layout_state(st);
    m.attrs[0] = sshape_position_vertex_attr_state(st);
    m.attrs[1] = sshape_normal_vertex_attr_state(st);
    m.attrs[2] = sshape_texcoord_vertex_attr_state(st);
    m.attrs[3] = sshape_color_vertex_attr_state(st);
    for (int i = 0; i < 4; i++) {
        m.attrs[i].buffer_index = 0;
    }
    m.base_element = 0;
    m.num_elements = (int)(st->indices.data_size / sizeof(uint16_t));
    m.label = label;
    return m;
}

/* a thin white box lying flat on the grass: the universal building block of the
   procedural field markings (AGENTS.md: crisp markings, no textures) */
static void fs_add_flat_box(sshape_state_t* st, HMM_Vec3 centre, float size_x, float size_z,
                            float yaw, uint32_t color) {
    const HMM_Mat4 rot = HMM_Rotate_RH(yaw, HMM_V3(0.0f, 1.0f, 0.0f));
    const HMM_Mat4 transform = HMM_MulM4(HMM_Translate(centre), rot);
    sshape_build_box(st, &(sshape_box_t){
        .width = size_x,
        .height = FS_MARKING_HEIGHT,
        .depth = size_z,
        .color = color,
        .merge = true,
        .transform = SshapeMat4FromHMM(transform),
    });
}

static void fs_add_cylinder(sshape_state_t* st, HMM_Vec3 centre, float radius, float height,
                            HMM_Mat4 rot, uint32_t color) {
    const HMM_Mat4 transform = HMM_MulM4(HMM_Translate(centre), rot);
    sshape_build_cylinder(st, &(sshape_cylinder_t){
        .radius = radius,
        .height = height,
        .slices = 16,
        .stacks = 1,
        .color = color,
        .merge = true,
        .transform = SshapeMat4FromHMM(transform),
    });
}

/* Arc/circle out of chained short boxes. `angle` is measured in the XZ plane with
   the usual (x = cos, z = sin) convention. */
static void fs_add_arc(sshape_state_t* st, HMM_Vec3 centre, float radius,
                       float start_angle, float sweep, int segments, uint32_t color) {
    const float step = sweep / (float)segments;
    const float segment_length = 2.0f * radius * sinf(0.5f * fabsf(step));
    for (int i = 0; i < segments; i++) {
        const float t_mid = start_angle + step * ((float)i + 0.5f);
        const HMM_Vec3 p = HMM_V3(centre.X + cosf(t_mid) * radius,
                                  centre.Y,
                                  centre.Z + sinf(t_mid) * radius);
        /* the box's local +X has to follow the circle tangent (-sin, cos):
           Rotate_RH(a, +Y) maps +X onto (cos a, -sin a), hence a = -(theta + 90deg) */
        fs_add_flat_box(st, p, segment_length, FS_MARKING_WIDTH, -(t_mid + FS_HALF_PI), color);
    }
}


/* ================================================================================
   Procedural pitch: turf, markings, goal frames
   ================================================================================ */

static fs_mesh_t fs_build_turf(void) {
    sshape_state_t st = fs_begin_shape();
    sshape_build_plane(&st, &(sshape_plane_t){
        .width = FS_PITCH_LENGTH,
        .depth = FS_PITCH_WIDTH,
        .tiles = 1,
        .color = FS_COLOR_TURF,
        .merge = true,
        .transform = SshapeMat4FromHMM(HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f))),
    });
    assert(st.valid);
    return fs_create_mesh(&st, "mesh-turf");
}

/* Draws one penalty/goal box: the front line plus the two side lines. */
static void fs_build_box_marking(sshape_state_t* st, float sign, float area_depth, float area_width) {
    const float goal_line_x = sign * (FS_PITCH_LENGTH * 0.5f);
    const float front_x = goal_line_x - sign * area_depth;
    const float half_w = area_width * 0.5f;
    const float side_centre_x = goal_line_x - sign * (area_depth * 0.5f);
    fs_add_flat_box(st, HMM_V3(front_x, FS_MARKING_Y, 0.0f), FS_MARKING_WIDTH, area_width, 0.0f, FS_COLOR_WHITE);
    fs_add_flat_box(st, HMM_V3(side_centre_x, FS_MARKING_Y, half_w), area_depth, FS_MARKING_WIDTH, 0.0f, FS_COLOR_WHITE);
    fs_add_flat_box(st, HMM_V3(side_centre_x, FS_MARKING_Y, -half_w), area_depth, FS_MARKING_WIDTH, 0.0f, FS_COLOR_WHITE);
}

/* Posts, crossbar and the rear net-frame rails of one goal. */
static void fs_build_goal_frame(sshape_state_t* st, float sign) {
    const float goal_line_x = sign * (FS_PITCH_LENGTH * 0.5f);
    const float back_x = goal_line_x - sign * 2.0f;
    const float half_goal = FS_GOAL_WIDTH * 0.5f;
    const float post_r = 0.06f;
    const float post_h = FS_GOAL_HEIGHT;
    const HMM_Mat4 upright = HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f));
    /* rotate the local +Y cylinder axis onto world +Z (crossbar) and +X (rails) */
    const HMM_Mat4 along_z = HMM_Rotate_RH(FS_HALF_PI, HMM_V3(1.0f, 0.0f, 0.0f));
    const HMM_Mat4 along_x = HMM_Rotate_RH(FS_HALF_PI, HMM_V3(0.0f, 0.0f, 1.0f));

    fs_add_cylinder(st, HMM_V3(goal_line_x, post_h * 0.5f, half_goal), post_r, post_h, upright, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3(goal_line_x, post_h * 0.5f, -half_goal), post_r, post_h, upright, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3(goal_line_x, post_h, 0.0f), post_r, FS_GOAL_WIDTH + post_r * 2.0f, along_z, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3(back_x, post_h * 0.5f, half_goal), post_r * 0.8f, post_h, upright, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3(back_x, post_h * 0.5f, -half_goal), post_r * 0.8f, post_h, upright, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3(back_x, post_h, 0.0f), post_r * 0.8f, FS_GOAL_WIDTH, along_z, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3((goal_line_x + back_x) * 0.5f, post_h, half_goal), post_r * 0.8f, 2.0f, along_x, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3((goal_line_x + back_x) * 0.5f, post_h, -half_goal), post_r * 0.8f, 2.0f, along_x, FS_COLOR_WHITE);
    fs_add_cylinder(st, HMM_V3(back_x, post_r * 1.6f, 0.0f), post_r * 0.6f, FS_GOAL_WIDTH, along_z, FS_COLOR_WHITE);
}


static fs_mesh_t fs_build_markings_and_goals(void) {
    sshape_state_t st = fs_begin_shape();
    const float half_len = FS_PITCH_LENGTH * 0.5f;
    const float half_wid = FS_PITCH_WIDTH * 0.5f;

    /* touchlines (along X) and goal lines (along Z) */
    fs_add_flat_box(&st, HMM_V3(0.0f, FS_MARKING_Y, half_wid), FS_PITCH_LENGTH, FS_MARKING_WIDTH, 0.0f, FS_COLOR_WHITE);
    fs_add_flat_box(&st, HMM_V3(0.0f, FS_MARKING_Y, -half_wid), FS_PITCH_LENGTH, FS_MARKING_WIDTH, 0.0f, FS_COLOR_WHITE);
    fs_add_flat_box(&st, HMM_V3(half_len, FS_MARKING_Y, 0.0f), FS_MARKING_WIDTH, FS_PITCH_WIDTH, 0.0f, FS_COLOR_WHITE);
    fs_add_flat_box(&st, HMM_V3(-half_len, FS_MARKING_Y, 0.0f), FS_MARKING_WIDTH, FS_PITCH_WIDTH, 0.0f, FS_COLOR_WHITE);

    /* halfway line, centre circle and centre spot */
    fs_add_flat_box(&st, HMM_V3(0.0f, FS_MARKING_Y, 0.0f), FS_MARKING_WIDTH, FS_PITCH_WIDTH, 0.0f, FS_COLOR_WHITE);
    fs_add_arc(&st, HMM_V3(0.0f, FS_MARKING_Y, 0.0f), FS_CENTRE_CIRCLE_R, 0.0f, FS_TWO_PI, 64, FS_COLOR_WHITE);
    fs_add_flat_box(&st, HMM_V3(0.0f, FS_MARKING_Y, 0.0f), 0.22f, 0.22f, 0.0f, FS_COLOR_WHITE);

    for (int side = 0; side < 2; side++) {
        const float sign = (side == 0) ? 1.0f : -1.0f;
        fs_build_box_marking(&st, sign, FS_PENALTY_AREA_DEPTH, FS_PENALTY_AREA_WIDTH);
        fs_build_box_marking(&st, sign, FS_GOAL_AREA_DEPTH, FS_GOAL_AREA_WIDTH);

        /* penalty spot, plus the penalty arc: only the part of the circle that
           lies outside the penalty area is drawn. The arc is centred on the
           goal-side direction and is cut where it meets the area's front line. */
        const float spot_x = sign * (half_len - FS_PENALTY_SPOT_DIST);
        const float front_x = sign * (half_len - FS_PENALTY_AREA_DEPTH);
        fs_add_flat_box(&st, HMM_V3(spot_x, FS_MARKING_Y, 0.0f), 0.22f, 0.22f, 0.0f, FS_COLOR_WHITE);
        const float cos_limit = ClampF((front_x - spot_x) / (sign * FS_CENTRE_CIRCLE_R), -1.0f, 1.0f);
        const float half_arc = FS_PI - acosf(cos_limit);
        const float centre_angle = (sign > 0.0f) ? FS_PI : 0.0f;
        fs_add_arc(&st, HMM_V3(spot_x, FS_MARKING_Y, 0.0f), FS_CENTRE_CIRCLE_R,
                   centre_angle - half_arc, half_arc * 2.0f, 24, FS_COLOR_WHITE);

        fs_build_goal_frame(&st, sign);
    }

    /* corner arcs: a quarter circle at every corner, opening into the pitch.
       The start angle is chosen per corner so the sweep stays inside the field:
       ( +x,+z ) -> 180..270, ( +x,-z ) ->  90..180,
       ( -x,-z ) ->   0.. 90, ( -x,+z ) -> 270..360 */
    const float corner_angle[4] = { FS_PI, FS_HALF_PI, 0.0f, FS_PI * 1.5f };
    const float corner_x[4] = { half_len, half_len, -half_len, -half_len };
    const float corner_z[4] = { half_wid, -half_wid, -half_wid, half_wid };
    for (int i = 0; i < 4; i++) {
        fs_add_arc(&st, HMM_V3(corner_x[i], FS_MARKING_Y, corner_z[i]), 1.0f,
                   corner_angle[i], FS_HALF_PI, 10, FS_COLOR_WHITE);
    }

    assert(st.valid);
    return fs_create_mesh(&st, "mesh-pitch-props");
}

/* The ball is its own mesh so it can be drawn with a per-frame model matrix.
   Its black/white panels come from the procedural shader mode, not a texture. */
static fs_mesh_t fs_build_ball(void) {
    sshape_state_t st = fs_begin_shape();
    sshape_build_sphere(&st, &(sshape_sphere_t){
        .radius = FS_BALL_RADIUS,
        .slices = 20,
        .stacks = 12,
        .color = FS_COLOR_WHITE,
        .merge = true,
        .transform = SshapeMat4FromHMM(HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f))),
    });
    assert(st.valid);
    return fs_create_mesh(&st, "mesh-ball");
}

/* A thin dark disc laid on the turf under a planted foot: the contact patch of the
   boot. It is opaque and drawn with the pitch pipeline, so it needs no new pipeline
   and no blending -- the vertex colour is just a darker shade of the turf. It reads
   as ground contact and hides any residual gap under the drawn sole. */
static fs_mesh_t fs_build_contact_disc(void) {
    sshape_state_t st = fs_begin_shape();
    sshape_build_cylinder(&st, &(sshape_cylinder_t){
        .radius = 0.17f,
        .height = 0.002f,
        .slices = 20,
        .stacks = 1,
        .color = sshape_color_4f(FS_TURF_R * 0.70f, FS_TURF_G * 0.78f, FS_TURF_B * 0.70f, 1.0f),
        .merge = true,
        .transform = SshapeMat4FromHMM(HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f))),
    });
    assert(st.valid);
    return fs_create_mesh(&st, "mesh-contact-disc");
}

/* capsule: cylinder body + two spherical caps, axis along +Y, centred on origin */
static fs_mesh_t fs_build_capsule_mesh(float radius, float length, uint32_t color,
                                       const char* label) {
    const float half = length * 0.5f;
    const HMM_Mat4 identity = HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f));
    sshape_state_t st = fs_begin_shape();
    sshape_build_cylinder(&st, &(sshape_cylinder_t){
        .radius = radius,
        .height = length,
        .slices = 14,
        .stacks = 1,
        .color = color,
        .merge = true,
        .transform = SshapeMat4FromHMM(identity),
    });
    for (int cap = 0; cap < 2; cap++) {
        sshape_build_sphere(&st, &(sshape_sphere_t){
            .radius = radius,
            .slices = 14,
            .stacks = 8,
            .color = color,
            .merge = true,
            .transform = SshapeMat4FromHMM(HMM_Translate(HMM_V3(0.0f,
                                                                (cap == 0) ? half : -half,
                                                                0.0f))),
        });
    }
    assert(st.valid);
    return fs_create_mesh(&st, label);
}

static fs_mesh_t fs_build_sphere_mesh(float radius, uint32_t color, const char* label) {
    sshape_state_t st = fs_begin_shape();
    sshape_build_sphere(&st, &(sshape_sphere_t){
        .radius = radius,
        .slices = 16,
        .stacks = 12,
        .color = color,
        .merge = true,
        .transform = SshapeMat4FromHMM(HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f))),
    });
    assert(st.valid);
    return fs_create_mesh(&st, label);
}


/* ================================================================================
   GPU resource creation
   ================================================================================ */

static void fs_setup_sunlight(void) {
    /* fixed directional sunlight; the shadow frustum is an ortho box large enough
       to contain the whole 105 x 68 m pitch including its diagonal */
    g_light_dir = SafeNormV3(HMM_V3(-0.42f, -0.78f, -0.46f));
    g_light_color = HMM_V4(1.0f, 0.97f, 0.90f, 1.0f);

    const HMM_Vec3 focus = HMM_V3(0.0f, 0.0f, 0.0f);
    const HMM_Vec3 eye = HMM_SubV3(focus, HMM_MulV3F(g_light_dir, 90.0f));
    const HMM_Mat4 view = HMM_LookAt_RH(eye, focus, HMM_V3(0.0f, 1.0f, 0.0f));
    /* Metal clip space is [0,1] -> always the _ZO projection (AGENTS.md 4.1) */
    const HMM_Mat4 proj = HMM_Orthographic_RH_ZO(-70.0f, 70.0f, -70.0f, 70.0f, 20.0f, 160.0f);
    g_light_view_proj = HMM_MulM4(proj, view);
}

static void fs_create_shaders(void) {
    g_r.shd_main = sg_make_shader(&(sg_shader_desc){
        .vertex_func = { .source = FS_MSL_MAIN, .entry = "vs_main" },
        .fragment_func = { .source = FS_MSL_MAIN, .entry = "fs_main" },
        .attrs = {
            [0] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [1] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [2] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [3] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
        },
        .uniform_blocks = {
            [0] = { .stage = SG_SHADERSTAGE_VERTEX, .size = sizeof(fs_vs_params_t), .msl_buffer_n = 0 },
            [1] = { .stage = SG_SHADERSTAGE_FRAGMENT, .size = sizeof(fs_fs_params_t), .msl_buffer_n = 0 },
        },
        .views = {
            [0] = { .texture = { .stage = SG_SHADERSTAGE_FRAGMENT, .image_type = SG_IMAGETYPE_2D,
                                 .sample_type = SG_IMAGESAMPLETYPE_DEPTH, .msl_texture_n = 0 } },
        },
        .samplers = {
            [0] = { .stage = SG_SHADERSTAGE_FRAGMENT, .sampler_type = SG_SAMPLERTYPE_COMPARISON,
                    .msl_sampler_n = 0 },
        },
        .texture_sampler_pairs = {
            [0] = { .stage = SG_SHADERSTAGE_FRAGMENT, .view_slot = 0, .sampler_slot = 0 },
        },
        .label = "shader-pitch",
    });

    g_r.shd_shadow = sg_make_shader(&(sg_shader_desc){
        .vertex_func = { .source = FS_MSL_SHADOW, .entry = "vs_shadow" },
        .fragment_func = { .source = FS_MSL_SHADOW, .entry = "fs_shadow" },
        .attrs = {
            [0] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [1] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [2] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [3] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
        },
        .uniform_blocks = {
            [0] = { .stage = SG_SHADERSTAGE_VERTEX, .size = sizeof(fs_vs_params_t), .msl_buffer_n = 0 },
        },
        .label = "shader-shadow",
    });

    g_r.shd_line = sg_make_shader(&(sg_shader_desc){
        .vertex_func = { .source = FS_MSL_LINE, .entry = "vs_line" },
        .fragment_func = { .source = FS_MSL_LINE, .entry = "fs_line" },
        .attrs = {
            [0] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
            [1] = { .base_type = SG_SHADERATTRBASETYPE_FLOAT },
        },
        .uniform_blocks = {
            [0] = { .stage = SG_SHADERSTAGE_VERTEX, .size = sizeof(fs_vs_params_t), .msl_buffer_n = 0 },
        },
        .label = "shader-debug-line",
    });
}

static void fs_apply_mesh_layout(sg_pipeline_desc* pd, const fs_mesh_t* mesh) {
    pd->layout.buffers[0].stride = mesh->layout.stride;
    for (int i = 0; i < 4; i++) {
        pd->layout.attrs[i] = mesh->attrs[i];
    }
}

static void fs_draw_mesh(const fs_mesh_t* mesh) {
    sg_apply_bindings(&(sg_bindings){
        .vertex_buffers[0] = mesh->vbuf,
        .index_buffer = mesh->ibuf,
    });
    sg_draw(mesh->base_element, mesh->num_elements, 1);
}

/*
    Draws the Y-Bot rig: one draw call per part, sharing the pitch pipeline and
    its shadow-map bindings. `lit` selects the main pass (shadow texture + the
    fragment uniform block) or the depth-only shadow pass (vertex block only).
*/
static void fs_draw_rig(const fs_rig_render_t* rig, bool lit,
                        fs_vs_params_t* vs_params, fs_fs_params_t* fs_params) {
    for (int i = 0; i < rig->count; i++) {
        const fs_rig_part_instance_t* instance = &rig->parts[i];
        const fs_mesh_t* mesh = &g_r.rig_meshes[FS_RIG_MESH_BY_PART[instance->part]];
        vs_params->model = instance->model;
        if (lit) {
            sg_apply_bindings(&(sg_bindings){
                .vertex_buffers[0] = mesh->vbuf,
                .index_buffer = mesh->ibuf,
                .views[0] = g_r.shadow_tex,
                .samplers[0] = g_r.shadow_smp,
            });
            fs_params->material = HMM_V4(0.0f, 0.0f, 0.0f, 0.0f); /* flat vertex colour */
            sg_apply_uniforms(1, &(sg_range){ fs_params, sizeof(*fs_params) });
        } else {
            sg_apply_bindings(&(sg_bindings){
                .vertex_buffers[0] = mesh->vbuf,
                .index_buffer = mesh->ibuf,
            });
        }
        sg_apply_uniforms(0, &(sg_range){ vs_params, sizeof(*vs_params) });
        sg_draw(mesh->base_element, mesh->num_elements, 1);
    }
}

/* ================================================================================
   Public renderer API
   ================================================================================ */

void renderer_init(void) {
    /* the sokol environment exposes the swapchain's default formats, which the
       pipelines must match exactly (colours + depth are resolved separately
       for the swapchain pass and the offscreen shadow pass) */
    const sg_environment env = sglue_environment();
    g_r.color_format = env.defaults.color_format;
    g_r.depth_format = env.defaults.depth_format;
    g_r.sample_count = env.defaults.sample_count;

    sg_setup(&(sg_desc){
        .environment = env,
        .logger.func = fs_log,
    });

    fs_setup_sunlight();
    fs_create_shaders();

    g_r.turf = fs_build_turf();
    g_r.props = fs_build_markings_and_goals();
    g_r.ball = fs_build_ball();
    g_r.contact_disc = fs_build_contact_disc();

    /* Y-Bot rig meshes: shirt / shorts / skin / boots are baked into the vertex
       colours, which lets every part be drawn with the flat material mode */
    const uint32_t shirt = sshape_color_4f(0.78f, 0.13f, 0.15f, 1.0f);
    const uint32_t shorts = sshape_color_4f(0.92f, 0.92f, 0.94f, 1.0f);
    const uint32_t skin = sshape_color_4f(0.80f, 0.60f, 0.46f, 1.0f);
    const uint32_t boots = sshape_color_4f(0.07f, 0.07f, 0.10f, 1.0f);
    g_r.rig_meshes[FS_RIG_MESH_PELVIS] = fs_build_sphere_mesh(FS_YBOT_PELVIS_RADIUS, shorts,
                                                              "mesh-rig-pelvis");
    g_r.rig_meshes[FS_RIG_MESH_CHEST] = fs_build_capsule_mesh(FS_YBOT_CHEST_RADIUS,
                                                              FS_YBOT_CHEST_LENGTH, shirt,
                                                              "mesh-rig-chest");
    g_r.rig_meshes[FS_RIG_MESH_HEAD] = fs_build_sphere_mesh(FS_YBOT_HEAD_RADIUS, skin,
                                                            "mesh-rig-head");
    g_r.rig_meshes[FS_RIG_MESH_UPPER_ARM] = fs_build_capsule_mesh(FS_YBOT_UPPER_ARM_RADIUS,
                                                                  FS_YBOT_UPPER_ARM_LENGTH, shirt,
                                                                  "mesh-rig-upper-arm");
    g_r.rig_meshes[FS_RIG_MESH_FOREARM] = fs_build_capsule_mesh(FS_YBOT_FOREARM_RADIUS,
                                                                FS_YBOT_FOREARM_LENGTH, skin,
                                                                "mesh-rig-forearm");
    g_r.rig_meshes[FS_RIG_MESH_THIGH] = fs_build_capsule_mesh(FS_YBOT_THIGH_RADIUS,
                                                              FS_YBOT_THIGH_LENGTH, shorts,
                                                              "mesh-rig-thigh");
    g_r.rig_meshes[FS_RIG_MESH_CALF] = fs_build_capsule_mesh(FS_YBOT_CALF_RADIUS,
                                                             FS_YBOT_CALF_LENGTH, skin,
                                                             "mesh-rig-calf");
    g_r.rig_meshes[FS_RIG_MESH_FOOT] = fs_build_capsule_mesh(FS_YBOT_FOOT_RADIUS,
                                                             FS_YBOT_FOOT_LENGTH, boots,
                                                             "mesh-rig-foot");

    /* shadow map: a single-sample depth image plus its attachment- and texture
       views (this sokol revision binds *views*, not images) */
    g_r.shadow_img = sg_make_image(&(sg_image_desc){
        .width = FS_SHADOW_SIZE,
        .height = FS_SHADOW_SIZE,
        .usage.depth_stencil_attachment = true,
        .pixel_format = SG_PIXELFORMAT_DEPTH,
        .sample_count = 1,
        .label = "shadow-map",
    });
    g_r.shadow_dsv = sg_make_view(&(sg_view_desc){
        .depth_stencil_attachment = { .image = g_r.shadow_img, .mip_level = 0, .slice = 0 },
        .label = "shadow-dsv",
    });
    g_r.shadow_tex = sg_make_view(&(sg_view_desc){
        .texture = { .image = g_r.shadow_img },
        .label = "shadow-tex",
    });
    /* sokol requires a DEPTH-typed view to be paired with a comparison sampler */
    g_r.shadow_smp = sg_make_sampler(&(sg_sampler_desc){
        .min_filter = SG_FILTER_LINEAR,
        .mag_filter = SG_FILTER_LINEAR,
        .wrap_u = SG_WRAP_CLAMP_TO_EDGE,
        .wrap_v = SG_WRAP_CLAMP_TO_EDGE,
        .compare = SG_COMPAREFUNC_LESS_EQUAL,
        .label = "shadow-smp",
    });

    /* main (lit) pipeline */
    sg_pipeline_desc pip = {
        .shader = g_r.shd_main,
        .depth = {
            .pixel_format = g_r.depth_format,
            .compare = SG_COMPAREFUNC_LESS_EQUAL,
            .write_enabled = true,
        },
        .color_count = 1,
        .colors[0].pixel_format = g_r.color_format,
        .primitive_type = SG_PRIMITIVETYPE_TRIANGLES,
        .index_type = SG_INDEXTYPE_UINT16,
        /* the procedural meshes are closed solids, so culling is only a
           performance concern; leaving it off keeps the winding convention of
           sokol_shape.h free to change without breaking the pitch */
        .cull_mode = SG_CULLMODE_NONE,
        .sample_count = g_r.sample_count,
        .label = "pipeline-pitch",
    };
    fs_apply_mesh_layout(&pip, &g_r.turf);
    g_r.pip_main = sg_make_pipeline(&pip);

    /* depth-only shadow pipeline: no colour attachment, slope-scaled bias.
       NOTE: this sokol revision forces sg_pipeline_desc.color_count to 1 unless
       colors[0].pixel_format is explicitly SG_PIXELFORMAT_NONE, which is how a
       depth-only pipeline is declared (the value 0 means "default-init"). */
    sg_pipeline_desc shadow_pip = {
        .shader = g_r.shd_shadow,
        .depth = {
            .pixel_format = SG_PIXELFORMAT_DEPTH,
            .compare = SG_COMPAREFUNC_LESS_EQUAL,
            .write_enabled = true,
            .bias = 0.0f,
            .bias_slope_scale = 1.75f,
            .bias_clamp = 0.0f,
        },
        .color_count = 0,
        .primitive_type = SG_PRIMITIVETYPE_TRIANGLES,
        .index_type = SG_INDEXTYPE_UINT16,
        .cull_mode = SG_CULLMODE_NONE,
        .sample_count = 1,
        .label = "pipeline-shadow",
    };
    shadow_pip.colors[0].pixel_format = SG_PIXELFORMAT_NONE;
    fs_apply_mesh_layout(&shadow_pip, &g_r.turf);
    g_r.pip_shadow = sg_make_pipeline(&shadow_pip);

    /* debug line pipeline: unlit, no depth writes, no index buffer.
       Alpha blending is enabled so gameplay feedback (the M5 power gauge and aim
       indicator) can fade out; the developer overlay uses opaque colours. */
    sg_pipeline_desc line_pip = {
        .shader = g_r.shd_line,
        .depth = {
            .pixel_format = g_r.depth_format,
            .compare = SG_COMPAREFUNC_LESS_EQUAL,
            .write_enabled = false,
        },
        .color_count = 1,
        .colors[0].pixel_format = g_r.color_format,
        .colors[0].blend = {
            .enabled = true,
            .src_factor_rgb = SG_BLENDFACTOR_SRC_ALPHA,
            .dst_factor_rgb = SG_BLENDFACTOR_ONE_MINUS_SRC_ALPHA,
            .op_rgb = SG_BLENDOP_ADD,
            .src_factor_alpha = SG_BLENDFACTOR_ONE,
            .dst_factor_alpha = SG_BLENDFACTOR_ZERO,
            .op_alpha = SG_BLENDOP_ADD,
        },
        .primitive_type = SG_PRIMITIVETYPE_LINES,
        .index_type = SG_INDEXTYPE_NONE,
        .sample_count = g_r.sample_count,
        .label = "pipeline-feedback-line",
    };
    line_pip.layout.buffers[0].stride = (int)sizeof(fs_line_vertex_t);
    line_pip.layout.attrs[0] = (sg_vertex_attr_state){ .buffer_index = 0, .offset = 0, .format = SG_VERTEXFORMAT_FLOAT3 };
    line_pip.layout.attrs[1] = (sg_vertex_attr_state){ .buffer_index = 0, .offset = 12, .format = SG_VERTEXFORMAT_UBYTE4N };
    g_r.pip_line = sg_make_pipeline(&line_pip);

    /* debug line vertex buffer: written with sg_write_buffer_transient() once
       per frame, so it only needs a fixed maximum size */
    g_r.line_vbuf = sg_make_buffer(&(sg_buffer_desc){
        .usage = { .vertex_buffer = true, .write_transient = true },
        .size = sizeof(g_debug_lines),
        .label = "debug-line-vertices",
    });
    g_r.hud_vbuf = sg_make_buffer(&(sg_buffer_desc){
        .usage = { .vertex_buffer = true, .write_transient = true },
        .size = sizeof(g_hud_lines),
        .label = "hud-line-vertices",
    });
    g_hud_num_verts = 0;

    g_debug_num_verts = 0;
    g_r.valid = true;

    printf("[renderer] backend: %s | %d MSAA samples | shadow map: %dx%d\n",
           sg_query_backend() == SG_BACKEND_METAL_MACOS ? "metal-macos" : "other",
           g_r.sample_count, FS_SHADOW_SIZE, FS_SHADOW_SIZE);
    printf("[renderer] pitch: %.0f x %.0f m, turf %d elements, markings+goals %d elements\n",
           FS_PITCH_LENGTH, FS_PITCH_WIDTH, g_r.turf.num_elements, g_r.props.num_elements);
}

void renderer_shutdown(void) {
    if (g_r.valid) {
        /* sg_shutdown() releases every live resource of the context */
        sg_shutdown();
        g_r.valid = false;
    }
}


/* Queues HUD text in screen pixels (top-left origin); `scale` is the pixel size of
   one font cell. Each lit cell is drawn as `scale` horizontal bars, so a 3x5 cell
   reads as a solid block through the same line pipeline the debug overlay uses. */
void renderer_hud_text(float x, float y, float scale, const char* text, HMM_Vec4 color) {
    if (text == NULL) {
        return;
    }
    const uint8_t rgba[4] = {
        (uint8_t)(ClampF(color.X, 0.0f, 1.0f) * 255.0f),
        (uint8_t)(ClampF(color.Y, 0.0f, 1.0f) * 255.0f),
        (uint8_t)(ClampF(color.Z, 0.0f, 1.0f) * 255.0f),
        (uint8_t)(ClampF(color.W, 0.0f, 1.0f) * 255.0f),
    };
    const int px = (scale < 1.0f) ? 1 : (int)scale;
    float pen = x;
    for (const char* p = text; *p != 0; p++) {
        const char* glyph = fs_hud_glyph(*p);
        if (glyph != NULL) {
            for (int row = 0; row < 5; row++) {
                for (int col = 0; col < 3; col++) {
                    if (glyph[(row * 3) + col] != 0x31) {
                        continue;
                    }
                    const float x0 = pen + (float)(col * px);
                    const float y0 = y + (float)(row * px);
                    for (int s = 0; s < px; s++) {
                        if (g_hud_num_verts + 2 > FS_MAX_HUD_VERTS) {
                            return;
                        }
                        for (int end = 0; end < 2; end++) {
                            fs_line_vertex_t* v = &g_hud_lines[g_hud_num_verts++];
                            v->position[0] = x0 + ((end == 0) ? 0.0f : (float)px);
                            v->position[1] = y0 + (float)s;
                            v->position[2] = 0.0f;
                            v->color[0] = rgba[0];
                            v->color[1] = rgba[1];
                            v->color[2] = rgba[2];
                            v->color[3] = rgba[3];
                        }
                    }
                }
            }
        }
        pen += 4.0f * (float)px;
    }
}
void renderer_debug_line(HMM_Vec3 a, HMM_Vec3 b, HMM_Vec4 color) {
    if (g_debug_num_verts + 2 > FS_MAX_DEBUG_VERTS) {
        return; /* silently drop: the overlay must never break the frame */
    }
    const uint8_t rgba[4] = {
        (uint8_t)(ClampF(color.X, 0.0f, 1.0f) * 255.0f),
        (uint8_t)(ClampF(color.Y, 0.0f, 1.0f) * 255.0f),
        (uint8_t)(ClampF(color.Z, 0.0f, 1.0f) * 255.0f),
        (uint8_t)(ClampF(color.W, 0.0f, 1.0f) * 255.0f),
    };
    for (int slot = 0; slot < 2; slot++) {
        const HMM_Vec3 p = (slot == 0) ? a : b;
        fs_line_vertex_t* v = &g_debug_lines[g_debug_num_verts++];
        v->position[0] = p.X;
        /* float a few millimetres above the turf/geometry to avoid z-fighting */
        v->position[1] = p.Y + 0.01f;
        v->position[2] = p.Z;
        v->color[0] = rgba[0];
        v->color[1] = rgba[1];
        v->color[2] = rgba[2];
        v->color[3] = rgba[3];
    }
}

void renderer_debug_axes(HMM_Vec3 origin, float size) {
    renderer_debug_line(origin, HMM_AddV3(origin, HMM_V3(size, 0.0f, 0.0f)), HMM_V4(1.0f, 0.25f, 0.25f, 1.0f));
    renderer_debug_line(origin, HMM_AddV3(origin, HMM_V3(0.0f, size, 0.0f)), HMM_V4(0.35f, 1.0f, 0.35f, 1.0f));
    renderer_debug_line(origin, HMM_AddV3(origin, HMM_V3(0.0f, 0.0f, size)), HMM_V4(0.35f, 0.6f, 1.0f, 1.0f));
}

void renderer_debug_vector(HMM_Vec3 origin, HMM_Vec3 vec, float scale,
                           float max_length, HMM_Vec4 color) {
    float length = HMM_LenV3(vec) * scale;
    if (length < 1e-4f) {
        return;
    }
    if (length > max_length) {
        length = max_length;
    }
    const HMM_Vec3 dir = SafeNormV3(vec);
    renderer_debug_line(origin, HMM_AddV3(origin, HMM_MulV3F(dir, length)), color);
}

void renderer_debug_polyline(const HMM_Vec3* points, int count, HMM_Vec4 color) {
    if ((points == NULL) || (count < 2)) {
        return;
    }
    for (int i = 1; i < count; i++) {
        renderer_debug_line(points[i - 1], points[i], color);
    }
}

void renderer_debug_marker(HMM_Vec3 pos, float size, HMM_Vec4 color) {
    renderer_debug_line(HMM_SubV3(pos, HMM_V3(size, 0.0f, 0.0f)),
                        HMM_AddV3(pos, HMM_V3(size, 0.0f, 0.0f)), color);
    renderer_debug_line(HMM_SubV3(pos, HMM_V3(0.0f, 0.0f, size)),
                        HMM_AddV3(pos, HMM_V3(0.0f, 0.0f, size)), color);
}

int renderer_debug_vertex_count(void) {
    return g_debug_num_verts;
}

void renderer_draw(const fs_frame_desc_t* frame) {
    /* the queued debug lines are consumed exactly once, whether they end up
       being drawn or not */
    const int num_line_verts = g_debug_num_verts;
    g_debug_num_verts = 0;
    const int hud_num_verts = g_hud_num_verts;
    g_hud_num_verts = 0;
    if (hud_num_verts > 0) {
        sg_write_buffer_transient(&(sg_write_buffer_desc){
            .src.data = {
                .ptr = g_hud_lines,
                .size = (size_t)hud_num_verts * sizeof(fs_line_vertex_t),
            },
            .dst.buffer = g_r.hud_vbuf,
        });
    }

    if (!g_r.valid || (frame == NULL)) {
        return;
    }

    /* the pitch and its props are authored in world space, so their model
       matrix is the identity; only the ball moves */
    const HMM_Mat4 identity = HMM_Translate(HMM_V3(0.0f, 0.0f, 0.0f));
    HMM_Mat4 ball_model = identity;
    if (frame->ball.visible) {
        ball_model = HMM_MulM4(HMM_Translate(frame->ball.pos),
                               HMM_QToM4(frame->ball.orientation));
    }

    /* transient buffer writes must happen outside of a render pass */
    if (num_line_verts > 0) {
        sg_write_buffer_transient(&(sg_write_buffer_desc){
            .src.data = {
                .ptr = g_debug_lines,
                .size = (size_t)num_line_verts * sizeof(fs_line_vertex_t),
            },
            .dst.buffer = g_r.line_vbuf,
        });
    }

    /* ---------------- pass 1: directional shadow map (depth only) --------------- */
    fs_vs_params_t shadow_params = { .view_proj = g_light_view_proj, .model = identity };
    sg_begin_pass(&(sg_pass){
        .action = {
            .depth = {
                .load_action = SG_LOADACTION_CLEAR,
                /* the depth values are sampled by the main pass, so they must
                   actually be stored back into the attachment */
                .store_action = SG_STOREACTION_STORE,
                .clear_value = 1.0f,
            },
        },
        .attachments = { .depth_stencil = g_r.shadow_dsv },
        .label = "pass-shadow",
    });
    sg_apply_pipeline(g_r.pip_shadow);
    sg_apply_uniforms(0, &(sg_range){ &shadow_params, sizeof(shadow_params) });
    fs_draw_mesh(&g_r.turf);
    fs_draw_mesh(&g_r.props);
    if (frame->ball.visible) {
        /* the ball casts a shadow as well: that is the main cue for reading
           how high the ball actually is */
        shadow_params.model = ball_model;
        sg_apply_uniforms(0, &(sg_range){ &shadow_params, sizeof(shadow_params) });
        fs_draw_mesh(&g_r.ball);
    }
    if (frame->rig.visible) {
        fs_draw_rig(&frame->rig, false, &shadow_params, NULL);
    }
    sg_end_pass();

    /* ---------------- pass 2: broadcast view of the pitch ---------------------- */
    fs_vs_params_t vs_params = { .view_proj = frame->view_proj, .model = identity };
    fs_fs_params_t fs_params = {
        .light_view_proj = g_light_view_proj,
        .light_dir = HMM_V4(g_light_dir.X, g_light_dir.Y, g_light_dir.Z, 0.0f),
        .light_color = g_light_color,
        .cam_pos = HMM_V4(frame->cam_pos.X, frame->cam_pos.Y, frame->cam_pos.Z, 1.0f),
        .material = HMM_V4(1.0f, 0.0f, 0.0f, 0.0f),
    };
    sg_begin_pass(&(sg_pass){
        .action = {
            .colors[0] = {
                .load_action = SG_LOADACTION_CLEAR,
                .store_action = SG_STOREACTION_STORE,
                .clear_value = { FS_SKY_R, FS_SKY_G, FS_SKY_B, 1.0f },
            },
            .depth = {
                .load_action = SG_LOADACTION_CLEAR,
                .store_action = SG_STOREACTION_DONTCARE,
                .clear_value = 1.0f,
            },
        },
        .swapchain = sglue_swapchain(),
        .label = "pass-main",
    });
    sg_apply_pipeline(g_r.pip_main);
    sg_apply_uniforms(0, &(sg_range){ &vs_params, sizeof(vs_params) });

    /* turf first: mowing stripes enabled (material.x = 1) */
    sg_apply_bindings(&(sg_bindings){
        .vertex_buffers[0] = g_r.turf.vbuf,
        .index_buffer = g_r.turf.ibuf,
        .views[0] = g_r.shadow_tex,
        .samplers[0] = g_r.shadow_smp,
    });
    sg_apply_uniforms(1, &(sg_range){ &fs_params, sizeof(fs_params) });
    sg_draw(g_r.turf.base_element, g_r.turf.num_elements, 1);

    /* markings + goal frames: flat white, no stripe modulation */
    fs_params.material = HMM_V4(0.0f, 0.0f, 0.0f, 0.0f);
    sg_apply_bindings(&(sg_bindings){
        .vertex_buffers[0] = g_r.props.vbuf,
        .index_buffer = g_r.props.ibuf,
        .views[0] = g_r.shadow_tex,
        .samplers[0] = g_r.shadow_smp,
    });
    sg_apply_uniforms(1, &(sg_range){ &fs_params, sizeof(fs_params) });
    sg_draw(g_r.props.base_element, g_r.props.num_elements, 1);

    /* ball: procedural black/white panels (material.x = 2) */
    if (frame->ball.visible) {
        vs_params.model = ball_model;
        fs_params.material = HMM_V4(2.0f, 0.0f, 0.0f, 0.0f);
        sg_apply_bindings(&(sg_bindings){
            .vertex_buffers[0] = g_r.ball.vbuf,
            .index_buffer = g_r.ball.ibuf,
            .views[0] = g_r.shadow_tex,
            .samplers[0] = g_r.shadow_smp,
        });
        sg_apply_uniforms(0, &(sg_range){ &vs_params, sizeof(vs_params) });
        sg_apply_uniforms(1, &(sg_range){ &fs_params, sizeof(fs_params) });
        sg_draw(g_r.ball.base_element, g_r.ball.num_elements, 1);
    }

    /* the Y-Bot: one draw call per body part, all sharing the pitch pipeline */
    if (frame->rig.visible) {
        fs_draw_rig(&frame->rig, true, &vs_params, &fs_params);
    }

    /* contact patch: a dark disc under each foot that is actually on the turf */
    if (frame->rig.visible) {
        bool material_set = false;
        for (int i = 0; i < frame->rig.count; i++) {
            const fs_rig_part_t part = frame->rig.parts[i].part;
            if ((part != FS_RIG_PART_FOOT_L) && (part != FS_RIG_PART_FOOT_R)) {
                continue;
            }
            const HMM_Vec3 foot = HMM_V3(frame->rig.parts[i].model.Columns[3].X,
                                         frame->rig.parts[i].model.Columns[3].Y,
                                         frame->rig.parts[i].model.Columns[3].Z);
            if (foot.Y > 0.11f) {
                continue;   /* that foot is drawn airborne */
            }
            if (!material_set) {
                fs_params.material = HMM_V4(0.0f, 0.0f, 0.0f, 0.0f);
                sg_apply_uniforms(1, &(sg_range){ &fs_params, sizeof(fs_params) });
                material_set = true;
            }
            vs_params.model = HMM_Translate(HMM_V3(foot.X, 0.003f, foot.Z));
            sg_apply_uniforms(0, &(sg_range){ &vs_params, sizeof(vs_params) });
            sg_apply_bindings(&(sg_bindings){ .vertex_buffers[0] = g_r.contact_disc.vbuf,
                                              .index_buffer = g_r.contact_disc.ibuf,
                                              .views[0] = g_r.shadow_tex,
                                              .samplers[0] = g_r.shadow_smp });
            sg_draw(g_r.contact_disc.base_element, g_r.contact_disc.num_elements, 1);
        }
    }

    /* debug overlay + gameplay feedback (same line batch) */
    if ((frame->debug_overlay || frame->show_feedback) && (num_line_verts > 0)) {
        sg_apply_pipeline(g_r.pip_line);
        sg_apply_bindings(&(sg_bindings){ .vertex_buffers[0] = g_r.line_vbuf });
        sg_apply_uniforms(0, &(sg_range){ &vs_params, sizeof(vs_params) });
        sg_draw(0, num_line_verts, 1);
    }

    /* HUD text: the same line pipeline, drawn in screen pixels through an ortho
       projection so the controls legend stays put on screen */
    if (hud_num_verts > 0) {
        vs_params.view_proj = HMM_Orthographic_RH_ZO(0.0f, frame->screen_w,
                                                    frame->screen_h, 0.0f, -1.0f, 1.0f);
        sg_apply_pipeline(g_r.pip_line);
        sg_apply_bindings(&(sg_bindings){ .vertex_buffers[0] = g_r.hud_vbuf });
        sg_apply_uniforms(0, &(sg_range){ &vs_params, sizeof(vs_params) });
        sg_draw(0, hud_num_verts, 1);
    }

    sg_end_pass();
    sg_commit();
}

