#include "player_ctrl.h"
#include "math_ext.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Rolling resistance on turf: deceleration = rolling_resistance * gravity.
   Used to convert a desired travel distance into a launch speed. */
#define FS_PLAYER_TURF_DECEL (0.10f * 9.81f)   /* ~0.981 m/s^2 */

/*---------------------------------------------------------------------------
  small helpers
---------------------------------------------------------------------------*/

/* Speed a rolling ball needs to cover `dist` metres before turf drag stops it. */
static float fs_player_speed_for_dist(float dist) {
    return sqrtf(2.0f * FS_PLAYER_TURF_DECEL * dist);
}

/* Horizontal (XZ) vector from player to ball, with Y zeroed. */
static HMM_Vec3 fs_player_to_ball_flat(const fs_player_t* p) {
    HMM_Vec3 to = HMM_SubV3(p->ball->pos, p->ybot.position);
    to.Y = 0.0f;
    return to;
}

/*---------------------------------------------------------------------------
  kick archetypes (AGENTS.md 5.C.5)

  Each profile pins the launch speed band, the elevation band, the flight spin
  and the maximum curl. Elevations are radians (3 deg = 0.0524, 22 deg = 0.384).
---------------------------------------------------------------------------*/

const fs_kick_profile_t FS_KICK_PROFILES[FS_KICK_KIND_COUNT] = {
    /* name            speed_min speed_max  elev_min elev_max elev_mode       spin_top spin_side_max */
    [FS_KICK_NONE]    = { "none",         0.0f,  0.0f, 0.0000f, 0.0000f, FS_ELEV_POWER,    0.0f,   0.0f },
    [FS_KICK_PASS]    = { "ground pass", 10.0f, 24.0f, 0.0000f, 0.0524f, FS_ELEV_POWER,   25.0f,   0.0f },
    [FS_KICK_THROUGH] = { "through ball", 9.0f, 18.0f, 0.0349f, 0.0873f, FS_ELEV_POWER,  -70.0f,   0.0f },
    [FS_KICK_CROSS]   = { "cross",       12.0f, 24.0f, 0.3142f, 0.5585f, FS_ELEV_POWER,   15.0f, 120.0f },
    [FS_KICK_SHOT]    = { "driven shot", 18.0f, 33.0f, 0.0349f, 0.2094f, FS_ELEV_POWER,   20.0f,   0.0f },
    [FS_KICK_FINESSE] = { "finesse shot",12.0f, 26.0f, 0.1047f, 0.2618f, FS_ELEV_POWER,   10.0f, 110.0f },
    [FS_KICK_CHIP]    = { "chip",         12.0f, 16.0f, 0.5236f, 0.7330f, FS_ELEV_POWER,  -30.0f,   0.0f },
};

const char* player_kick_name(fs_kick_kind_t kind) {
    if (((int)kind < 0) || (kind >= FS_KICK_KIND_COUNT)) {
        return "none";
    }
    return FS_KICK_PROFILES[kind].name;
}

/* Which archetype the currently held buttons map to (the shoot button becomes a
   finesse shot only if R2 is also held, which is decided at release). */
static fs_kick_kind_t fs_player_kick_button(const fs_player_cmd_t* cmd) {
    if (cmd->shoot) {
        return FS_KICK_SHOT;
    }
    if (cmd->pass) {
        return FS_KICK_PASS;
    }
    if (cmd->through_ball) {
        return FS_KICK_THROUGH;
    }
    if (cmd->cross_loft) {
        return FS_KICK_CROSS;
    }
    return FS_KICK_NONE;
}

/*---------------------------------------------------------------------------
  player_init
---------------------------------------------------------------------------*/

void player_init(fs_player_t* player, HMM_Vec3 position, float facing_yaw,
                 fs_ball_t* ball) {
    memset(player, 0, sizeof(*player));
    ybot_init(&player->ybot, position, facing_yaw);
    player->ball = ball;
    player->last_footfall_total = 0;
    player->r1_press_timer = 0.0f;
    player->r1_was_pressed = false;
}

/*---------------------------------------------------------------------------
  impulses on the shared ball
---------------------------------------------------------------------------*/

/* Sets the ball rolling at `velocity` (m/s) with the matching pure-roll spin, so
   a touch hugs the grass instead of skidding. Setting the velocity directly (as
   opposed to adding a fixed-speed impulse) is what lets a touch be expressed
   *relative to the player*: a dribble tap then keeps the ball at the feet of a
   running player instead of being left behind. */
static void fs_player_set_roll(fs_player_t* p, HMM_Vec3 velocity) {
    const HMM_Vec3 up = HMM_V3(0.0f, 1.0f, 0.0f);
    p->ball->vel = velocity;
    p->ball->omega = HMM_DivV3F(HMM_Cross(up, velocity), FS_BALL_RADIUS);
    p->ball->at_rest = false;
}

/* Body-relative touch: the ball is nudged so that it ends up `push` m/s faster
   than the player along `dir`. At a standstill this is a plain push; while
   running it keeps the ball at the feet. */
static HMM_Vec3 fs_player_relative_target(const fs_player_t* p, HMM_Vec3 dir, float push) {
    return HMM_AddV3(p->ybot.velocity, HMM_MulV3F(dir, push));
}

/* Starts the foot-to-ball contact blend.
   The foot is chosen by the ball's SIDE, so a leg is never asked to reach across
   the other one; the contact target is clamped into that foot's own envelope; and
   the touch is skipped entirely when the ball is beyond that foot's own reach.
   Before this, the blend picked the nearest foot in the plane (ambiguous exactly
   when the feet pass each other) and inherited the ball's full lateral offset, so
   a ball to one side dragged the far leg across the body. */
/* Recomputes the contact target from the ball as it is NOW, at the current phase of
   the swing. Called once when the touch starts and then every frame while it runs:
   the ball keeps rolling while the foot travels, so a target frozen at the tap left
   the toe short of the ball (or buried in it) by the time it arrived. */
static void fs_player_aim_contact(fs_player_t* p) {
    const HMM_Vec3 ball_flat = HMM_V3(p->ball->pos.X, 0.0f, p->ball->pos.Z);
    const HMM_Vec3 player_flat = HMM_V3(p->ybot.position.X, 0.0f, p->ybot.position.Z);
    const HMM_Vec3 fwd = p->ybot.facing_dir;
    const HMM_Vec3 left = HMM_V3(-fwd.Z, 0.0f, fwd.X);
    const HMM_Vec3 rel = HMM_SubV3(ball_flat, player_flat);
    const float forward_c = HMM_DotV3(rel, fwd);
    const float lateral_c = HMM_DotV3(rel, left);
    const float side = (p->touch_foot == 0) ? 1.0f : -1.0f;

    /* clamp the contact point into this foot own envelope */
    const float lat_clamped = (side > 0.0f)
                            ? ClampF(lateral_c, 0.02f, FS_PLAYER_TOUCH_LATERAL_MAX)
                            : ClampF(lateral_c, -FS_PLAYER_TOUCH_LATERAL_MAX, -0.02f);
    const float fwd_clamped = ClampF(forward_c, FS_PLAYER_TOUCH_FWD_MIN,
                                     FS_PLAYER_TOUCH_FWD_MAX);
    const HMM_Vec3 anchor = HMM_AddV3(player_flat,
                                      HMM_AddV3(HMM_MulV3F(fwd, fwd_clamped),
                                                HMM_MulV3F(left, lat_clamped)));
    /* The foot turns to face the ball, so the swing runs along the ball direction and
       the ankle sits a toe-length plus both radii back at the moment of contact: the
       toe TIP kisses the ball surface. */
    const HMM_Vec3 to_body = SafeNormV3(HMM_SubV3(player_flat, anchor));

    /* the swing: wind the foot back, drive it through the ball, follow through */
    const float ph = ClampF(1.0f - (p->touch_timer / FS_PLAYER_TOUCH_TIME), 0.0f, 1.0f);
    const float strike = FS_PLAYER_TOUCH_STRIKE_PHASE;
    float offset;   /* + = behind the ball (toward the player) */
    float lift;
    if (ph < 0.25f) {
        /* wind up: the foot draws back off the ball */
        const float u = SmoothStepF(ph / 0.25f);
        offset = LerpF(FS_PLAYER_TOUCH_CONTACT_OFF, FS_PLAYER_TOUCH_BACK, u);
        lift = 0.045f * sinf(FS_PI * (ph / 0.25f));
    } else if (ph < strike) {
        /* drive in: the foot comes down and through the ball */
        const float u = SmoothStepF((ph - 0.25f) / (strike - 0.25f));
        offset = LerpF(FS_PLAYER_TOUCH_BACK, FS_PLAYER_TOUCH_CONTACT_OFF, u);
        lift = 0.045f * (1.0f - u);
    } else {
        /* follow through: the foot sweeps past the ball and lifts away */
        const float u = SmoothStepF((ph - strike) / (1.0f - strike));
        offset = LerpF(FS_PLAYER_TOUCH_CONTACT_OFF, -FS_PLAYER_TOUCH_FOLLOW, u);
        lift = FS_PLAYER_TOUCH_FOLLOW_LIFT * u;
    }
    HMM_Vec3 point = anchor;
    if (HMM_LenSqrV3(to_body) > 1e-8f) {
        point = HMM_AddV3(anchor, HMM_MulV3F(to_body, offset));
    }
    /* The swing runs along the ball direction, so it can carry the target sideways out
       of this foot's lane. Clamp it back into the envelope first, so the clearance
       below is the last thing that moves it. */
    {
        const HMM_Vec3 rel_pt = HMM_SubV3(point, player_flat);
        const float lat_pt = (side > 0.0f)
                           ? ClampF(HMM_DotV3(rel_pt, left), 0.02f,
                                    FS_PLAYER_TOUCH_LATERAL_MAX)
                           : ClampF(HMM_DotV3(rel_pt, left), -FS_PLAYER_TOUCH_LATERAL_MAX,
                                    -0.02f);
        const float fwd_pt = ClampF(HMM_DotV3(rel_pt, fwd), FS_PLAYER_TOUCH_FWD_MIN,
                                    FS_PLAYER_TOUCH_FWD_MAX);
        point = HMM_AddV3(player_flat, HMM_AddV3(HMM_MulV3F(fwd, fwd_pt),
                                                 HMM_MulV3F(left, lat_pt)));
    }
    /* keep clear of the other foot. It has to be done along the FACING axis: the
       lateral lane is already at its limit (a ball dead ahead pins the target to the
       inner edge, right beside the other ankle), while the facing axis has over a
       metre of room to give. */
    {
        const HMM_Vec3 other_ankle = HMM_V3(p->ybot.ankle[1 - p->touch_foot].X, 0.0f,
                                           p->ybot.ankle[1 - p->touch_foot].Z);
        const HMM_Vec3 rel_other = HMM_SubV3(point, other_ankle);
        const float along = HMM_DotV3(rel_other, fwd);
        const float across_sq = HMM_LenSqrV3(HMM_SubV3(rel_other, HMM_MulV3F(fwd, along)));
        const float clear = 0.18f;
        if ((along * along + across_sq) < (clear * clear)) {
            const float need = sqrtf(fmaxf(clear * clear - across_sq, 0.0f));
            const float slide = ((along >= 0.0f) ? need : -need) - along;
            point = HMM_AddV3(point, HMM_MulV3F(fwd, slide));
        }
    }
    p->touch_dir = HMM_MulV3F(to_body, -1.0f);   /* player -> ball */
    p->touch_point = HMM_SubV3(HMM_V3(point.X, FS_YBOT_ANKLE_HEIGHT + lift, point.Z),
                               player_flat);
}

static void fs_player_begin_contact(fs_player_t* p) {
    const HMM_Vec3 ball_flat = HMM_V3(p->ball->pos.X, 0.0f, p->ball->pos.Z);
    const HMM_Vec3 player_flat = HMM_V3(p->ybot.position.X, 0.0f, p->ybot.position.Z);
    const HMM_Vec3 fwd = p->ybot.facing_dir;
    const HMM_Vec3 left = HMM_V3(-fwd.Z, 0.0f, fwd.X);
    const HMM_Vec3 rel = HMM_SubV3(ball_flat, player_flat);
    const float lateral_c = HMM_DotV3(rel, left);   /* positive = the player's left */

    /* 1) which foot: the one on the ball's side (nearest wins only dead ahead) */
    if (lateral_c > FS_PLAYER_TOUCH_DEADBAND) {
        p->touch_foot = 0;                          /* ball on the left  -> left foot  */
    } else if (lateral_c < -FS_PLAYER_TOUCH_DEADBAND) {
        p->touch_foot = 1;                          /* ball on the right -> right foot */
    } else {
        const HMM_Vec3 foot0 = HMM_V3(p->ybot.feet[0].position.X, 0.0f,
                                      p->ybot.feet[0].position.Z);
        const HMM_Vec3 foot1 = HMM_V3(p->ybot.feet[1].position.X, 0.0f,
                                      p->ybot.feet[1].position.Z);
        p->touch_foot = (HMM_LenV3(HMM_SubV3(ball_flat, foot0)) <=
                         HMM_LenV3(HMM_SubV3(ball_flat, foot1))) ? 0 : 1;
    }
    /* 2) a foot that is mid-flight cannot start a swing without snapping across the
       gap to the ball. When the ball is near the centreline the planted foot can
       reach it just as well, so prefer that one. */
    {
        const fs_ybot_foot_t* sel = &p->ybot.feet[p->touch_foot];
        const fs_ybot_foot_t* other = &p->ybot.feet[1 - p->touch_foot];
        const bool sel_airborne = sel->swinging && (sel->swing_t < 0.80f);
        if (sel_airborne && !other->swinging && (fabsf(lateral_c) < 0.20f)) {
            p->touch_foot = 1 - p->touch_foot;
        }
    }
    fs_player_aim_contact(p);   /* first evaluation of the contact point */
    p->touch_timer = FS_PLAYER_TOUCH_TIME;
}

/*---------------------------------------------------------------------------
  dribble tap
---------------------------------------------------------------------------*/

/* On a footfall, push the ball so that it settles roughly
   FS_PLAYER_DRIBBLE_GAP metres ahead along the stick direction. The push is
   expressed as a *correction* applied over one stride rather than a fixed speed:
   a blind "+0.8 m/s" tap made the ball creep steadily away from a running player
   (each tap reset the ball faster than him and the drift never cancelled).
   The caller only runs this once the foot has actually reached the ball. */
static void fs_player_dribble_tap(fs_player_t* p, const fs_player_cmd_t* cmd) {
    HMM_Vec3 dir = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
    if (HMM_LenSqrV3(dir) < 1e-8f) {
        dir = p->ybot.facing_dir;   /* no aim: dribble along facing */
    } else {
        dir = SafeNormV3(dir);
    }
    const HMM_Vec3 offset = fs_player_to_ball_flat(p);
    const float gap = HMM_DotV3(offset, dir);
    /* R2 close control keeps the ball on a shorter leash (AGENTS.md 5.C.3) */
    const float gap_target = cmd->close_control ? FS_PLAYER_CLOSE_GAP : FS_PLAYER_DRIBBLE_GAP;
    const float error = gap_target - gap;
    const float push = ClampF(error / FS_PLAYER_DRIBBLE_CYCLE, -1.5f, 3.0f);
    fs_player_set_roll(p, fs_player_relative_target(p, dir, push));
}

/*---------------------------------------------------------------------------
  knock-on (double-tap R1 while sprinting)
---------------------------------------------------------------------------*/

static void fs_player_knock_on(fs_player_t* p, const fs_player_cmd_t* cmd) {
    HMM_Vec3 stick = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
    if (HMM_LenSqrV3(stick) < 1e-8f) {
        stick = p->ybot.facing_dir;
    } else {
        stick = SafeNormV3(stick);
    }
    const float dist = FS_PLAYER_KNOCK_ON_DIST;
    const float push = fs_player_speed_for_dist(dist);
    fs_player_set_roll(p, fs_player_relative_target(p, stick, push));
    fs_player_begin_contact(p);
    p->knock_on_pending = false;
}

/*---------------------------------------------------------------------------
  first touch / trap
---------------------------------------------------------------------------*/

/* Called when an incoming fast ball enters reach. Modifies the ball's
   velocity in place: R2 dead-stop absorbs ~85% of the incoming kinetic energy,
   the standard touch cushions to FS_PLAYER_TOUCH_CUSHION and redirects the ball
   along the left stick. */
/* Starts the trap cushion recoil: the receiving foot has met the ball, so it now
   gives way along the incoming direction, in proportion to the incoming energy. The
   IK spring-damps the give (fs_ybot_blend_contact), so the foot absorbs rather than
   snaps back. */
static void fs_player_begin_cushion(fs_player_t* p, float speed) {
    if (!p->cushion_active) {
        const HMM_Vec3 to_ball_c = fs_player_to_ball_flat(p);
        const HMM_Vec3 fwd_c = p->ybot.facing_dir;
        const HMM_Vec3 left_c = HMM_V3(-fwd_c.Z, 0.0f, fwd_c.X);
        p->cushion_foot = (HMM_DotV3(to_ball_c, left_c) > 0.0f) ? 0 : 1;
        p->cushion_dir = SafeNormV3(to_ball_c);
        p->cushion_active = true;
    }
    p->cushion_timer = FS_PLAYER_CUSHION_TIME;
    p->cushion_reach = -FS_PLAYER_CUSHION_RECOIL *
                       ClampF(speed / FS_PLAYER_CUSHION_SPEED_REF, 0.0f, 1.0f);
}

static void fs_player_first_touch(fs_player_t* p, const fs_player_cmd_t* cmd) {
    const HMM_Vec3 vel = p->ball->vel;
    const float speed = HMM_LenV3(vel);
    if (speed < 1e-4f) {
        return;
    }

    /* Aerial control: a ball arriving above knee height is cushioned against the body
       rather than trapped on the ground. The horizontal pace is killed (a chest or thigh
       control does not redirect the ball) and it is left to drop at the feet, where the
       ordinary dribble takes over. */
    if (p->ball->pos.Y > FS_PLAYER_AERIAL_MIN_HEIGHT) {
        HMM_Vec3 cushioned = HMM_MulV3F(p->ball->vel, FS_PLAYER_AERIAL_KEEP_H);
        cushioned.Y = fminf(p->ball->vel.Y, 0.0f);   /* never add lift */
        p->ball->vel = cushioned;
        p->ball->omega = HMM_MulV3F(p->ball->omega, 0.3f);
        p->aerial_controls++;
        fs_player_begin_cushion(p, speed * 0.5f);
        fs_player_begin_contact(p);
        p->tap_pending = false;
        p->trapping = true;
        p->trap_timer = 0.35f;
        return;
    }
    const HMM_Vec3 incoming = HMM_MulV3F(vel, 1.0f / speed);

    HMM_Vec3 stick = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
    const bool aiming = HMM_LenSqrV3(stick) > 1e-8f;
    if (aiming) {
        stick = SafeNormV3(stick);
    }

    HMM_Vec3 target;
    if (cmd->close_control) {
        /* R2 dead-stop trap: absorb ~85% of the incoming kinetic energy, so the
           retained speed is sqrt(FS_PLAYER_TRAP_ENERGY_KEEP) of the incoming one.
           The ball keeps its incoming direction and settles in front of the
           player rather than rebounding off him. */
        const float kept_speed = speed * sqrtf(FS_PLAYER_TRAP_ENERGY_KEEP);
        target = HMM_MulV3F(incoming, kept_speed);
    } else {
        /* Standard first touch: cushion the incoming speed and push the ball into
           the left-stick direction (or straight on when the stick is neutral) */
        const float cushioned = speed * FS_PLAYER_TOUCH_CUSHION;
        target = HMM_MulV3F(aiming ? stick : incoming, cushioned);
    }
    fs_player_set_roll(p, target);
    fs_player_begin_cushion(p, speed);
    fs_player_begin_contact(p);
    p->tap_pending = false;      /* a first touch supersedes a pending dribble tap */
    p->trapping = true;
    p->trap_timer = 0.5f;
}

/*---------------------------------------------------------------------------
  kicking (Milestone 5)
---------------------------------------------------------------------------*/

/* Aim direction: the right stick when it is outside the dead-zone (full manual
   aim, AGENTS.md 5.C.5), otherwise the left stick, otherwise the facing. */
static HMM_Vec3 fs_player_aim_dir(const fs_player_t* p, const fs_player_cmd_t* cmd) {
    const HMM_Vec3 manual = HMM_V3(cmd->aim_x, 0.0f, cmd->aim_y);
    if (HMM_LenSqrV3(manual) > (FS_PLAYER_AIM_DEADZONE * FS_PLAYER_AIM_DEADZONE)) {
        return SafeNormV3(manual);
    }
    const HMM_Vec3 stick = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
    if (HMM_LenSqrV3(stick) < 1e-8f) {
        return p->ybot.facing_dir;
    }
    return SafeNormV3(stick);
}

/* Launch elevation for an archetype. A single stick cannot express "deflection
   along/against the shot axis" (the stick *is* the azimuth), so a driven shot
   lifts with the charge *and* the stick's deflection amount: a full-power strike
   with the stick pushed hard rises into the top corner, a short charge with a
   light stick stays a daisy-cutter. */
static float fs_player_kick_elevation(fs_kick_kind_t kind, float power, float deflection) {
    const fs_kick_profile_t* prof = &FS_KICK_PROFILES[kind];
    float t = ClampF(power, 0.0f, 1.0f);
    if (prof->elev_mode == FS_ELEV_DEFLECT) {
        t = ClampF((0.5f * ClampF(power, 0.0f, 1.0f)) +
                   (0.5f * ClampF(deflection, 0.0f, 1.0f)), 0.0f, 1.0f);
    }
    /* a half-charged strike is flatter than a full one (AGENTS.md 5.C.5) */
    return LerpF(prof->elev_min, prof->elev_max, t) *
           (0.75f + (0.25f * ClampF(power, 0.0f, 1.0f)));
}

/* Public wrapper for the --shots table: elevation at a given charge, no stick term. */
float player_kick_elevation(fs_kick_kind_t kind, float power) {
    return fs_player_kick_elevation(kind, power, 0.0f);
}

/* Starts a kick animation. Returns without swinging at all if the ball is out of
   kicking reach, so the player never mimes a kick at a ball he cannot touch. The
   ball's position is frozen here as the contact anchor: tracking the live ball
   made both legs chase it once it was struck (and fly out to full reach at hip
   height when the ball was far away). */
static void fs_player_start_kick(fs_player_t* p, fs_kick_kind_t kind,
                                 HMM_Vec3 aim, float power, float deflect, float curl) {
    /* Interception: the ball is struck FS_PLAYER_KICK_TIME * STRIKE_PHASE from now, so
       judge and aim at where it will be then. Without this a ball arriving through the
       air is struck while the foot is still swinging at where it used to be. */
    const float t_strike = FS_PLAYER_KICK_TIME * FS_PLAYER_KICK_STRIKE_PHASE;
    HMM_Vec3 ball_next = HMM_AddV3(p->ball->pos, HMM_MulV3F(p->ball->vel, t_strike));
    ball_next.Y = fmaxf(ball_next.Y - (0.5f * 9.81f * t_strike * t_strike), FS_BALL_RADIUS);
    const float ball_height = ball_next.Y - FS_BALL_RADIUS;
    if (ball_height > FS_PLAYER_HEADER_MAX_HEIGHT) {
        return;   /* too high even for a header */
    }
    p->kick_header = (ball_height > FS_PLAYER_HEADER_MIN_HEIGHT);
    p->kick_jump = p->kick_header ? ClampF(ball_height - 1.50f, 0.0f, 0.40f) : 0.0f;
    const HMM_Vec3 ball_flat = HMM_V3(ball_next.X, 0.0f, ball_next.Z);
    /* the player moves before the strike too, so the intercept is judged relative to
       where the body will be; without this a ball dribbled at speed drifts out of reach */
    const HMM_Vec3 player_flat = HMM_AddV3(HMM_V3(p->ybot.position.X, 0.0f, p->ybot.position.Z),
                                           HMM_MulV3F(HMM_V3(p->ybot.velocity.X, 0.0f,
                                                             p->ybot.velocity.Z), t_strike));
    /* Which foot: the one on the ball's SIDE, so the striking leg never has to
       reach across the other one. The nearest foot only decides when the ball is
       dead ahead, where either leg is natural. */
    const HMM_Vec3 fwd = p->ybot.facing_dir;
    const HMM_Vec3 left = HMM_V3(-fwd.Z, 0.0f, fwd.X);
    const float lateral_c = HMM_DotV3(HMM_SubV3(ball_flat, player_flat), left);
    if (lateral_c > FS_PLAYER_TOUCH_DEADBAND) {
        p->kick_foot = 0;                    /* ball on this side -> that foot */
    } else if (lateral_c < -FS_PLAYER_TOUCH_DEADBAND) {
        p->kick_foot = 1;                    /* ball on this side -> that foot */
    } else {
        const HMM_Vec3 f0 = HMM_V3(p->ybot.feet[0].position.X, 0.0f, p->ybot.feet[0].position.Z);
        const HMM_Vec3 f1 = HMM_V3(p->ybot.feet[1].position.X, 0.0f, p->ybot.feet[1].position.Z);
        p->kick_foot = (HMM_LenV3(HMM_SubV3(ball_flat, f0)) <=
                        HMM_LenV3(HMM_SubV3(ball_flat, f1))) ? 0 : 1;
    }
    const float side = (p->kick_foot == 0) ? 1.0f : -1.0f;
    /* ...and the ball must be within THAT foot's own reach: a ball across the
       body is not struck with the opposite leg, the kick simply is not attempted */
    const HMM_Vec3 hip_flat = HMM_AddV3(player_flat,
                                        HMM_MulV3F(left, FS_YBOT_HIP_HALF_WIDTH * side));
    if (HMM_LenV3(HMM_SubV3(ball_flat, hip_flat)) > FS_PLAYER_KICK_REACH) {
        return;   /* out of this foot's reach: no swing */
    }

    p->kick_kind = kind;
    p->kick_timer = 0.0f;
    p->kick_struck = false;
    p->tap_pending = false;              /* a pending dribble tap is superseded */
    p->last_kick_kind = kind;
    p->kick_aim = aim;
    /* freeze the ball's offset RELATIVE TO THE BODY for the whole animation.
       Anchoring on the live ball made both legs chase it once it was struck, and
       anchoring on a fixed world point made a running player's legs trail behind
       him as his body left the anchor. A body-relative anchor fixes both. */
    p->kick_ball = HMM_SubV3(ball_flat, player_flat);
    p->kick_power = power;
    p->kick_deflect = deflect;
    p->kick_height = fmaxf(ball_next.Y - FS_BALL_RADIUS, 0.0f);
    p->curl = curl;
    p->aim = aim;
    p->aim_fade = FS_PLAYER_AIM_FADE_TIME;
    /* counter-lean the torso away from the striking leg */
    p->kick_lean = ((p->kick_foot == 0) ? -0.10f : 0.10f);
    p->kicks_taken++;
}

/* Applies the kick impulse at the strike instant. */
static void fs_player_kick_strike(fs_player_t* p) {
    const fs_kick_profile_t* prof = &FS_KICK_PROFILES[p->kick_kind];
    const HMM_Vec3 ball_flat = HMM_V3(p->ball->pos.X, 0.0f, p->ball->pos.Z);
    const HMM_Vec3 player_flat = HMM_V3(p->ybot.position.X, 0.0f, p->ybot.position.Z);
    p->last_kick_launched = false;
    if (HMM_LenV3(HMM_SubV3(ball_flat, player_flat)) > FS_PLAYER_KICK_RADIUS) {
        return;   /* the ball rolled away: the kick whiffs */
    }
    float speed = LerpF(prof->speed_min, prof->speed_max, ClampF(p->kick_power, 0.0f, 1.0f));
    float elev = fs_player_kick_elevation(p->kick_kind, p->kick_power, p->kick_deflect);
    if (p->kick_header) {
        /* a header redirects rather than strikes: softer, and it cannot balloon */
        speed *= 0.60f;
        elev = fminf(elev, 0.0873f);
    }
    const float spin_side = prof->spin_side_max * ClampF(p->curl, -1.0f, 1.0f);
    const HMM_Vec3 from = p->ball->pos;
    physics_ball_launch(p->ball, from, HMM_AddV3(from, p->kick_aim),
                        speed, elev, prof->spin_top, spin_side);
    p->last_kick_launched = true;
    p->last_kick_speed = speed;
    p->last_kick_elevation = elev;
    p->last_kick_topspin = prof->spin_top;
    p->last_kick_sidespin = spin_side;
}

/* Foot targets for the kick animation, measured from the FROZEN contact anchor:
   the kicking foot swings back, drives through the ball and follows through
   (lifting) past it, while the other foot stays planted beside the body. Only
   one leg ever swings, and the plant foot is close enough to the hip that the IK
   never has to clamp it. */
static void fs_player_kick_targets(const fs_player_t* p, HMM_Vec3* out_kick,
                                   HMM_Vec3* out_plant) {
    const float ph = ClampF(p->kick_timer / FS_PLAYER_KICK_TIME, 0.0f, 1.0f);
    const HMM_Vec3 aim = p->kick_aim;
    const HMM_Vec3 left = HMM_V3(-aim.Z, 0.0f, aim.X);
    const HMM_Vec3 player = HMM_V3(p->ybot.position.X, 0.0f, p->ybot.position.Z);
    const HMM_Vec3 ball = HMM_AddV3(player, p->kick_ball);   /* body-relative anchor */
    const float strike = FS_PLAYER_KICK_STRIKE_PHASE;
    if (p->kick_header) {
        /* a header: both feet stay planted and the pelvis rises to meet the ball, so
           there is no leg swing at all */
        const HMM_Vec3 stance0 = HMM_AddV3(player, HMM_AddV3(HMM_MulV3F(left, 0.12f),
                                                            HMM_MulV3F(aim, -0.05f)));
        const HMM_Vec3 stance1 = HMM_AddV3(player, HMM_AddV3(HMM_MulV3F(left, -0.12f),
                                                            HMM_MulV3F(aim, -0.05f)));
        *out_kick = HMM_V3(stance0.X, FS_YBOT_ANKLE_HEIGHT, stance0.Z);
        *out_plant = HMM_V3(stance1.X, FS_YBOT_ANKLE_HEIGHT, stance1.Z);
        return;
    }

    float offset;
    float lift;
    if (ph < 0.30f) {
        /* wind up: the foot draws back off the ground */
        offset = LerpF(-FS_PLAYER_KICK_CONTACT, -FS_PLAYER_KICK_BACK, SmoothStepF(ph / 0.30f));
        lift = 0.05f * sinf(FS_PI * (ph / 0.30f));
    } else if (ph < strike) {
        /* drive in: the foot comes down and through the ball */
        const float u = SmoothStepF((ph - 0.30f) / (strike - 0.30f));
        offset = LerpF(-FS_PLAYER_KICK_BACK, -FS_PLAYER_KICK_CONTACT, u);
        lift = 0.05f * (1.0f - u);
    } else {
        /* follow through: the foot swings past the ball and lifts away */
        const float u = SmoothStepF((ph - strike) / (1.0f - strike));
        offset = LerpF(-FS_PLAYER_KICK_CONTACT, FS_PLAYER_KICK_FOLLOW, u);
        lift = FS_PLAYER_KICK_FOLLOW_LIFT * u;
    }
    *out_kick = HMM_AddV3(ball, HMM_MulV3F(aim, offset));
    out_kick->Y = FS_YBOT_ANKLE_HEIGHT + lift + p->kick_height;

    /* hard guarantee: the striking leg never reaches across the body centreline,
       whatever the ball's lateral offset (measured against the BODY's facing,
       not the aim) */
    const HMM_Vec3 body_left = HMM_V3(-p->ybot.facing_dir.Z, 0.0f, p->ybot.facing_dir.X);
    const float kick_side = (p->kick_foot == 0) ? 1.0f : -1.0f;
    const float kick_lat = HMM_DotV3(HMM_SubV3(*out_kick, player), body_left);
    if ((kick_lat * kick_side) < 0.0f) {
        *out_kick = HMM_SubV3(*out_kick, HMM_MulV3F(body_left, kick_lat));
    }

    /* plant foot: planted on the ground beside the body, ahead of the hip */
    const float plant_side = (p->kick_foot == 0) ? -1.0f : 1.0f;
    const HMM_Vec3 plant = HMM_AddV3(player,
                                     HMM_AddV3(HMM_MulV3F(left, plant_side * FS_PLAYER_PLANT_LATERAL),
                                               HMM_MulV3F(aim, FS_PLAYER_PLANT_FORWARD)));
    *out_plant = HMM_V3(plant.X, FS_YBOT_ANKLE_HEIGHT, plant.Z);
}

/*---------------------------------------------------------------------------
  player_update
---------------------------------------------------------------------------*/

void player_update(fs_player_t* player, const fs_player_cmd_t* cmd, float dt,
                   HMM_Vec3 look_target) {
    /* --- timers --- */
    player->dribble_cooldown = fmaxf(0.0f, player->dribble_cooldown - dt);
    player->trap_timer = fmaxf(0.0f, player->trap_timer - dt);
    player->touch_timer = fmaxf(0.0f, player->touch_timer - dt);
    if (player->trap_timer <= 0.0f) {
        player->trapping = false;
    }
    player->r1_press_timer += dt;
    player->aim_fade = fmaxf(0.0f, player->aim_fade - dt);
    player->cushion_timer = fmaxf(0.0f, player->cushion_timer - dt);
    player->chop_cooldown = fmaxf(0.0f, player->chop_cooldown - dt);

    /* --- kick charging, power gauge and the kick animation (Milestone 5) ---
       Holding any kick button fills the gauge over 0.08..0.75 s. The azimuth is
       taken strictly from the left stick at release, and the wind-up's lateral
       stick deflection is averaged into the curl that bends crosses and finesse
       shots. The ball is not touched until the animation reaches the strike
       phase, so the foot lands on it exactly when the impulse is applied. */
    const fs_kick_kind_t held_kind = fs_player_kick_button(cmd);
    /* fake shot: while a shot is charging, pressing another kick button cancels it
       outright (no launch). Being able to bail out of a charge is the mechanical half
       of the PES feint. */
    if ((player->charge_kind == FS_KICK_SHOT) && (held_kind != FS_KICK_NONE) &&
        (held_kind != player->charge_kind)) {
        player->charge_kind = FS_KICK_NONE;
        player->charge_time = 0.0f;
        player->power = 0.0f;
        player->curl_sum = 0.0f;
        player->curl_time = 0.0f;
        player->feints_taken++;
        player->aim_fade = FS_PLAYER_AIM_FADE_TIME;
    }

    /* super cancel: R1 + R2 aborts whatever is charging, the PES way out of a
       committed action */
    if ((player->charge_kind != FS_KICK_NONE) && cmd->sprint && cmd->close_control) {
        player->charge_kind = FS_KICK_NONE;
        player->charge_time = 0.0f;
        player->power = 0.0f;
        player->curl_sum = 0.0f;
        player->curl_time = 0.0f;
        player->super_cancels++;
    }
    if (player->kick_kind == FS_KICK_NONE) {
        if (held_kind != FS_KICK_NONE) {
            if (player->charge_kind == FS_KICK_NONE) {
                player->charge_kind = held_kind;   /* the first button held wins */
                player->charge_time = 0.0f;
                player->curl_sum = 0.0f;
                player->curl_time = 0.0f;
                /* the facing when the wind-up began is the reference the curl is
                   measured against (the body turns as the aim moves) */
                player->charge_ref = player->ybot.facing_dir;
            }
            player->charge_time += dt;
            player->power = ClampF((player->charge_time - FS_PLAYER_KICK_CHARGE_MIN) /
                                   (FS_PLAYER_KICK_CHARGE_MAX - FS_PLAYER_KICK_CHARGE_MIN),
                                   0.0f, 1.0f);
            const HMM_Vec3 stick = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
            if (HMM_LenSqrV3(stick) > 1e-4f) {
                const HMM_Vec3 left = HMM_V3(-player->charge_ref.Z, 0.0f,
                                             player->charge_ref.X);
                player->curl_sum += HMM_DotV3(SafeNormV3(stick), left) * dt;
                player->curl_time += dt;
            }
            player->aim = fs_player_aim_dir(player, cmd);
        } else if (player->charge_kind != FS_KICK_NONE) {
            /* released: fire along the aim captured at release */
            const HMM_Vec3 aim = fs_player_aim_dir(player, cmd);
            const float curl = (player->curl_time > 1e-3f)
                             ? ClampF(player->curl_sum / player->curl_time, -1.0f, 1.0f)
                             : 0.0f;
            const HMM_Vec3 stick = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
            const float deflect = ClampF(sqrtf(HMM_LenSqrV3(stick)), 0.0f, 1.0f);
            fs_kick_kind_t kind = player->charge_kind;
            if ((kind == FS_KICK_SHOT) && cmd->close_control) {
                kind = FS_KICK_FINESSE;   /* R2 held through the shot */
            } else if ((kind == FS_KICK_SHOT) && cmd->loft_modifier) {
                kind = FS_KICK_CHIP;      /* L2 held through the shot */
            }
            fs_player_start_kick(player, kind, aim, player->power, deflect, curl);
            player->charge_kind = FS_KICK_NONE;
            player->charge_time = 0.0f;
            player->power = 0.0f;
            player->curl_sum = 0.0f;
            player->curl_time = 0.0f;
        }
    }
    if (player->kick_kind != FS_KICK_NONE) {
        player->kick_timer += dt;
        if (!player->kick_struck &&
            ((player->kick_timer / FS_PLAYER_KICK_TIME) >= FS_PLAYER_KICK_STRIKE_PHASE)) {
            fs_player_kick_strike(player);
            player->kick_struck = true;
        }
        if (player->kick_timer >= FS_PLAYER_KICK_TIME) {
            player->kick_kind = FS_KICK_NONE;
            player->kick_header = false;
            player->kick_lean = 0.0f;
        }
    }
    const bool kicking = (player->kick_kind != FS_KICK_NONE);

    /* Pelvis "loading": the player sits into the kick while charging, holds it
       through the strike and rises out of it. Loading it during the wind-up
       (rather than during the swing) is what gives the plant foot enough room to
       reach the ground on the very first swing frame. */
    float crouch_target = 0.0f;
    if (player->charge_kind != FS_KICK_NONE) {
        crouch_target = FS_PLAYER_KICK_CROUCH;
    } else if (kicking &&
               ((player->kick_timer / FS_PLAYER_KICK_TIME) < FS_PLAYER_KICK_STRIKE_PHASE)) {
        crouch_target = FS_PLAYER_KICK_CROUCH;
    }
    player->kick_crouch += (crouch_target - player->kick_crouch) * (1.0f - expf(-dt / 0.08f));

    /* --- ball relative to player --- */
    const HMM_Vec3 to_ball = fs_player_to_ball_flat(player);
    const float ball_dist = HMM_LenV3(to_ball);
    const float ball_speed = HMM_LenV3(player->ball->vel);

    /* --- knock-on: double-tap R1 while sprinting --- */
    const bool r1_pressed = cmd->sprint && !player->r1_was_pressed;
    if (r1_pressed) {
        player->r1_press_timer = 0.0f;
        if (player->knock_on_pending && ball_dist < FS_PLAYER_CONTROL_RADIUS) {
            fs_player_knock_on(player, cmd);
        } else {
            player->knock_on_pending = true;
        }
    }
    player->r1_was_pressed = cmd->sprint;

    /* If knock-on was set but not fired (e.g. ball left control radius), let it lapse. */
    if (player->knock_on_pending && player->r1_press_timer > FS_PLAYER_KNOCK_ON_WINDOW) {
        player->knock_on_pending = false;
    }

    /* --- L2 chop: cut the ball 45-90 degrees off the facing ---
       L2 alone (no kick button) is the chop. The cut is never straight ahead: if the
       stick points roughly forward the ball is cut across the body instead, to the
       side the stick leans, and the player counter-leans into it off the planted
       foot (the pivot). */
    const bool chop_edge = cmd->loft_modifier && !player->prev_loft_modifier;
    player->prev_loft_modifier = cmd->loft_modifier;
    if (chop_edge && (fs_player_kick_button(cmd) == FS_KICK_NONE) &&
        (player->charge_kind == FS_KICK_NONE) && (player->chop_cooldown <= 0.0f) &&
        (ball_dist < FS_PLAYER_CONTROL_RADIUS)) {
        const HMM_Vec3 fwd_v = player->ybot.facing_dir;
        const HMM_Vec3 left_v = HMM_V3(-fwd_v.Z, 0.0f, fwd_v.X);
        HMM_Vec3 stick_v = HMM_V3(cmd->move_x, 0.0f, cmd->move_y);
        HMM_Vec3 cut;
        if (HMM_LenSqrV3(stick_v) > 1e-8f) {
            cut = SafeNormV3(stick_v);
            /* too straight to be a cut? take it across the body instead */
            if (HMM_DotV3(cut, fwd_v) > cosf(FS_PLAYER_CHOP_MIN_ANGLE)) {
                const float side = (HMM_DotV3(cut, left_v) >= 0.0f) ? 1.0f : -1.0f;
                cut = HMM_MulV3F(left_v, side);
            }
        } else {
            /* no stick: cut to the side the body is already leaning into */
            const float side = (player->ybot.lean_roll >= 0.0f) ? 1.0f : -1.0f;
            cut = HMM_MulV3F(left_v, side);
        }
        fs_player_set_roll(player, fs_player_relative_target(player, cut,
                             fs_player_speed_for_dist(FS_PLAYER_CHOP_DIST)));
        fs_player_begin_contact(player);
        player->tap_pending = false;
        player->chop_cooldown = FS_PLAYER_CHOP_COOLDOWN;
        player->chop_timer = FS_PLAYER_CHOP_TIME;
        /* counter-lean away from the cut: the pivot off the planted foot */
        player->kick_lean = (HMM_DotV3(cut, left_v) >= 0.0f) ? -FS_PLAYER_CHOP_LEAN
                                                            : FS_PLAYER_CHOP_LEAN;
    }
    /* the pivot lean relaxes once the cut is done (never during a kick) */
    if ((player->chop_timer > 0.0f) && !kicking) {
        player->chop_timer -= dt;
        player->kick_lean *= expf(-dt / 0.10f);
    }

    /* --- first touch / trap ---
       A ball is only *incoming* when it has just entered the player's reach and
       is closing on him relative to his own motion. Both conditions matter: the
       player's own dribble tap leaves the ball faster than 3 m/s, just behind or
       ahead of him, and a naive "fast ball nearby" test repeatedly cushioned it. */
    const bool ball_incoming = ball_speed > FS_PLAYER_TRAP_SPEED_MIN;
    const HMM_Vec3 ball_to_player = HMM_MulV3F(to_ball, -1.0f);   /* player - ball */
    const HMM_Vec3 relative_vel = HMM_SubV3(player->ball->vel, player->ybot.velocity);
    const float relative_closing = (ball_dist > 1e-4f)
        ? HMM_DotV3(relative_vel, HMM_MulV3F(ball_to_player, 1.0f / ball_dist))
        : 0.0f;
    const bool ball_in_reach = ball_dist < FS_PLAYER_TRAP_REACH;
    const bool ball_arriving = ball_in_reach && !player->ball_in_reach;
    if (ball_incoming && ball_arriving &&
        (relative_closing > FS_PLAYER_TRAP_CLOSING_MIN) && !player->trapping && !kicking) {
        fs_player_first_touch(player, cmd);
    }
    player->ball_in_reach = ball_in_reach;

    /* --- trap cushion: reach for an incoming ball, then give way at contact ---
       While a fast ball is closing in (outside the trap reach, so it has not arrived
       yet) the receiving foot reaches out to meet it. The impact itself sets the
       recoil in fs_player_first_touch, and the IK spring-damps the give. */
    if (player->cushion_timer <= 0.0f) {
        const bool approaching = ball_incoming && (relative_closing > FS_PLAYER_TRAP_CLOSING_MIN) &&
                                 (ball_dist > FS_PLAYER_TRAP_REACH) &&
                                 (ball_dist < FS_PLAYER_CUSHION_REACH) &&
                                 !player->trapping && !kicking;
        if (approaching) {
            const HMM_Vec3 to_ball_c = fs_player_to_ball_flat(player);
            const HMM_Vec3 fwd_c = player->ybot.facing_dir;
            const HMM_Vec3 left_c = HMM_V3(-fwd_c.Z, 0.0f, fwd_c.X);
            player->cushion_active = true;
            player->cushion_foot = (HMM_DotV3(to_ball_c, left_c) > 0.0f) ? 0 : 1;
            player->cushion_dir = SafeNormV3(to_ball_c);
            player->cushion_reach = FS_PLAYER_CUSHION_OUT;
        } else {
            player->cushion_active = false;
            player->cushion_reach = 0.0f;
        }
    }

    /* --- dribble tap on footfall ---
       Taps are stride-synced (one per footfall), which is what makes the ball
       roll in rhythm between touches. A starting player accelerates faster than
       the ball can be left, so a tap is also allowed when the ball is plainly
       falling behind -- in steady running the footfall always comes first, so
       this only affects the first stride or two. */
    const bool ball_in_control = ball_dist < FS_PLAYER_CONTROL_RADIUS;
    if (ball_in_control) {
        player->dribble_lag_timer = FS_PLAYER_DRIBBLE_LAG_GRACE;
    } else {
        player->dribble_lag_timer = fmaxf(player->dribble_lag_timer - dt, 0.0f);
    }
    const int footfall_total =
        player->ybot.feet[0].steps_taken + player->ybot.feet[1].steps_taken;
    const bool footfall_happened = footfall_total > player->last_footfall_total;
    bool ball_falling_behind = false;
    if (player->ybot.speed > 0.5f) {
        const HMM_Vec3 run_dir = SafeNormV3(player->ybot.velocity);
        const float ball_speed_along = HMM_DotV3(player->ball->vel, run_dir);
        ball_falling_behind = ball_speed_along < (player->ybot.speed - 0.10f);
    }
    if (ball_in_control && !player->trapping && !kicking &&
        (footfall_happened || ball_falling_behind) &&
        player->dribble_cooldown <= 0.0f) {
        /* Start the contact blend first: the impulse itself is deferred to the
           middle of that window (below), so the ball is never pushed a tenth of a
           second before the foot visibly arrives at it. */
        fs_player_begin_contact(player);
        /* Two strides between normal touches at steady pace, one stride when the ball
           is on the short R2 leash - but while the player is still accelerating the
           ball cannot wait two strides without leaving the control radius, so the
           stride cadence is used there too. */
        player->dribble_cooldown = (cmd->close_control || (player->ybot.speed < 3.5f))
                                 ? FS_PLAYER_CLOSE_COOLDOWN : FS_PLAYER_DRIBBLE_COOLDOWN;
        if (player->touch_timer > 0.0f) {
            player->tap_pending = true;
        }
        /* if no contact is possible this stride (the ball is beyond the foot's
           reach) nothing is pushed: the ball rolls on and the catch-up rule
           retries once it is back in range, rather than pushing thin air */
    }
    /* the deferred dribble impulse lands once the foot has had time to arrive.
       It is applied AFTER the pose update (end of this function) so the toe tested
       here is this frame's, and only when the toe really is on the ball. */
    player->last_footfall_total = footfall_total;

    /* --- Y-Bot locomotion, plus the foot-to-ball contact blend --- */
    fs_ybot_cmd_t ybot_cmd;
    ybot_cmd.move_x = cmd->move_x;
    ybot_cmd.move_y = cmd->move_y;

    /* You cannot outrun your own ball. On a sharp turn the stride tap cannot fire once
       the ball is past the control radius, so the gap only grows and the ball is lost
       for good. Ease the commanded pace off while the ball is lagging and was recently
       in control, so the ball is allowed to come back into reach. */
    /* only a ball that ran AHEAD of the player: a ball left deliberately behind him is
       his to leave, so the ease never fights a decision to run away from it */
    const HMM_Vec3 to_ball_now = fs_player_to_ball_flat(player);
    const bool turning = fabsf(player->ybot.lean_roll) > 0.10f;
    if ((player->dribble_lag_timer > 0.0f) && (ball_dist > FS_PLAYER_DRIBBLE_GAP) &&
        (turning || (HMM_DotV3(to_ball_now, player->ybot.facing_dir) > 0.0f))) {
        const float ease = ClampF(1.0f - ((ball_dist - FS_PLAYER_DRIBBLE_GAP) / 1.2f),
                                  0.25f, 1.0f);
        ybot_cmd.move_x *= ease;
        ybot_cmd.move_y *= ease;
    }
    ybot_cmd.sprint = cmd->sprint;
    ybot_cmd.close_control = cmd->close_control;

    /* the contact target tracks the live ball while a touch is running */
    if (player->touch_timer > 0.0f) {
        fs_player_aim_contact(player);
    }
    ybot_cmd.touch_active = (player->touch_timer > 0.0f);
    ybot_cmd.touch_foot = player->touch_foot;
    ybot_cmd.touch_point = HMM_AddV3(player->ybot.position, player->touch_point);
    ybot_cmd.touch_dir = player->touch_dir;
    ybot_cmd.cushion_active = player->cushion_active;
    ybot_cmd.cushion_foot = player->cushion_foot;
    ybot_cmd.cushion_dir = player->cushion_dir;
    ybot_cmd.cushion_reach = player->cushion_reach;
    /* kick pose override: the striking foot sweeps through the ball while the
       other foot plants beside it */
    ybot_cmd.kick_active = false;
    ybot_cmd.kick_foot = player->kick_foot;
    ybot_cmd.kick_point = HMM_V3(0.0f, 0.0f, 0.0f);
    ybot_cmd.kick_plant = HMM_V3(0.0f, 0.0f, 0.0f);
    ybot_cmd.kick_lean = player->kick_lean;
    ybot_cmd.kick_crouch = player->kick_crouch;
    /* header rise: ramps in for the jump and decays once the kick ends */
    {
        const float jump_target = (kicking && player->kick_header) ? player->kick_jump : 0.0f;
        player->kick_jump_cur += (jump_target - player->kick_jump_cur) * (1.0f - expf(-dt / 0.07f));
    }
    ybot_cmd.kick_jump = player->kick_jump_cur;
    if (kicking) {
        HMM_Vec3 kick_point;
        HMM_Vec3 kick_plant;
        fs_player_kick_targets(player, &kick_point, &kick_plant);
        ybot_cmd.kick_active = true;
        ybot_cmd.kick_point = kick_point;
        ybot_cmd.kick_plant = kick_plant;
        ybot_cmd.kick_lean = player->kick_lean;
    }
    /* The swing itself now animates the target (see fs_player_aim_contact), so the
       blend only has to ease the window edges in and out: a trapezoid, not the old
       sin pulse that put the foot on the ball for a couple of frames. */
    ybot_cmd.touch_weight = 0.0f;
    if (ybot_cmd.touch_active) {
        const float u = 1.0f - (player->touch_timer / FS_PLAYER_TOUCH_TIME);
        const float edge = 0.22f;
        ybot_cmd.touch_weight = ClampF(fminf(u, 1.0f - u) / edge, 0.0f, 1.0f);
        /* dip the pelvis through the swing so the leg can actually reach a ball
           half a metre ahead without the IK clamping the target short of it */
        ybot_cmd.kick_crouch = fmaxf(ybot_cmd.kick_crouch,
                                     FS_PLAYER_TOUCH_CROUCH * ybot_cmd.touch_weight);
    }
    player->close_control = cmd->close_control;
    ybot_update(&player->ybot, &ybot_cmd, dt, look_target);

    /* --- the deferred dribble impulse ---
       Applied after the pose has been solved, so the toe tested here is this
       frame's. The ball is only moved when the toe is genuinely on it: FS_PLAYER_TOUCH_CONTACT
       is the reach the swing has to achieve, and a swing that falls short leaves the
       ball alone rather than pushing thin air. The stride's catch-up rule then retries
       (the gap closes on its own because the untouched ball decelerates). */
    if (player->tap_pending) {
        const float strike_timer =
            FS_PLAYER_TOUCH_TIME * (1.0f - FS_PLAYER_TOUCH_STRIKE_PHASE);
        const int f = player->touch_foot;
        const HMM_Vec3 toe = HMM_V3(player->ybot.toe[f].X, 0.0f, player->ybot.toe[f].Z);
        const HMM_Vec3 b = HMM_V3(player->ball->pos.X, 0.0f, player->ball->pos.Z);
        const float d = HMM_LenV3(HMM_SubV3(toe, b));
        if (d <= FS_PLAYER_TOUCH_CONTACT) {
            /* the toe is on the ball: this is the touch */
            fs_player_dribble_tap(player, cmd);
            player->tap_pending = false;
        } else if (player->touch_timer <= strike_timer) {
            /* the swing reached the strike without the toe arriving (the ball rolled
               away, or the target was clamped short of it): no push this stride */
            player->tap_pending = false;
        }
    }
}

/*---------------------------------------------------------------------------
  render
---------------------------------------------------------------------------*/

void player_build_render(const fs_player_t* player, fs_rig_render_t* out) {
    ybot_build_render(&player->ybot, out);
}
/*---------------------------------------------------------------------------
  selftest
---------------------------------------------------------------------------*/

typedef struct fs_player_check_ctx_t {
    int failures;
    int checks;
} fs_player_check_ctx_t;

static void player_check(fs_player_check_ctx_t* ctx, bool ok, const char* desc) {
    ctx->checks++;
    if (!ok) {
        ctx->failures++;
        printf("  [ FAIL ] %s\n", desc);
    } else {
        printf("  [ ok   ] %s\n", desc);
    }
}

/*---------------------------------------------------------------------------
  kick self-test harness
---------------------------------------------------------------------------*/

/* Everything the M5 checks need, captured at the instant the ball is struck. */
typedef struct fs_kick_probe_t {
    bool     launched;
    float    strike_delay;      /* s from release to the strike      */
    float    speed;             /* m/s at launch                     */
    HMM_Vec3 velocity;          /* ball velocity right after strike  */
    HMM_Vec3 aim;               /* azimuth used                      */
    float    elevation;         /* rad                               */
    float    topspin;           /* rad/s                             */
    float    sidespin;          /* rad/s                             */
    float    plant_dist;        /* m, plant foot to ball (minimum)   */
    float    plant_max_move;    /* m, how far the plant foot travelled */
    float    foot_dist;         /* m, kicking foot to ball (minimum) */
    float    max_ankle_y;       /* m, highest ankle of either foot   */
    int      kick_frames;       /* frames the kick animation was active */
    float    worst_bone_error;  /* m                                 */
    float    max_lean;          /* rad                               */
    float    power_at_release;  /* 0..1                              */
} fs_kick_probe_t;

/* Runs one scripted kick: hold `button` for `hold_time`, release, then play the
   animation out while watching the strike and the pose. */
static fs_kick_probe_t fs_player_probe_kick(fs_ball_t* ball, fs_player_t* player,
                                            fs_kick_kind_t button, float hold_time,
                                            float stick_x, float stick_y, bool close_control,
                                            HMM_Vec3 ball_pos) {
    fs_kick_probe_t probe;
    memset(&probe, 0, sizeof(probe));
    probe.plant_dist = 1e9f;
    probe.foot_dist = 1e9f;
    const float dt = 1.0f / 120.0f;
    const fs_ball_params_t params = physics_ball_default_params();

    physics_ball_reset(ball, ball_pos);
    player_init(player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, ball);

    fs_player_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.move_x = stick_x;
    cmd.move_y = stick_y;
    cmd.close_control = close_control;
    switch (button) {
        case FS_KICK_PASS:    cmd.pass = true;         break;
        case FS_KICK_THROUGH: cmd.through_ball = true; break;
        case FS_KICK_CROSS:   cmd.cross_loft = true;   break;
        case FS_KICK_SHOT:    cmd.shoot = true;        break;
        case FS_KICK_CHIP:    cmd.shoot = true;        cmd.loft_modifier = true; break;
        default: break;
    }
    const int hold_steps = (int)(hold_time / dt);
    for (int i = 0; i < hold_steps; i++) {
        player_update(player, &cmd, dt, ball->pos);
        physics_ball_step(ball, &params, dt);
    }
    probe.power_at_release = player->power;
    /* release the buttons but keep the stick (and R2) where they are */
    cmd.pass = false;
    cmd.through_ball = false;
    cmd.cross_loft = false;
    cmd.shoot = false;

    const int steps = (int)((FS_PLAYER_KICK_TIME + 0.10f) / dt);
    HMM_Vec3 plant_start = HMM_V3(0.0f, 0.0f, 0.0f);
    bool plant_seen = false;
    for (int i = 0; i < steps; i++) {
        player_update(player, &cmd, dt, ball->pos);
        if (!probe.launched && player->last_kick_launched) {
            probe.launched = true;
            probe.strike_delay = (float)(i + 1) * dt;
            probe.speed = HMM_LenV3(ball->vel);
            probe.velocity = ball->vel;
            probe.aim = player->kick_aim;
            probe.elevation = player->last_kick_elevation;
            probe.topspin = player->last_kick_topspin;
            probe.sidespin = player->last_kick_sidespin;
        }
        if (player->kick_kind != FS_KICK_NONE) {
            const int kick_foot = player->kick_foot;
            const int plant_foot = 1 - kick_foot;
            /* measured relative to the BODY: a running player's plant foot must
               travel with him, so only the body-relative offset shows a swing */
            const HMM_Vec3 body = HMM_V3(player->ybot.position.X, 0.0f, player->ybot.position.Z);
            const HMM_Vec3 plant_ankle = HMM_SubV3(
                HMM_V3(player->ybot.ankle[plant_foot].X, 0.0f, player->ybot.ankle[plant_foot].Z),
                body);
            probe.kick_frames++;
            probe.max_ankle_y = fmaxf(probe.max_ankle_y,
                                      fmaxf(player->ybot.ankle[0].Y, player->ybot.ankle[1].Y));
            if (!plant_seen) {
                plant_start = plant_ankle;
                plant_seen = true;
            } else {
                probe.plant_max_move = fmaxf(probe.plant_max_move,
                                             HMM_LenV3(HMM_SubV3(plant_ankle, plant_start)));
            }
            probe.plant_dist = fminf(probe.plant_dist, HMM_LenV3(HMM_SubV3(
                HMM_V3(player->ybot.ankle[plant_foot].X, 0.0f, player->ybot.ankle[plant_foot].Z),
                HMM_V3(ball->pos.X, 0.0f, ball->pos.Z))));
            probe.foot_dist = fminf(probe.foot_dist, HMM_LenV3(HMM_SubV3(
                HMM_V3(player->ybot.ankle[kick_foot].X, 0.0f, player->ybot.ankle[kick_foot].Z),
                HMM_V3(ball->pos.X, 0.0f, ball->pos.Z))));
            const float thigh = HMM_LenV3(HMM_SubV3(player->ybot.knee[kick_foot],
                                                    player->ybot.hip[kick_foot]));
            const float calf = HMM_LenV3(HMM_SubV3(player->ybot.ankle[kick_foot],
                                                   player->ybot.knee[kick_foot]));
            probe.worst_bone_error = fmaxf(probe.worst_bone_error,
                                           fmaxf(fabsf(thigh - FS_YBOT_THIGH_LENGTH),
                                                 fabsf(calf - FS_YBOT_CALF_LENGTH)));
        }
        probe.max_lean = fmaxf(probe.max_lean, fabsf(player->kick_lean));
        physics_ball_step(ball, &params, dt);
    }
    if (probe.plant_dist > 1e8f) {
        probe.plant_dist = 0.0f;
    }
    if (probe.foot_dist > 1e8f) {
        probe.foot_dist = 0.0f;
    }
    return probe;
}

int player_ctrl_selftest(void) {
    fs_player_check_ctx_t ctx = { 0, 0 };
    fs_ball_t ball;
    fs_player_t player;
    fs_player_cmd_t cmd;
    char detail[192];
    const float dt = 1.0f / 120.0f;

    printf("=== Player control self test (Milestone 4) ===\n");

    /* 1) ball is never hard-parented: player can run away and ball stays put */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        memset(&cmd, 0, sizeof(cmd));
        cmd.move_x = 1.0f;
        for (int i = 0; i < 120; i++) {
            player_update(&player, &cmd, dt, HMM_V3(0.0f, 0.11f, 0.0f));
        }
        const float sep = HMM_LenV3(HMM_SubV3(player.ball->pos, player.ybot.position));
        player_check(&ctx, sep > 2.0f,
                     "player runs away from ball (ball not hard-parented)");
    }

    /* 2) dribble: stride-synced taps keep the ball at the feet of a running
          player. The ball must advance with him and stay inside the control
          radius -- the earlier bug was an absolute tap speed (0.83 m/s) that a
          4.6 m/s runner simply left behind. */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        const fs_ball_params_t params = physics_ball_default_params();
        memset(&cmd, 0, sizeof(cmd));
        cmd.move_x = 1.0f;
        const HMM_Vec3 ball_start = ball.pos;
        int taps = 0;
        int last_steps = 0;
        float worst_gap = 0.0f;
        for (int i = 0; i < 600; i++) {   /* 5 s at full jog */
            const int steps = player.ybot.feet[0].steps_taken + player.ybot.feet[1].steps_taken;
            if (steps > last_steps) {
                taps++;
                last_steps = steps;
            }
            player_update(&player, &cmd, dt, HMM_V3(0.0f, 0.11f, 0.0f));
            physics_ball_step(&ball, &params, dt);
            worst_gap = fmaxf(worst_gap, HMM_LenV3(fs_player_to_ball_flat(&player)));
        }
        const float ball_advance = ball.pos.X - ball_start.X;
        snprintf(detail, sizeof(detail), "dribble 5 s: %d taps, ball advanced %.2f m, "
                                         "worst gap %.2f m", taps, ball_advance, worst_gap);
        printf("     %s\n", detail);
        player_check(&ctx, taps > 2, "dribble taps fire on the stride cadence");
        player_check(&ctx, ball_advance > 5.0f,
                     "the dribbled ball advances with the running player");
        player_check(&ctx, worst_gap < 1.25f,
                     "the ball never leaves the player's control (not left behind)");
    }


    /* 3) knock-on: double-tapping R1 while sprinting kicks the ball 2.5-4.0 m
          ahead. The player is held still so the measured distance is the ball's
          own roll-out. */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        const fs_ball_params_t params = physics_ball_default_params();
        memset(&cmd, 0, sizeof(cmd));
        cmd.sprint = true;            /* R1 held, but no movement stick */

        player_update(&player, &cmd, dt, ball.pos);   /* press 1 */
        cmd.sprint = false;
        for (int i = 0; i < 4; i++) {                 /* release, inside the window */
            player_update(&player, &cmd, dt, ball.pos);
            physics_ball_step(&ball, &params, dt);
        }
        const HMM_Vec3 pre_knock = ball.pos;
        cmd.sprint = true;
        player_update(&player, &cmd, dt, ball.pos);   /* press 2 -> knock-on fires */
        cmd.sprint = false;

        for (int i = 0; i < 420; i++) {               /* let the ball roll out */
            player_update(&player, &cmd, dt, ball.pos);
            physics_ball_step(&ball, &params, dt);
        }
        const float knock_dist = HMM_LenV3(HMM_SubV3(ball.pos, pre_knock));
        snprintf(detail, sizeof(detail), "knock-on: ball travelled %.2f m", knock_dist);
        printf("     %s\n", detail);
        player_check(&ctx, knock_dist > FS_PLAYER_KNOCK_ON_MIN_DIST &&
                              knock_dist < FS_PLAYER_KNOCK_ON_MAX_DIST,
                     "knock-on kicks the ball 2.5-4.0 m ahead");
    }

    /* 4) first touch, measured at the instant the ball is touched. The R2
          dead-stop trap must absorb ~85% of the incoming kinetic energy. */
    float trap_ratio = 1.0f;
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        const float incoming_speed = 6.0f;
        const fs_ball_params_t params = physics_ball_default_params();
        memset(&cmd, 0, sizeof(cmd));
        cmd.close_control = true;      /* R2 held: dead-stop trap */
        physics_ball_launch(&ball, HMM_V3(-2.0f, FS_BALL_RADIUS, 0.0f),
                            HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f), incoming_speed, 0.0f, 0.0f, 0.0f);
        int touched = 0;
        for (int i = 0; i < 180; i++) {
            physics_ball_step(&ball, &params, dt);
            player_update(&player, &cmd, dt, ball.pos);
            if (player.trapping) {
                touched = 1;
                break;
            }
        }
        const float trap_speed = HMM_LenV3(ball.vel);
        trap_ratio = trap_speed / incoming_speed;
        const float absorbed = 1.0f - (trap_ratio * trap_ratio);
        snprintf(detail, sizeof(detail),
                 "R2 trap: %.2f m/s from %.2f m/s -> %.0f%% of the energy absorbed",
                 trap_speed, incoming_speed, (double)(absorbed * 100.0f));
        printf("     %s\n", detail);
        player_check(&ctx, touched != 0, "R2 trap triggers on an incoming pass");
        player_check(&ctx, (absorbed > 0.78f) && (absorbed < 0.92f),
                     "R2 trap absorbs ~85% of the incoming kinetic energy");
    }

    /* 5) standard touch: cushions the speed (but keeps clearly more than the
          trap) and redirects the ball into the left-stick direction */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        const float incoming_speed = 5.0f;
        const fs_ball_params_t params = physics_ball_default_params();
        memset(&cmd, 0, sizeof(cmd));
        cmd.move_y = 1.0f;             /* stick across the incoming line (+Z) */
        physics_ball_launch(&ball, HMM_V3(-1.5f, FS_BALL_RADIUS, 0.0f),
                            HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f), incoming_speed, 0.0f, 0.0f, 0.0f);
        int touched = 0;
        for (int i = 0; i < 180; i++) {
            physics_ball_step(&ball, &params, dt);
            player_update(&player, &cmd, dt, ball.pos);
            if (player.trapping) {
                touched = 1;
                break;
            }
        }
        const float touch_speed = HMM_LenV3(ball.vel);
        const float touch_ratio = touch_speed / incoming_speed;
        snprintf(detail, sizeof(detail),
                 "standard touch: %.2f m/s from %.2f m/s (%.0f%% kept), "
                 "v=(%.1f %.1f) redirected across the line",
                 touch_speed, incoming_speed, (double)(touch_ratio * 100.0f),
                 ball.vel.X, ball.vel.Z);
        printf("     %s\n", detail);
        player_check(&ctx, touched != 0, "standard touch triggers on an incoming pass");
        player_check(&ctx, touch_ratio < 0.85f, "standard touch cushions the ball speed");
        player_check(&ctx, touch_ratio > 0.40f, "standard touch does not kill the ball");
        player_check(&ctx, ball.vel.Z > fabsf(ball.vel.X),
                     "standard touch redirects the ball into the stick direction");
        player_check(&ctx, touch_ratio > (trap_ratio * 1.3f),
                     "a standard touch keeps more energy than a dead-stop trap");
    }
    /* 6) no trap when ball is slow or out of reach */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        memset(&cmd, 0, sizeof(cmd));
        cmd.close_control = true;
        physics_ball_launch(&ball, HMM_V3(-0.5f, FS_BALL_RADIUS, 0.0f),
                            HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f), 1.0f, 0.0f, 0.0f, 0.0f);
        for (int i = 0; i < 60; i++) {
            player_update(&player, &cmd, dt, ball.pos);
        }
        player_check(&ctx, !player.trapping, "slow ball does not trigger trap");

        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        cmd.close_control = true;
        physics_ball_launch(&ball, HMM_V3(-3.0f, FS_BALL_RADIUS, 0.0f),
                            HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f), 6.0f, 0.0f, 0.0f, 0.0f);
        for (int i = 0; i < 60; i++) {
            player_update(&player, &cmd, dt, ball.pos);
        }
        player_check(&ctx, !player.trapping, "out-of-reach ball does not trigger trap");
    }

    /* 7) R2 close control: the ball is shielded at the feet at a capped speed,
          with short touches, and it works while strafing in any direction */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        const fs_ball_params_t params = physics_ball_default_params();
        memset(&cmd, 0, sizeof(cmd));
        cmd.move_x = 0.60f;            /* strafe diagonally, not straight ahead */
        cmd.move_y = 0.80f;
        cmd.close_control = true;
        float max_speed = 0.0f;
        float worst_gap = 0.0f;
        for (int i = 0; i < 600; i++) {
            player_update(&player, &cmd, dt, HMM_V3(0.0f, 0.11f, 0.0f));
            physics_ball_step(&ball, &params, dt);
            max_speed = fmaxf(max_speed, player.ybot.speed);
            worst_gap = fmaxf(worst_gap, HMM_LenV3(fs_player_to_ball_flat(&player)));
        }
        snprintf(detail, sizeof(detail),
                 "close control: peak %.2f m/s (cap %.2f), worst gap %.2f m while strafing",
                 max_speed, FS_YBOT_CLOSE_CONTROL_SPEED, worst_gap);
        printf("     %s\n", detail);
        player_check(&ctx, max_speed <= FS_YBOT_CLOSE_CONTROL_SPEED + 0.1f,
                     "close control caps the speed (~2.6 m/s)");
        player_check(&ctx, worst_gap < 0.85f,
                     "close control shields the ball while strafing");
    }

    /* 8) foot-to-ball contact blend: while a touch is playing the kicking foot is
          procedurally driven onto the ball, and the reach clamp still holds so no
          bone is stretched by the blend. */
    {
        physics_ball_reset(&ball, HMM_V3(0.0f, FS_BALL_RADIUS, 0.0f));
        player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
        const fs_ball_params_t params = physics_ball_default_params();
        memset(&cmd, 0, sizeof(cmd));
        cmd.move_x = 1.0f;
        int contact_frames = 0;
        float closest = 1e9f;
        float worst_bone_error = 0.0f;
        for (int i = 0; i < 300; i++) {
            player_update(&player, &cmd, dt, HMM_V3(0.0f, 0.11f, 0.0f));
            if (player.touch_timer > 0.0f) {
                const int f = player.touch_foot;
                contact_frames++;
                const HMM_Vec3 ankle = player.ybot.ankle[f];
                closest = fminf(closest, HMM_LenV3(HMM_SubV3(HMM_V3(ankle.X, 0.0f, ankle.Z),
                                                             HMM_V3(ball.pos.X, 0.0f, ball.pos.Z))));
                const float thigh = HMM_LenV3(HMM_SubV3(player.ybot.knee[f], player.ybot.hip[f]));
                const float calf = HMM_LenV3(HMM_SubV3(player.ybot.ankle[f], player.ybot.knee[f]));
                worst_bone_error = fmaxf(worst_bone_error,
                                         fmaxf(fabsf(thigh - FS_YBOT_THIGH_LENGTH),
                                               fabsf(calf - FS_YBOT_CALF_LENGTH)));
            }
            physics_ball_step(&ball, &params, dt);
        }
        snprintf(detail, sizeof(detail),
                 "contact blend: %d frames, closest foot-to-ball %.3f m, "
                 "worst bone error %.5f m",
                 contact_frames, (double)closest, (double)worst_bone_error);
        printf("     %s\n", detail);
        player_check(&ctx, contact_frames > 5, "the foot-to-ball contact blend runs");
        player_check(&ctx, closest < 0.50f, "the kicking foot is driven onto the ball");
        player_check(&ctx, worst_bone_error < 2e-3f,
                     "the contact blend never stretches a bone (reach clamp holds)");
    }

    /* 9) power gauge: 0.08 s -> 0.0, 0.75 s -> 1.0 (AGENTS.md 5.C.5) */
    {
        const HMM_Vec3 front = HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f);
        const fs_kick_probe_t tap = fs_player_probe_kick(&ball, &player, FS_KICK_PASS,
                                                         FS_PLAYER_KICK_CHARGE_MIN, 1.0f, 0.0f,
                                                         false, front);
        const fs_kick_probe_t full = fs_player_probe_kick(&ball, &player, FS_KICK_PASS,
                                                          FS_PLAYER_KICK_CHARGE_MAX, 1.0f, 0.0f,
                                                          false, front);
        snprintf(detail, sizeof(detail), "power gauge: %.2f s -> %.2f, %.2f s -> %.2f",
                 FS_PLAYER_KICK_CHARGE_MIN, (double)tap.power_at_release,
                 FS_PLAYER_KICK_CHARGE_MAX, (double)full.power_at_release);
        printf("     %s\n", detail);
        player_check(&ctx, tap.power_at_release < 0.05f, "a 0.08 s tap leaves the gauge empty");
        player_check(&ctx, full.power_at_release > 0.95f, "a 0.75 s hold fills the gauge");
    }

    /* 10) 360 degree aiming: the azimuth is exactly the left stick at release */
    {
        const float dirs[4][2] = { { 1.0f, 0.0f }, { 0.0f, 1.0f },
                                   { -1.0f, 0.0f }, { 0.0f, -1.0f } };
        int matched = 0;
        for (int i = 0; i < 4; i++) {
            const HMM_Vec3 aim = HMM_V3(dirs[i][0], 0.0f, dirs[i][1]);
            HMM_Vec3 ball_pos = HMM_MulV3F(aim, 0.45f);
            ball_pos.Y = FS_BALL_RADIUS;
            const fs_kick_probe_t pr = fs_player_probe_kick(&ball, &player, FS_KICK_PASS,
                                                            0.30f, dirs[i][0], dirs[i][1],
                                                            false, ball_pos);
            const HMM_Vec3 heading = SafeNormV3(HMM_V3(pr.velocity.X, 0.0f, pr.velocity.Z));
            if (pr.launched && (HMM_DotV3(heading, aim) > 0.999f)) {
                matched++;
            }
        }
        player_check(&ctx, matched == 4,
                     "the launch azimuth follows the left stick through 360 degrees");
    }

    /* 11) archetype bands (AGENTS.md 5.C.5) */
    {
        const HMM_Vec3 front = HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f);
        const fs_kick_probe_t pass = fs_player_probe_kick(&ball, &player, FS_KICK_PASS,
                                                          0.75f, 1.0f, 0.0f, false, front);
        const fs_kick_probe_t through = fs_player_probe_kick(&ball, &player, FS_KICK_THROUGH,
                                                             0.75f, 1.0f, 0.0f, false, front);
        const fs_kick_probe_t cross = fs_player_probe_kick(&ball, &player, FS_KICK_CROSS,
                                                           0.75f, 1.0f, 0.0f, false, front);
        const fs_kick_probe_t shot = fs_player_probe_kick(&ball, &player, FS_KICK_SHOT,
                                                          0.75f, 1.0f, 0.0f, false, front);
        snprintf(detail, sizeof(detail),
                 "pass %.1f m/s %.1f deg | through %.1f m/s (topspin %.0f) | "
                 "cross %.1f m/s %.1f deg | shot %.1f m/s %.1f deg",
                 (double)pass.speed, RadToDeg(pass.elevation), (double)through.speed,
                 (double)through.topspin, (double)cross.speed, RadToDeg(cross.elevation),
                 (double)shot.speed, RadToDeg(shot.elevation));
        printf("     %s\n", detail);
        player_check(&ctx,
                     (pass.speed >= 10.0f) && (pass.speed <= 24.0f) &&
                     (RadToDeg(pass.elevation) <= 3.1f),
                     "ground pass: 10-24 m/s on a flat trajectory");
        player_check(&ctx, through.topspin < -1.0f,
                     "through ball: backspin so it checks for a runner");
        player_check(&ctx,
                     (RadToDeg(cross.elevation) >= 17.9f) && (RadToDeg(cross.elevation) <= 32.1f),
                     "cross: 18-32 degrees of loft");
        player_check(&ctx, (shot.speed >= 16.0f) && (shot.speed <= 33.0f),
                     "manual shot: 16-33 m/s");
        player_check(&ctx, RadToDeg(shot.elevation) < 15.0f,
                     "the driven shot stays under 15 degrees");
    }

    /* 12) the R2 finesse shot trades power for curl */
    {
        const HMM_Vec3 front = HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f);
        const fs_kick_probe_t fin = fs_player_probe_kick(&ball, &player, FS_KICK_SHOT,
                                                         0.75f, 0.30f, 0.95f, true, front);
        snprintf(detail, sizeof(detail),
                 "finesse shot: %.1f m/s (driven cap %.0f), sidespin %.0f rad/s",
                 (double)fin.speed, (double)FS_KICK_PROFILES[FS_KICK_SHOT].speed_max,
                 (double)fin.sidespin);
        printf("     %s\n", detail);
        player_check(&ctx, fin.launched, "R2 turns a shot into a finesse shot");
        player_check(&ctx, fin.speed <= (FS_KICK_PROFILES[FS_KICK_FINESSE].speed_max + 0.1f),
                     "the finesse shot is capped below the driven shot's power");
        player_check(&ctx, fabsf(fin.sidespin) > 50.0f, "the finesse shot curls (high sidespin)");
    }

    /* 12b) L2 turns a shot into a chip: high, slow, backspin */
    {
        const HMM_Vec3 front = HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f);
        const fs_kick_probe_t chip = fs_player_probe_kick(&ball, &player, FS_KICK_CHIP,
                                                         0.75f, 1.0f, 0.0f, false, front);
        snprintf(detail, sizeof(detail), "chip: %.1f m/s at %.1f deg, topspin %.0f rad/s",
                 (double)chip.speed, (double)RadToDeg(chip.elevation), (double)chip.topspin);
        printf("     %s\\n", detail);
        player_check(&ctx, chip.launched, "L2 turns a shot into a chip");
        player_check(&ctx, RadToDeg(chip.elevation) >= 30.0f, "the chip is lofted 30 deg or more");
        player_check(&ctx, chip.speed < (FS_KICK_PROFILES[FS_KICK_SHOT].speed_max - 5.0f),
                     "the chip is slower than a driven shot");
        player_check(&ctx, chip.topspin < 0.0f, "the chip carries backspin so it sits up");
    }

    /* 13) strike synchronisation, plant-foot placement and the kick pose */
    {
        const fs_kick_probe_t pr = fs_player_probe_kick(&ball, &player, FS_KICK_SHOT,
                                                        0.75f, 1.0f, 0.0f, false,
                                                        HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
        const float strike_time = FS_PLAYER_KICK_TIME * FS_PLAYER_KICK_STRIKE_PHASE;
        snprintf(detail, sizeof(detail),
                 "strike at %.3f s (kick %.2f s, strike phase %.2f -> %.3f s), plant %.2f m "
                 "(moved %.3f m), foot %.2f m, highest ankle %.2f m, bone error %.5f m, lean %.2f rad",
                 (double)pr.strike_delay, FS_PLAYER_KICK_TIME, FS_PLAYER_KICK_STRIKE_PHASE,
                 (double)strike_time, (double)pr.plant_dist, (double)pr.plant_max_move,
                 (double)pr.foot_dist, (double)pr.max_ankle_y,
                 (double)pr.worst_bone_error, (double)pr.max_lean);
        printf("     %s\n", detail);
        player_check(&ctx, pr.launched, "a kick within reach launches the ball");
        player_check(&ctx, (pr.strike_delay > 0.05f) &&
                           (fabsf(pr.strike_delay - strike_time) < 0.04f),
                     "the ball is struck at the animation's strike phase, not at release");
        player_check(&ctx, (pr.plant_dist > 0.20f) && (pr.plant_dist < 0.55f),
                     "the plant foot is placed beside the ball");
        /* regression guards for "both feet kick at once" and "feet up to hip height" */
        player_check(&ctx, pr.plant_max_move < 0.12f,
                     "only the kicking leg swings (the plant foot stays planted)");
        player_check(&ctx, pr.max_ankle_y < 0.45f,
                     "no foot is lifted towards hip height during a kick");
        player_check(&ctx, pr.foot_dist < 0.30f, "the kicking foot sweeps through the ball");
        player_check(&ctx, pr.worst_bone_error < 2e-3f,
                     "the kick pose never stretches a bone (reach clamp holds)");
        player_check(&ctx, pr.max_lean > 0.02f, "the torso counter-leans through the kick");
    }

    /* 14) a kick is only attempted when the ball is within kicking reach: an
           out-of-range press must not make the player swing at nothing */
    {
        const fs_kick_probe_t far_kick = fs_player_probe_kick(&ball, &player, FS_KICK_PASS,
                                                              0.30f, 0.0f, 0.0f, false,
                                                              HMM_V3(3.0f, FS_BALL_RADIUS, 0.0f));
        const fs_kick_probe_t near_kick = fs_player_probe_kick(&ball, &player, FS_KICK_PASS,
                                                               0.30f, 0.0f, 0.0f, false,
                                                               HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
        snprintf(detail, sizeof(detail),
                 "out-of-range press: %d kick frames, ball launched %s | in-range press: %d frames",
                 far_kick.kick_frames, far_kick.launched ? "yes" : "no", near_kick.kick_frames);
        printf("     %s\n", detail);
        player_check(&ctx, !far_kick.launched && (far_kick.kick_frames == 0),
                     "an out-of-range kick is not attempted at all (no swing, no launch)");
        player_check(&ctx, near_kick.launched && (near_kick.kick_frames > 0),
                     "the same kick lands when the ball is at the feet");
    }

    /* 15) dribbling must never cross or overlap the feet. The contact blend picks
           the foot on the ball's side, clamps the target into that foot's own
           envelope and skips the touch when the ball is out of its reach -- so a
           touch can never ask a leg to reach across the other one. (The feet may
           still close up while pivoting on a planted foot during a hard turn:
           that is the gait's turn, not the touch, so it is not asserted here.) */
    {
        const fs_ball_params_t kparams = physics_ball_default_params();
        const float stick[3][2] = { { 1.00f, 0.00f },   /* straight dribble      */
                                    { 0.60f, 0.80f },   /* R2 diagonal strafe    */
                                    { 0.20f, 1.00f } }; /* R2 lateral strafe     */
        int frames = 0;
        int crossed = 0;
        int crossed_touch = 0;
        int touch_frames = 0;
        float min_sep = 1e9f;
        float max_lat = 0.0f;
        for (int s = 0; s < 3; s++) {
            physics_ball_reset(&ball, HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
            player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
            memset(&cmd, 0, sizeof(cmd));
            cmd.move_x = stick[s][0];
            cmd.move_y = stick[s][1];
            cmd.close_control = true;
            for (int i = 0; i < 600; i++) {
                player_update(&player, &cmd, dt, ball.pos);
                physics_ball_step(&ball, &kparams, dt);
                const HMM_Vec3 a0 = player.ybot.ankle[0];
                const HMM_Vec3 a1 = player.ybot.ankle[1];
                min_sep = fminf(min_sep, HMM_LenV3(HMM_SubV3(a0, a1)));
                const HMM_Vec3 l = HMM_V3(-player.ybot.facing_dir.Z, 0.0f,
                                          player.ybot.facing_dir.X);
                const float lat0 = HMM_DotV3(HMM_SubV3(a0, player.ybot.position), l);
                const float lat1 = HMM_DotV3(HMM_SubV3(a1, player.ybot.position), l);
                const bool is_crossed = (lat0 < -0.03f) || (lat1 > 0.03f);
                crossed += is_crossed ? 1 : 0;
                if (player.touch_timer > 0.0f) {
                    touch_frames++;
                    crossed_touch += is_crossed ? 1 : 0;
                    max_lat = fmaxf(max_lat, fabsf(HMM_DotV3(player.touch_point, l)));
                }
                frames++;
            }
        }
        snprintf(detail, sizeof(detail),
                 "dribble feet: min separation %.3f m, %d/%d crossed (%d during %d touch "
                 "frames), max contact lateral %.3f m",
                 (double)min_sep, crossed, frames, crossed_touch, touch_frames,
                 (double)max_lat);
        printf("     %s\n", detail);
        player_check(&ctx, min_sep > 0.10f,
                     "dribbling never overlaps the feet (capsules stay apart)");
        player_check(&ctx, crossed_touch == 0,
                     "a contact blend never crosses a foot over the other one");
        player_check(&ctx, max_lat <= (FS_PLAYER_TOUCH_LATERAL_MAX + 1e-3f),
                     "the contact target stays inside the foot's own envelope");
    }

    /* 16) the ball is only pushed while the foot is on it, and the swing is a real leg
           swing. Two things have to hold, and the old guard only tested the first as a
           MINIMUM, which a foot flashing past the ball for two frames passed:
             - at the push itself the toe is on the ball (not just at some point)
             - the toe stays near the ball for most of the swing, so the touch is
               visible rather than a snap                                              */
    {
        const fs_ball_params_t kparams = physics_ball_default_params();
        float min_toe = 1e9f;
        float max_toe_push = 0.0f;
        int pushes = 0;
        int touch_windows = 0;
        int touch_frames = 0;
        int on_ball_frames = 0;
        for (int scenario = 0; scenario < 2; scenario++) {
            physics_ball_reset(&ball, HMM_V3(0.30f, FS_BALL_RADIUS, 0.0f));
            player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);
            memset(&cmd, 0, sizeof(cmd));
            cmd.move_x = 1.0f;
            cmd.close_control = (scenario == 1);
            for (int i = 0; i < 480; i++) {
                const HMM_Vec3 v_before = ball.vel;
                player_update(&player, &cmd, dt, ball.pos);
                const int f = player.touch_foot;
                const HMM_Vec3 toe = HMM_V3(player.ybot.toe[f].X, 0.0f,
                                            player.ybot.toe[f].Z);
                const HMM_Vec3 b = HMM_V3(ball.pos.X, 0.0f, ball.pos.Z);
                const float d = HMM_LenV3(HMM_SubV3(toe, b));
                if (HMM_LenV3(HMM_SubV3(ball.vel, v_before)) > 0.30f) {
                    pushes++;
                    max_toe_push = fmaxf(max_toe_push, d);
                }
                if (player.touch_timer > 0.0f) {
                    min_toe = fminf(min_toe, d);
                    touch_frames++;
                    if (d <= 0.20f) {
                        on_ball_frames++;
                    }
                    if (player.touch_timer > (FS_PLAYER_TOUCH_TIME - dt)) {
                        touch_windows++;
                    }
                }
                physics_ball_step(&ball, &kparams, dt);
            }
        }
        const float duty = (touch_frames > 0)
                         ? (100.0f * (float)on_ball_frames / (float)touch_frames) : 0.0f;
        snprintf(detail, sizeof(detail),
                 "dribble contact: %d pushes, %d touch windows, closest toe-to-ball "
                 "%.3f m, worst at a push %.3f m (limit %.2f), toe near the ball %.0f%% "
                 "of the swing",
                 pushes, touch_windows, (double)min_toe, (double)max_toe_push,
                 (double)FS_PLAYER_TOUCH_CONTACT, (double)duty);
        printf("     %s\n", detail);
        player_check(&ctx, pushes >= 4, "the dribble keeps pushing the ball");
        player_check(&ctx, min_toe < FS_PLAYER_TOUCH_CONTACT,
                     "the foot actually reaches the ball in every contact window");
        player_check(&ctx, max_toe_push <= (FS_PLAYER_TOUCH_CONTACT + 1e-3f),
                     "no push lands with the toe off the ball");
        player_check(&ctx, duty >= 55.0f,
                     "the toe stays on the ball through the swing (visible contact)");
    }

    /* 17) kicking uses the leg on the ball's side, and that leg never crosses the
           body centreline */
    {
        int side_ok = 0;
        int crossing_frames = 0;
        const float lats[2] = { 0.30f, -0.30f };
        for (int s = 0; s < 2; s++) {
            physics_ball_reset(&ball, HMM_V3(0.45f, FS_BALL_RADIUS, lats[s]));
            player_init(&player, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ball);   /* facing +X */
            memset(&cmd, 0, sizeof(cmd));
            cmd.shoot = true;
            for (int i = 0; i < 40; i++) {
                player_update(&player, &cmd, dt, ball.pos);
            }
            cmd.shoot = false;
            player_update(&player, &cmd, dt, ball.pos);

            const HMM_Vec3 left = HMM_V3(-player.ybot.facing_dir.Z, 0.0f,
                                         player.ybot.facing_dir.X);
            const int kick_foot = player.kick_foot;
            const float side = (kick_foot == 0) ? 1.0f : -1.0f;
            const int expected = (lats[s] > 0.0f) ? 0 : 1;
            if (kick_foot == expected) {
                side_ok++;
            }
            for (int i = 0; i < 40; i++) {
                player_update(&player, &cmd, dt, ball.pos);
                const HMM_Vec3 ankle = HMM_V3(player.ybot.ankle[kick_foot].X, 0.0f,
                                              player.ybot.ankle[kick_foot].Z);
                const float lat = HMM_DotV3(HMM_SubV3(ankle, player.ybot.position), left);
                if ((lat * side) < -0.02f) {
                    crossing_frames++;
                }
            }
        }
        snprintf(detail, sizeof(detail),
                 "kick side: %d/2 correct foot for the ball's side, %d frames crossing "
                 "the centreline", side_ok, crossing_frames);
        printf("     %s\n", detail);
        player_check(&ctx, side_ok == 2, "the kicking leg is the one on the ball's side");
        player_check(&ctx, crossing_frames == 0,
                     "the kicking leg never crosses the body centreline");
    }


    /* 18) right stick = full manual aim; another kick button cancels a shot charge */
    {
        fs_ball_t tb;
        fs_player_t tp;
        fs_player_cmd_t tc;
        const float sdt = 1.0f / 120.0f;
        physics_ball_reset(&tb, HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
        player_init(&tp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &tb);
        memset(&tc, 0, sizeof(tc));
        tc.move_x = 1.0f;       /* running +X */
        tc.aim_x = 0.0f;        /* but aiming +Z with the right stick */
        tc.aim_y = 1.0f;
        tc.shoot = true;
        for (int i = 0; i < 30; i++) {
            player_update(&tp, &tc, sdt, tb.pos);
        }
        tc.shoot = false;
        for (int i = 0; i < 40; i++) {
            player_update(&tp, &tc, sdt, tb.pos);
        }
        snprintf(detail, sizeof(detail),
                 "right-stick aim: launched (%.1f, %.1f) m/s with the move stick on +X",
                 (double)tb.vel.X, (double)tb.vel.Z);
        printf("     %s\\n", detail);
        player_check(&ctx, tb.vel.Z > 3.0f, "the right stick overrides the launch azimuth");

        physics_ball_reset(&tb, HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
        player_init(&tp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &tb);
        memset(&tc, 0, sizeof(tc));
        tc.move_x = 1.0f;
        tc.shoot = true;
        for (int i = 0; i < 30; i++) {
            player_update(&tp, &tc, sdt, tb.pos);
        }
        tc.shoot = false;
        tc.pass = true;              /* bail out of the shot */
        player_update(&tp, &tc, sdt, tb.pos);
        player_check(&ctx, tp.feints_taken == 1, "a fake shot cancels the shot charge");
    }

    /* 19) a ball arriving at chest height is volleyed: the foot rises to meet it */
    {
        fs_ball_t vb;
        fs_player_t vp;
        fs_player_cmd_t vc;
        const float vdt = 1.0f / 120.0f;
        physics_ball_reset(&vb, HMM_V3(0.45f, 1.00f, 0.0f));
        player_init(&vp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &vb);
        memset(&vc, 0, sizeof(vc));
        vc.shoot = true;
        for (int i = 0; i < 30; i++) {
            vb.pos = HMM_V3(0.45f, 1.00f, 0.0f);
            vb.vel = HMM_V3(0.0f, 0.0f, 0.0f);
            player_update(&vp, &vc, vdt, vb.pos);
        }
        vc.shoot = false;
        float top = 0.0f;
        for (int i = 0; i < 40; i++) {
            vb.pos = HMM_V3(0.45f, 1.00f, 0.0f);
            vb.vel = HMM_V3(0.0f, 0.0f, 0.0f);
            player_update(&vp, &vc, vdt, vb.pos);
            top = fmaxf(top, vp.ybot.ankle[vp.kick_foot].Y);
        }
        snprintf(detail, sizeof(detail),
                 "volley: kick height %.2f m, kicking ankle reaches %.2f m",
                 (double)vp.kick_height, (double)top);
        printf("     %s\\n", detail);
        player_check(&ctx, vp.kick_height > 0.5f, "an airborne ball is struck at its height");
        player_check(&ctx, top > 0.5f, "the kicking foot rises to a chest-high ball");
        /* the same ball a little higher is a header: the pelvis rises and the feet stay
           planted instead of swinging at it */
        physics_ball_reset(&vb, HMM_V3(0.45f, 1.80f, 0.0f));
        player_init(&vp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &vb);
        memset(&vc, 0, sizeof(vc));
        vc.shoot = true;
        for (int i = 0; i < 30; i++) {
            vb.pos = HMM_V3(0.45f, 1.80f, 0.0f);
            vb.vel = HMM_V3(0.0f, 0.0f, 0.0f);
            player_update(&vp, &vc, vdt, vb.pos);
        }
        vc.shoot = false;
        bool saw_header = false;
        float head_top = 0.0f;
        for (int i = 0; i < 40; i++) {
            vb.pos = HMM_V3(0.45f, 1.80f, 0.0f);
            vb.vel = HMM_V3(0.0f, 0.0f, 0.0f);
            player_update(&vp, &vc, vdt, vb.pos);
            saw_header = saw_header || vp.kick_header;
            head_top = fmaxf(head_top, vp.ybot.head.Y);
        }
        snprintf(detail, sizeof(detail), "header: recognised %d, head reaches %.2f m",
                 (int)saw_header, (double)head_top);
        printf("     %s\\n", detail);
        player_check(&ctx, saw_header, "a ball above volley height is headed");
        player_check(&ctx, head_top > 1.72f, "the head rises to meet a high ball");
    }

    /* 20) aerial control: a ball arriving at chest height is cushioned out of the air */
    {
        fs_ball_t ab;
        fs_player_t ap;
        fs_player_cmd_t ac;
        const float adt = 1.0f / 120.0f;
        const fs_ball_params_t aparams = physics_ball_default_params();
        physics_ball_reset(&ab, HMM_V3(1.60f, 1.00f, 0.0f));
        ab.vel = HMM_V3(-6.0f, 0.0f, 0.0f);
        player_init(&ap, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &ab);
        memset(&ac, 0, sizeof(ac));
        ab.at_rest = false;   /* reset leaves the ball sleeping */
        float after = 0.0f;
        for (int i = 0; i < 240; i++) {
            player_update(&ap, &ac, adt, ab.pos);
            if ((ap.aerial_controls > 0) && (after == 0.0f)) {
                after = HMM_LenV3(HMM_V3(ab.vel.X, 0.0f, ab.vel.Z));
            }
            physics_ball_step(&ab, &aparams, adt);
        }
        snprintf(detail, sizeof(detail),
                 "aerial control: %d control(s), horizontal pace 6.00 -> %.2f m/s, ball at "
                 "x %.2f y %.2f",
                 ap.aerial_controls, (double)after, (double)ab.pos.X, (double)ab.pos.Y);
        printf("     %s\\n", detail);
        player_check(&ctx, ap.aerial_controls == 1, "a chest-high ball is controlled");
        player_check(&ctx, after < 2.5f, "aerial control kills the horizontal pace");
    }

    /* 21) super cancel: R1 + R2 aborts a shot charge without launching */
    {
        fs_ball_t cb;
        fs_player_t cp;
        fs_player_cmd_t cc;
        const float cdt = 1.0f / 120.0f;
        physics_ball_reset(&cb, HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
        player_init(&cp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &cb);
        memset(&cc, 0, sizeof(cc));
        cc.shoot = true;
        for (int i = 0; i < 30; i++) {
            player_update(&cp, &cc, cdt, cb.pos);
        }
        cc.shoot = false;
        cc.sprint = true;
        cc.close_control = true;   /* R1 + R2 */
        player_update(&cp, &cc, cdt, cb.pos);
        player_check(&ctx, cp.super_cancels == 1, "R1+R2 super-cancels a shot charge");
    }

    /* 22) L2 chop: the ball is cut 45-90 degrees off the facing in one motion */
    {
        fs_ball_t cb;
        fs_player_t cp;
        fs_player_cmd_t cc;
        const float cdt = 1.0f / 120.0f;
        physics_ball_reset(&cb, HMM_V3(0.45f, FS_BALL_RADIUS, 0.0f));
        cb.at_rest = false;
        player_init(&cp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &cb);
        memset(&cc, 0, sizeof(cc));
        cc.move_y = 1.0f;            /* the cut goes across: 90 degrees off the facing */
        cc.loft_modifier = true;     /* L2, no kick button */
        player_update(&cp, &cc, cdt, cb.pos);
        const HMM_Vec3 v = cb.vel;
        const float ang = RadToDeg(acosf(ClampF(v.X / (HMM_LenV3(v) + 1e-5f), -1.0f, 1.0f)));
        snprintf(detail, sizeof(detail),
                 "L2 chop: ball cut %.1f deg off the facing at %.1f m/s",
                 (double)ang, (double)HMM_LenV3(v));
        printf("     %s\n", detail);
        player_check(&ctx, (ang >= 44.0f) && (ang <= 90.5f),
                     "L2 cuts the ball 45-90 degrees off the facing");
        player_check(&ctx, cp.chop_timer > 0.0f, "the chop drives a planted-foot pivot lean");
    }

    /* 23) trap cushion: the receiving foot reaches for an incoming ball, then gives
           way under the impact (spring-damped in the IK) */
    {
        fs_ball_t cb;
        fs_player_t cp;
        fs_player_cmd_t cc;
        const fs_ball_params_t ckp = physics_ball_default_params();
        const float cdt = 1.0f / 120.0f;
        physics_ball_reset(&cb, HMM_V3(3.0f, FS_BALL_RADIUS, 0.0f));
        cb.at_rest = false;
        cb.vel = HMM_V3(-8.0f, 0.0f, 0.0f);   /* driven straight at the player */
        player_init(&cp, HMM_V3(0.0f, 0.0f, 0.0f), 0.0f, &cb);
        memset(&cc, 0, sizeof(cc));
        float reach_max = 0.0f;
        float recoil_min = 0.0f;
        for (int i = 0; i < 120; i++) {
            player_update(&cp, &cc, cdt, cb.pos);
            reach_max = fmaxf(reach_max, cp.ybot.cushion);
            recoil_min = fminf(recoil_min, cp.ybot.cushion);
            physics_ball_step(&cb, &ckp, cdt);
        }
        snprintf(detail, sizeof(detail),
                 "trap cushion: foot reached %.3f m out, gave %.3f m back",
                 (double)reach_max, (double)-recoil_min);
        printf("     %s\n", detail);
        player_check(&ctx, reach_max > 0.05f,
                     "the receiving foot reaches out for an incoming ball");
        player_check(&ctx, recoil_min < -0.05f,
                     "the receiving foot gives way under the impact");
    }
    printf("    %d checks, %d failures\n", ctx.checks, ctx.failures);
    return ctx.failures;
}


