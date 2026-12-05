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

/* Starts the foot-to-ball contact blend on whichever foot is nearer the ball, so
   the kicking foot is procedurally driven onto the contact point. The ankle is
   placed one foot-length behind the ball (towards the player) so the foot's toe
   reaches it. */
static void fs_player_begin_contact(fs_player_t* p) {
    const HMM_Vec3 ball_flat = HMM_V3(p->ball->pos.X, 0.0f, p->ball->pos.Z);
    const HMM_Vec3 foot0 = HMM_V3(p->ybot.feet[0].position.X, 0.0f, p->ybot.feet[0].position.Z);
    const HMM_Vec3 foot1 = HMM_V3(p->ybot.feet[1].position.X, 0.0f, p->ybot.feet[1].position.Z);
    const float d0 = HMM_LenV3(HMM_SubV3(ball_flat, foot0));
    const float d1 = HMM_LenV3(HMM_SubV3(ball_flat, foot1));
    p->touch_foot = (d0 <= d1) ? 0 : 1;

    /* step back from the ball towards the body so the toe, not the ankle, lands */
    HMM_Vec3 back = SafeNormV3(HMM_SubV3(HMM_V3(p->ybot.position.X, 0.0f, p->ybot.position.Z),
                                         ball_flat));
    if (HMM_LenSqrV3(back) < 1e-8f) {
        back = HMM_MulV3F(p->ybot.facing_dir, -1.0f);
    }
    const HMM_Vec3 ankle = HMM_AddV3(ball_flat, HMM_MulV3F(back, FS_YBOT_FOOT_LENGTH * 0.75f));
    p->touch_point = HMM_V3(ankle.X, FS_YBOT_ANKLE_HEIGHT, ankle.Z);
    p->touch_timer = FS_PLAYER_TOUCH_TIME;
}

/*---------------------------------------------------------------------------
  dribble tap
---------------------------------------------------------------------------*/

/* On a footfall, push the ball so that it settles roughly
   FS_PLAYER_DRIBBLE_GAP metres ahead along the stick direction. The push is
   expressed as a *correction* applied over one stride rather than a fixed speed:
   a blind "+0.8 m/s" tap made the ball creep steadily away from a running player
   (each tap reset the ball faster than him and the drift never cancelled). */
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
    fs_player_begin_contact(p);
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
static void fs_player_first_touch(fs_player_t* p, const fs_player_cmd_t* cmd) {
    const HMM_Vec3 vel = p->ball->vel;
    const float speed = HMM_LenV3(vel);
    if (speed < 1e-4f) {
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
    fs_player_begin_contact(p);
    p->trapping = true;
    p->trap_timer = 0.5f;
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
        (relative_closing > FS_PLAYER_TRAP_CLOSING_MIN) && !player->trapping) {
        fs_player_first_touch(player, cmd);
    }
    player->ball_in_reach = ball_in_reach;

    /* --- dribble tap on footfall ---
       Taps are stride-synced (one per footfall), which is what makes the ball
       roll in rhythm between touches. A starting player accelerates faster than
       the ball can be left, so a tap is also allowed when the ball is plainly
       falling behind -- in steady running the footfall always comes first, so
       this only affects the first stride or two. */
    const bool ball_in_control = ball_dist < FS_PLAYER_CONTROL_RADIUS;
    const int footfall_total =
        player->ybot.feet[0].steps_taken + player->ybot.feet[1].steps_taken;
    const bool footfall_happened = footfall_total > player->last_footfall_total;
    bool ball_falling_behind = false;
    if (player->ybot.speed > 0.5f) {
        const HMM_Vec3 run_dir = SafeNormV3(player->ybot.velocity);
        const float ball_speed_along = HMM_DotV3(player->ball->vel, run_dir);
        ball_falling_behind = ball_speed_along < (player->ybot.speed - 0.10f);
    }
    if (ball_in_control && !player->trapping &&
        (footfall_happened || ball_falling_behind) &&
        player->dribble_cooldown <= 0.0f) {
        fs_player_dribble_tap(player, cmd);
        player->dribble_cooldown = FS_PLAYER_DRIBBLE_COOLDOWN;
    }
    player->last_footfall_total = footfall_total;

    /* --- Y-Bot locomotion, plus the foot-to-ball contact blend --- */
    fs_ybot_cmd_t ybot_cmd;
    ybot_cmd.move_x = cmd->move_x;
    ybot_cmd.move_y = cmd->move_y;
    ybot_cmd.sprint = cmd->sprint;
    ybot_cmd.close_control = cmd->close_control;
    ybot_cmd.touch_active = (player->touch_timer > 0.0f);
    ybot_cmd.touch_foot = player->touch_foot;
    ybot_cmd.touch_point = player->touch_point;
    /* ramp the blend in and out across the contact window so the foot eases onto
       the ball instead of snapping to it */
    ybot_cmd.touch_weight = 0.0f;
    if (ybot_cmd.touch_active) {
        const float u = 1.0f - (player->touch_timer / FS_PLAYER_TOUCH_TIME);
        ybot_cmd.touch_weight = sinf(FS_PI * ClampF(u, 0.0f, 1.0f));
    }
    player->close_control = cmd->close_control;
    ybot_update(&player->ybot, &ybot_cmd, dt, look_target);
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

    printf("    %d checks, %d failures\n", ctx.checks, ctx.failures);
    return ctx.failures;
}
