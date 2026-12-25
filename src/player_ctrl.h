#ifndef FS_PLAYER_CTRL_H
#define FS_PLAYER_CTRL_H

/*
    player_ctrl.h -- PES 2013 "FullControl" player-ball interface (AGENTS.md
    section 5.C, Milestone 4).

    Wraps the procedural Y-Bot (ik_ybot.c) and connects it to the shared ball
    (physics_ball.c) with:

      * discrete, stride-synced dribble taps -- the ball is never hard-parented
        to the feet; each tap is a small impulse that pushes the ball ahead
        along the left-stick vector
      * R1 sprint knock-on (double-tap R1, or right-stick flick while sprinting)
        kicks the ball 2.5-4.0 m ahead into open space
      * R2 close control / shielding -- 360° omnidirectional movement at a
        capped speed, short touches, torso shielded toward the goal
      * dynamic first touch / trapping of incoming passes (speed > 3.0 m/s)
        entering the player's reach (< 1.1 m)

    Nothing here touches sokol_gfx or sokol_app: the module is pure C11 and is
    exercised headlessly by player_ctrl_selftest().
*/

#include <stdbool.h>
#include "HandmadeMath.h"
#include "ik_ybot.h"
#include "physics_ball.h"

/* ---- control radius tuning (AGENTS.md 5.C.2, 5.C.4) ---- */
#define FS_PLAYER_CONTROL_RADIUS      0.85f   /* m: ball is "at the feet" */
#define FS_PLAYER_DRIBBLE_LAG_GRACE    1.5f    /* s: how long the ball still counts as
                                                   ours for the pace easing         */
/* Touches are stride-synced (AGENTS.md 5.C.2/5.C.3): a normal dribble takes a medium
   touch every TWO strides, pushing the ball ~0.5-0.7 m ahead, while R2 close control
   takes a micro-touch every stride and keeps it ~0.35 m ahead. The cooldowns are the
   stride periods in question and are never shorter than one swing. */
#define FS_PLAYER_DRIBBLE_GAP         0.50f   /* m: dribble setpoint ahead of the player */
#define FS_PLAYER_CLOSE_GAP           0.35f   /* m: shorter R2 close-control setpoint */
#define FS_PLAYER_DRIBBLE_CYCLE       0.62f   /* s: two strides the tap corrects over */
#define FS_PLAYER_DRIBBLE_COOLDOWN    0.62f   /* s: min time between normal taps (2 strides) */
#define FS_PLAYER_CLOSE_COOLDOWN      0.30f   /* s: min time between R2 micro-touches (1 stride) */
#define FS_PLAYER_KNOCK_ON_DIST       3.25f   /* m: knock-on kick distance   */
#define FS_PLAYER_KNOCK_ON_MIN_DIST   2.50f   /* m: minimum knock-on distance */
#define FS_PLAYER_KNOCK_ON_MAX_DIST   4.00f   /* m: maximum knock-on distance */

/* L2 chop (AGENTS.md 5.C): a sharp cut into the space beside a defender. L2 with a
   stick direction, no kick button held: the ball is cut 45-90 degrees off the facing
   and the player pivots on the planted foot (counter-lean) into the cut. */
#define FS_PLAYER_CHOP_DIST           1.60f   /* m the ball is cut into            */
#define FS_PLAYER_CHOP_COOLDOWN       0.50f   /* s between cuts                    */
#define FS_PLAYER_CHOP_MIN_ANGLE      0.785f  /* rad: a cut is >= 45 deg off facing */
#define FS_PLAYER_CHOP_LEAN           0.20f   /* rad: counter-lean into the cut    */
#define FS_PLAYER_CHOP_TIME           0.30f   /* s the pivot lean lasts            */
#define FS_PLAYER_KNOCK_ON_WINDOW     0.35f   /* s: double-tap R1 window     */
#define FS_PLAYER_TRAP_REACH          1.10f   /* m: can trap balls this close */
#define FS_PLAYER_TRAP_SPEED_MIN      3.00f   /* m/s: ball must be this fast */
/* Aerial control: a first touch on a ball above this height is cushioned against the
   body (chest/knee) instead of being trapped on the ground. */
#define FS_PLAYER_AERIAL_MIN_HEIGHT   0.35f   /* m */
#define FS_PLAYER_AERIAL_KEEP_H       0.10f   /* fraction of horizontal pace kept */
/* A ball only counts as *incoming* if it is closing on the player at least this
   fast. Without it the player's own dribble tap (which leaves the ball moving
   faster than 3 m/s, just ahead of him) would be mistaken for a pass and
   repeatedly cushioned. */
#define FS_PLAYER_TRAP_CLOSING_MIN    2.50f   /* m/s closing speed */
#define FS_PLAYER_TRAP_ENERGY_KEEP    0.15f   /* R2 trap keeps 15% (~85% kill) */
#define FS_PLAYER_TOUCH_CUSHION       0.70f   /* standard touch keeps 70%   */
/* Trap cushion: the receiving foot reaches OUT toward an incoming ball once it is
   inside the reach radius, then gives way (recoils) under the impact in proportion to
   the incoming energy. The IK solves the offset as a critically damped spring. */
#define FS_PLAYER_CUSHION_REACH       2.40f   /* m: start reaching inside this  */
#define FS_PLAYER_CUSHION_OUT         0.18f   /* m: how far the foot reaches out */
#define FS_PLAYER_CUSHION_RECOIL      0.30f   /* m: recoil at a full-power pass  */
#define FS_PLAYER_CUSHION_SPEED_REF   14.0f   /* m/s: speed that gives full recoil */
#define FS_PLAYER_CUSHION_TIME        0.30f   /* s: how long the give lasts      */
/* Duration of the procedural foot-to-ball touch (s). This is a real leg swing, not a
   pose blend: the old 0.12 s window drove the ankle from wherever the gait had it
   onto the ball and straight back out, so the toe was on the ball for as little as
   five frames and the ball read as pushed by nothing. Shaped like the kick below:
   wind-up -> drive -> strike -> follow-through. */
#define FS_PLAYER_TOUCH_TIME          0.30f
/* The contact blend only ever moves a foot inside its OWN envelope, so a touch
   can never ask a leg to reach across the other one:
     - the foot is chosen by the ball's side (dead-band for a ball dead ahead)
     - the ankle target's lateral offset is clamped to that foot's side
     - the target is stored body-relative, so a deferred impulse still lands on
       the ball the player is actually standing next to                           */
#define FS_PLAYER_TOUCH_DEADBAND      0.08f   /* m, centreline dead-band        */
#define FS_PLAYER_TOUCH_LATERAL_MAX   0.42f   /* m, max lateral contact offset  */
#define FS_PLAYER_TOUCH_FWD_MIN      (-0.55f) /* m, contact band along facing (a ball
                                                 that slipped behind is recoverable) */
#define FS_PLAYER_TOUCH_FWD_MAX       0.75f
/* The dribble impulse is applied only after the foot has had time to arrive, so
   the toe must have swept through the ball (radius 0.11 + margin). Asserted by the
   self test as "the foot actually reaches the ball". */
#define FS_PLAYER_TOUCH_CONTACT       0.16f   /* m, toe-to-ball for a push      */
/* The swing itself. Offsets are measured from the ball along the player->ball line,
   positive = behind the ball (toward the player), so the ankle travels
   BACK -> CONTACT_OFF -> -FOLLOW: it winds up behind the ball, drives the toe through
   the surface and follows through past it. */
#define FS_PLAYER_TOUCH_STRIKE_PHASE  0.45f   /* swing phase at the moment of contact */
#define FS_PLAYER_TOUCH_BACK          0.450f  /* m: ankle wind-up behind the ball */
#define FS_PLAYER_TOUCH_CONTACT_OFF   0.280f  /* m: ankle behind the ball at contact */
#define FS_PLAYER_TOUCH_FOLLOW        0.160f  /* m: ankle past the ball after the strike */
#define FS_PLAYER_TOUCH_FOLLOW_LIFT   0.130f  /* m: foot lift on the follow-through */
#define FS_PLAYER_TOUCH_CROUCH        0.050f  /* m: pelvis dip so the leg can reach */

/* ---- kick / power gauge tuning (AGENTS.md 5.C.5) ---- */
#define FS_PLAYER_KICK_CHARGE_MIN     0.08f   /* s hold -> power 0.0            */
#define FS_PLAYER_KICK_CHARGE_MAX     0.75f   /* s hold -> power 1.0            */
#define FS_PLAYER_KICK_TIME           0.30f   /* s: whole kick animation        */
#define FS_PLAYER_KICK_STRIKE_PHASE   0.45f   /* animation phase at first contact */
#define FS_PLAYER_KICK_RADIUS         1.25f   /* m: the ball must be this close  */
#define FS_PLAYER_AIM_DEADZONE        0.30f   /* right stick dead-zone for manual aim */
#define FS_PLAYER_KICK_REACH          0.75f   /* m: ... and this close to the chosen
                                                 foot's own hip, or no kick is
                                                 attempted at all (no crossed leg) */
#define FS_PLAYER_VOLLEY_MAX_HEIGHT   1.60f   /* m: above this the ball is not struck */
#define FS_PLAYER_HEADER_MIN_HEIGHT   1.35f   /* m: above this the ball is headed */
#define FS_PLAYER_HEADER_MAX_HEIGHT   2.10f   /* m: above this nothing is attempted */
#define FS_PLAYER_POWER_RING_RADIUS   0.62f   /* m: power gauge ring around the feet */
#define FS_PLAYER_AIM_LINE_LENGTH     7.0f    /* m: base length of the aim indicator */
#define FS_PLAYER_AIM_FADE_TIME       0.45f   /* s: how long the aim line lingers    */
/* Kick pose geometry. The pelvis drops so the standing leg can plant beside the
   ball and the kicking leg can sweep through it without the IK clamping either
   at full reach (a standing figure is already at ~99% of its leg reach). */
#define FS_PLAYER_KICK_CROUCH         0.090f  /* m: pelvis drop during a kick */
#define FS_PLAYER_PLANT_LATERAL       0.320f  /* m: plant foot beside the ball */
#define FS_PLAYER_PLANT_FORWARD       0.180f  /* m: plant foot ahead of the body */
#define FS_PLAYER_KICK_BACK           0.500f  /* m: wind-up reach behind the ball */
#define FS_PLAYER_KICK_CONTACT        0.150f  /* m: ankle offset at contact    */
#define FS_PLAYER_KICK_FOLLOW         0.200f  /* m: follow-through past the ball */
#define FS_PLAYER_KICK_FOLLOW_LIFT    0.220f  /* m: foot lift on the follow-through */

/* Kick archetypes (AGENTS.md 5.C.5). */
typedef enum fs_kick_kind_t {
    FS_KICK_NONE = 0,
    FS_KICK_PASS,       /* A / Cross    : low, crisp, slight topspin          */
    FS_KICK_THROUGH,    /* Y / Triangle : backspin so it checks for a runner  */
    FS_KICK_CROSS,      /* B / Circle   : high, curled by the wind-up         */
    FS_KICK_SHOT,       /* X / Square   : driven, elevation from the pull-back*/
    FS_KICK_FINESSE,    /* X + R2      : controlled, reduced power, curled    */
    FS_KICK_CHIP,       /* X + L2      : high, slow, backspin over a keeper */
    FS_KICK_KIND_COUNT
} fs_kick_kind_t;

/* How the launch elevation is chosen for an archetype. */
typedef enum fs_kick_elev_mode_t {
    FS_ELEV_POWER = 0,   /* the power gauge alone drives it (pass / through / cross) */
    FS_ELEV_DEFLECT      /* power plus the stick's deflection amount (driven shots) */
} fs_kick_elev_mode_t;

typedef struct fs_kick_profile_t {
    const char* name;
    float speed_min, speed_max;   /* m/s                       */
    float elev_min, elev_max;     /* radians                   */
    fs_kick_elev_mode_t elev_mode;
    float spin_top;               /* rad/s (constant)          */
    float spin_side_max;          /* rad/s, scaled by the wind-up curl */
} fs_kick_profile_t;

extern const fs_kick_profile_t FS_KICK_PROFILES[FS_KICK_KIND_COUNT];

/* Human-readable archetype name (for logs / debug prints). */
const char* player_kick_name(fs_kick_kind_t kind);

/* Public wrapper for the --shots table: launch elevation at a given charge. */
float player_kick_elevation(fs_kick_kind_t kind, float power);

/* Movement intent built by the app from gamepad/keyboard, passed to the player. */
typedef struct fs_player_cmd_t {
    float move_x;               /* -1..1, world +X (already camera-relative -> world) */
    float move_y;               /* -1..1, world +Z */
    bool  sprint;               /* R1 */
    bool  close_control;        /* R2 held */
    /* Kick buttons (wired now, fired in M5): */
    bool  pass;                 /* A / Cross   -- ground pass        */
    bool  through_ball;         /* Y / Triangle -- through ball      */
    bool  cross_loft;           /* B / Circle  -- lofted pass / cross */
    bool  shoot;                /* X / Square  -- manual shot        */
    bool  loft_modifier;        /* L2 / O      -- chip modifier      */
    /* right stick / Q E T G: full manual aim. Outside the dead-zone it overrides
       the movement stick (world space, already camera-relative like move_x/y). */
    float aim_x;                /* -1..1, world +X */
    float aim_y;                /* -1..1, world +Z */
} fs_player_cmd_t;

/* Public player state. The ybot is embedded; the ball is shared (not owned). */
typedef struct fs_player_t {
    fs_ybot_t   ybot;
    fs_ball_t*  ball;           /* the shared simulation ball */

    /* dribble */
    float       dribble_cooldown; /* s remaining before the next tap */
    float       dribble_dir_x;    /* aim direction of the last tap   */
    float       dribble_dir_z;
    bool        tap_pending;      /* impulse waiting for the foot to arrive */

    /* knock-on */
    float       knock_on_timer;   /* s remaining before knock-on fires */
    float       knock_on_dir_x;
    float       knock_on_dir_z;
    bool        knock_on_pending; /* double-tap detected, awaiting fire */
    int         last_r1_press;    /* frame of last R1 press (for double tap) */

    /* close control */
    bool        close_control;    /* R2 held this frame */

    /* first touch / trap */
    bool        trapping;         /* in a trap sequence */
    float       trap_timer;       /* s remaining in the trap */
    HMM_Vec3    trap_target;      /* where the ball should settle */
    bool        ball_in_reach;    /* was the ball inside the trap reach last step */

    /* trap cushion (first touch): the receiving foot reaches for the incoming ball
       and gives way under the impact, proportional to the incoming energy */
    bool        cushion_active;
    int         cushion_foot;     /* 0 = left, 1 = right */
    HMM_Vec3    cushion_dir;      /* world unit: player -> ball */
    float       cushion_reach;    /* m, desired extension (+ out, - recoil) */
    float       cushion_timer;    /* s remaining in the recoil */

    /* L2 chop */
    bool        prev_loft_modifier;
    float       chop_cooldown;    /* s until the next cut is allowed */
    float       chop_timer;       /* s remaining of the pivot lean   */

    /* foot-to-ball contact blend (drives the kicking foot onto the ball) */
    int         touch_foot;       /* 0 = left, 1 = right */
    float       touch_timer;      /* s remaining in the contact window */
    HMM_Vec3    touch_point;      /* ankle target where the foot meets the ball,
                                     stored BODY-RELATIVE so the deferred impulse
                                     lands on the ball the player is actually at */
    HMM_Vec3    touch_dir;        /* player -> ball at the contact (the foot turns) */

    /* ---- Milestone 5: kick charging, power gauge and the kick animation ---- */
    fs_kick_kind_t charge_kind;   /* button being charged (FS_KICK_NONE = idle) */
    float       charge_time;      /* s the button has been held                  */
    float       power;            /* 0..1 power gauge                            */
    float       curl_sum;         /* wind-up lateral deflection accumulator      */
    float       curl_time;        /* s of wind-up sampled                        */
    float       curl;             /* averaged lateral deflection (-1..1)         */
    HMM_Vec3    charge_ref;       /* facing captured when the wind-up began      */
    HMM_Vec3    aim;              /* current aim direction (unit, XZ)            */
    float       aim_fade;         /* s remaining on the aim indicator            */

    fs_kick_kind_t kick_kind;     /* animation in progress (FS_KICK_NONE = idle) */
    float       kick_timer;       /* s into the kick animation                   */
    bool        kick_struck;      /* the impulse has been applied                */
    int         kick_foot;        /* 0 = left, 1 = right                         */
    HMM_Vec3    kick_aim;         /* aim captured at release                     */
    HMM_Vec3    kick_ball;        /* ball offset from the body, frozen at release */
    float       kick_power;       /* power captured at release                   */
    float       kick_deflect;     /* stick deflection magnitude at release       */
    float       kick_height;      /* m: ball height at the strike (volley)       */
    bool        kick_header;      /* the strike is a header, not a kick          */
    float       kick_jump;        /* m, pelvis rise the header needs             */
    float       kick_jump_cur;    /* m, smoothed pelvis rise                     */
    float       dribble_lag_timer; /* s: ball recently in control (pace easing) */
    float       kick_lean;        /* torso counter-lean for this kick            */
    float       kick_crouch;      /* smoothed pelvis drop (loaded during wind-up) */
    int         aerial_controls;  /* balls cushioned out of the air */

    /* diagnostics, also used by the self test */
    int         kicks_taken;
    int         feints_taken;   /* fake shots pulled off (charge cancelled) */
    int         super_cancels;  /* R1+R2 charge aborts */
    fs_kick_kind_t last_kick_kind;
    bool        last_kick_launched;
    float       last_kick_speed;
    float       last_kick_elevation;
    float       last_kick_topspin;
    float       last_kick_sidespin;

    /* internal: footfall / double-tap tracking */
    int         last_footfall_total; /* total steps at last dribble check */
    float       r1_press_timer;    /* s since last R1 press (knock-on detect) */
    bool        r1_was_pressed;    /* previous-frame R1 state */
} fs_player_t;

/* Places the player at rest at `position` (y forced to 0), sharing `ball`. */
void player_init(fs_player_t* player, HMM_Vec3 position, float facing_yaw,
                 fs_ball_t* ball);

/* Advances the player one fixed substep: reads intent, applies dribble /
   knock-on / trap impulses to the shared ball, then runs the Y-Bot gait and
   IK pose. `look_target` is where the head looks (the ball). `dt` must be
   the fixed simulation step (1/120 s). */
void player_update(fs_player_t* player, const fs_player_cmd_t* cmd, float dt,
                   HMM_Vec3 look_target);

/* Fills the render instance list from the solved Y-Bot pose. */
void player_build_render(const fs_player_t* player, fs_rig_render_t* out);

/* Headless verification: dribble cadence, knock-on distance, trap energy
   absorption, ball never hard-parented, foot-tap timing. Prints a report and
   returns the number of failed checks (0 == everything passed). */
int player_ctrl_selftest(void);

#endif /* FS_PLAYER_CTRL_H */
