#ifndef FS_INPUT_H
#define FS_INPUT_H

/*
    input.h -- pure C11 input state shared by the macOS gamepad bridge
    (src/input_macos.m) and the keyboard fallback living in src/main.c.

    Controller mapping follows AGENTS.md section 5.C:

      left stick             360 degree movement intent
      right stick            manual aiming / first-touch direction
      R1  (rightShoulder)    sprint
      R2  (rightTrigger)     close control (analog 0..1)
      L2  (leftTrigger)      manual modifier (analog 0..1)
      L1  (leftShoulder)     recentre the broadcast camera behind the player
      A / Cross              pass
      Y / Triangle           through ball
      B / Circle             cross / lofted pass
      X / Square             shoot
      Select / Share         debug overlay (same as the Tab key)

    Nothing here touches sokol_gfx or sokol_app, so the input state is pure C11
    and can be driven headlessly (the self test exercises a scripted command
    stream instead of a device).
*/

#include <stdbool.h>

typedef struct fs_input_t {
    /* analog axes: already dead-zoned and normalised to [-1, 1] */
    float move_x;               /* left stick: +1 = right, +1 = forward */
    float move_y;
    float aim_x;                /* right stick */
    float aim_y;
    float close_control;        /* R2 analog 0..1 */
    float manual_modifier;      /* L2 analog 0..1 */

    bool sprint;                /* R1 */
    bool recentre_camera;       /* L1 */
    bool pass;                  /* A / Cross */
    bool through_ball;          /* Y / Triangle */
    bool cross_loft;            /* B / Circle */
    bool shoot;                 /* X / Square */
    bool debug_overlay;         /* Select / Share */

    bool connected;             /* true while a gamepad supplies this state */
    const char* device_name;    /* informational, owned by the input module */
} fs_input_t;

/* stick magnitude under which the axis is treated as centred */
#define FS_INPUT_DEADZONE 0.18f
/* analog trigger value above which the modifier counts as pressed */
#define FS_INPUT_TRIGGER_THRESHOLD 0.35f

/* Zeroes every field (including connected/device_name). */
void fs_input_reset(fs_input_t* input);

/*
    Polls the connected GameController devices (DualSense / DualShock, Xbox,
    MFi) and fills `input`. Implemented in src/input_macos.m. When no gamepad is
    attached `input->connected` stays false and the caller falls back to the
    keyboard.
*/
void fs_input_poll(fs_input_t* input);

#endif /* FS_INPUT_H */
