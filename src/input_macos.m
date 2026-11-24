/*
    input_macos.m -- Apple GameController bridge.

    Compiled as Objective-C with ARC like the rest of the macOS glue. It polls
    [GCController controllers] once per frame (no value-change handler blocks,
    no notification plumbing, which keeps the lifetime story trivial) and maps
    every DualSense / DualShock / Xbox / MFi pad onto the pure C11 fs_input_t
    declared in src/input.h. All gameplay code stays C11.
*/

#import <Foundation/Foundation.h>
#import <GameController/GameController.h>

#include <math.h>
#include <string.h>

#include "input.h"

/* dead-zone with a smooth re-scale so there is no jump at the threshold */
static float fs_input_apply_deadzone(float value) {
    const float magnitude = fabsf(value);
    if (magnitude <= FS_INPUT_DEADZONE) {
        return 0.0f;
    }
    const float scaled = (magnitude - FS_INPUT_DEADZONE) / (1.0f - FS_INPUT_DEADZONE);
    return (value < 0.0f) ? -scaled : scaled;
}

void fs_input_reset(fs_input_t* input) {
    if (input != NULL) {
        memset(input, 0, sizeof(*input));
    }
}

/* vendorName lives in an autoreleased NSString, so copy it once */
static char g_device_name[64];

void fs_input_poll(fs_input_t* input) {
    if (input == NULL) {
        return;
    }
    fs_input_reset(input);

    NSArray<GCController*>* controllers = [GCController controllers];
    if (controllers.count == 0) {
        return;
    }
    GCController* controller = controllers.firstObject;
    input->connected = true;
    g_device_name[0] = '\0';
    if (controller.vendorName != nil) {
        strncpy(g_device_name, controller.vendorName.UTF8String, sizeof(g_device_name) - 1);
        g_device_name[sizeof(g_device_name) - 1] = '\0';
    }
    input->device_name = g_device_name;

    GCExtendedGamepad* pad = controller.extendedGamepad;
    if (pad != nil) {
        /* thumbsticks: value on average jitter around zero, hence the dead-zone */
        input->move_x = fs_input_apply_deadzone((float)pad.leftThumbstick.xAxis.value);
        input->move_y = fs_input_apply_deadzone((float)pad.leftThumbstick.yAxis.value);
        input->aim_x = fs_input_apply_deadzone((float)pad.rightThumbstick.xAxis.value);
        input->aim_y = fs_input_apply_deadzone((float)pad.rightThumbstick.yAxis.value);

        input->sprint = pad.rightShoulder.isPressed;
        input->recentre_camera = pad.leftShoulder.isPressed;
        input->close_control = (float)pad.rightTrigger.value;
        input->manual_modifier = (float)pad.leftTrigger.value;

        input->pass = pad.buttonA.isPressed;
        input->through_ball = pad.buttonY.isPressed;
        input->cross_loft = pad.buttonB.isPressed;
        input->shoot = pad.buttonX.isPressed;
        return;
    }

    /* Siri-style micro gamepad: d-pad only, mapped onto the same intent */
    GCMicroGamepad* micro = controller.microGamepad;
    if (micro != nil) {
        const float dx = (micro.dpad.right.isPressed ? 1.0f : 0.0f) -
                         (micro.dpad.left.isPressed ? 1.0f : 0.0f);
        const float dy = (micro.dpad.up.isPressed ? 1.0f : 0.0f) -
                         (micro.dpad.down.isPressed ? 1.0f : 0.0f);
        input->move_x = dx;
        input->move_y = dy;
        input->pass = micro.buttonA.isPressed;
        input->shoot = micro.buttonX.isPressed;
        return;
    }
}
