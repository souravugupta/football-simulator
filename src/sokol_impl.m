/*
    sokol_impl.m -- the single Sokol implementation translation unit.

    This file is compiled as Objective-C with ARC because Sokol's Metal backend
    and Apple's frameworks are Objective-C based. It contains no gameplay,
    physics or IK code: those stay strictly C11 (AGENTS.md section 2.1).
*/

#define SOKOL_IMPL
/* the build script passes -DSOKOL_METAL; guard so this unit also compiles if
   it is ever compiled standalone */
#ifndef SOKOL_METAL
#define SOKOL_METAL
#endif

#import "sokol_app.h"
#import "sokol_gfx.h"
#import "sokol_glue.h"
#import "sokol_time.h"

#include "sokol_shape.h"
