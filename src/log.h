#ifndef FS_LOG_H
#define FS_LOG_H

/*
    log.h -- shared logging callback for sokol_app.h and sokol_gfx.h.

    Both `sapp_logger` and `sg_logger` share the exact same callback signature,
    so a single plain-C function (implemented in main.c) can be plugged into
    sapp_desc.logger.func and sg_desc.logger.func. Without a logging callback
    both libraries are completely silent (they would swallow shader compile
    errors and validation messages), so this is deliberately always wired up.
*/

#include <stdint.h>

void fs_log(const char* tag,
            uint32_t log_level,          /* 0=panic, 1=error, 2=warning, 3=info */
            uint32_t log_item_id,
            const char* message_or_null,
            uint32_t line_nr,
            const char* filename_or_null,
            void* user_data);

#endif /* FS_LOG_H */
