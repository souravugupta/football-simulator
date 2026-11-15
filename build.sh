#!/usr/bin/env bash
#
# build.sh -- self-bootstrapping build script for the PES 2013 inspired
#             procedural football prototype.
#
# Zero-install mandate: only Xcode Command Line Tools (clang + curl + the
# macOS system SDK) are required. No Homebrew, no CMake, no Python, no
# sokol-shdc. Single-header dependencies are fetched once into deps/.
#
# Usage:
#   ./build.sh              fetch missing headers (if any) and build
#   ./build.sh --deps-only  only fetch/cache the single-header dependencies
#
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

DEPS_DIR="deps"
BUILD_DIR="build"
OUT="$BUILD_DIR/football_simulator"

mkdir -p "$DEPS_DIR" "$BUILD_DIR"

# ---------------------------------------------------------------------------
# Single-header dependency fetcher
#
# A dependency is described by a "spec" of the form
#     owner/repo@ref/path/to/file.h
# which expands to both a canonical raw.githubusercontent.com URL and a
# jsDelivr mirror URL (used as a fallback, since raw.githubusercontent.com
# can be slow or rate-limited).
# ---------------------------------------------------------------------------
fetch() {
    local name="$1" spec="$2" min_size="$3"
    local target="$DEPS_DIR/$name"

    if [ -f "$target" ] && [ "$(wc -c < "$target" | tr -d ' ')" -ge "$min_size" ]; then
        echo "  [cached]   $name ($(wc -c < "$target" | tr -d ' ') bytes)"
        return 0
    fi

    local raw_spec="${spec/@//}"
    local urls=(
        "https://raw.githubusercontent.com/$raw_spec"
        "https://cdn.jsdelivr.net/gh/$spec"
    )

    echo "  [fetch]    $name"
    local url
    for url in "${urls[@]}"; do
        # -f: fail (non-zero) on HTTP errors, -L: follow redirects,
        # --retry*: ride out transient network hiccups, -o: write atomically.
        if curl -fsSL --retry 3 --retry-delay 2 --retry-connrefused \
                --max-time 180 -o "$target.tmp" "$url"; then
            local size
            size="$(wc -c < "$target.tmp" | tr -d ' ')"
            if [ "$size" -ge "$min_size" ]; then
                mv "$target.tmp" "$target"
                echo "             <- $url ($size bytes)"
                return 0
            fi
            echo "             ! $url returned only $size bytes, trying next mirror" >&2
        else
            echo "             ! download failed: $url" >&2
        fi
        rm -f "$target.tmp"
    done

    echo "ERROR: unable to download deps/$name" >&2
    echo "       Tried:" >&2
    for url in "${urls[@]}"; do echo "         $url" >&2; done
    exit 1
}

echo "== Football Simulator build =="
echo "-- dependencies ($DEPS_DIR/)"

# Dependencies are pinned to exact revisions: the renderer relies on specific
# behaviour of this sokol revision (sg_shader_desc.vertex_func/fragment_func,
# view-based bindings, the SG_PIXELFORMAT_NONE depth-only pipeline rule and the
# "_main" Metal entry point default). Tracking a moving branch would eventually
# break the build silently. The same files are vendored in git, so a fresh
# checkout builds offline; the fetch below only runs if deps/ is missing.
SOKOL_REV="93aa187b5d387cc24b7290b3ca3f13f61e139e7c"   # 2026-11-10
HMM_REV="661fef0893bccfe30342049e848b8d54e7430234"

# sokol (https://github.com/floooh/sokol)
fetch sokol_app.h   "floooh/sokol@$SOKOL_REV/sokol_app.h"          200000
fetch sokol_gfx.h   "floooh/sokol@$SOKOL_REV/sokol_gfx.h"          400000
fetch sokol_glue.h  "floooh/sokol@$SOKOL_REV/sokol_glue.h"           1000
fetch sokol_time.h  "floooh/sokol@$SOKOL_REV/sokol_time.h"           5000
fetch sokol_shape.h "floooh/sokol@$SOKOL_REV/util/sokol_shape.h"    40000

# HandmadeMath (https://github.com/HandmadeMath/HandmadeMath)
fetch HandmadeMath.h "HandmadeMath/HandmadeMath@$HMM_REV/HandmadeMath.h" 100000

if [ "${1:-}" = "--deps-only" ]; then
    echo "-- deps only, skipping compile"
    exit 0
fi

# NOTE: sokol_log.h is intentionally *not* needed: the project provides its own
# logging callback (src/log.h, implemented in src/main.c) which is plugged into
# sapp_desc.logger.func and sg_desc.logger.func. Without a logging callback
# sokol would be completely silent, so this is wired up from day one.

echo "-- compiling"

# -std=c11        : pure C11 for all simulation/rendering code
# -Wall -Wextra   : strict warning set
# -Werror         : zero-warning policy (AGENTS.md section 2.5)
# -fobjc-arc      : required by the Sokol Metal backend (src/sokol_impl.m) and
#                   Apple's framework interop; harmless for the C11 units.
# -DSOKOL_METAL   : select the native Metal backend
# shellcheck disable=SC2046
clang -std=c11 -O2 -g -Wall -Wextra -Werror -fobjc-arc \
    -DSOKOL_METAL -Ideps -Isrc \
    src/*.c src/*.m \
    -framework Cocoa -framework QuartzCore -framework Metal \
    -framework MetalKit -framework GameController \
    -o "$OUT"

echo "-- built $OUT"
