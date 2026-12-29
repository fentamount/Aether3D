#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SHADER_DIR="$ROOT_DIR/engine/engine_vulkan/shaders"
OUTPUT_DIR="$ROOT_DIR/app/src/main/assets/shaders"
mkdir -p "$OUTPUT_DIR"

find_glslc() {
    if [[ -n "${GLSLC:-}" ]]; then
        if [[ -x "$GLSLC" ]]; then printf '%s\n' "$GLSLC"; return 0; fi
        if command -v "$GLSLC" >/dev/null 2>&1; then command -v "$GLSLC"; return 0; fi
        echo "ERROR: GLSLC is set but not executable or not on PATH: $GLSLC" >&2
        return 1
    fi

    if command -v glslc >/dev/null 2>&1; then
        command -v glslc
        return 0
    fi

    if [[ -n "${ANDROID_NDK_HOME:-}" && -d "$ANDROID_NDK_HOME/shader-tools" ]]; then
        local candidate
        candidate="$(find "$ANDROID_NDK_HOME/shader-tools" -type f -name glslc -print -quit 2>/dev/null || true)"
        if [[ -n "$candidate" && -x "$candidate" ]]; then printf '%s\n' "$candidate"; return 0; fi
    fi

    echo "ERROR: glslc not found. Add it to PATH or set ANDROID_NDK_HOME/GLSLC." >&2
    return 1
}

GLSLC_BIN="$(find_glslc)"
printf 'Using glslc: %s\n' "$GLSLC_BIN"
"$GLSLC_BIN" --version

shaders=(
    workbench.vert
    workbench.frag
    grid.vert
    grid.frag
    overlay.vert
    overlay.frag
)

for shader in "${shaders[@]}"; do
    source="$SHADER_DIR/$shader"
    output="$OUTPUT_DIR/$shader.spv"
    if [[ ! -s "$source" ]]; then
        echo "ERROR: Shader source is missing or empty: $source" >&2
        exit 1
    fi
    printf 'Compiling %s -> %s\n' "$shader" "$output"
    "$GLSLC_BIN" --target-env=vulkan1.1 "$source" -o "$output"
    if [[ ! -s "$output" ]]; then
        echo "ERROR: glslc did not produce a non-empty output: $output" >&2
        exit 1
    fi
    size="$(wc -c < "$output" | tr -d '[:space:]')"
    if (( size < 20 || size % 4 != 0 )); then
        echo "ERROR: Invalid SPIR-V byte length ($size): $output" >&2
        exit 1
    fi
    magic="$(od -An -tx4 -N4 "$output" | tr -d '[:space:]')"
    if [[ "$magic" != "07230203" ]]; then
        echo "ERROR: Invalid SPIR-V magic '$magic': $output" >&2
        exit 1
    fi
    printf 'OK: %s (%s bytes, SPIR-V magic verified)\n' "$output" "$size"
done

printf 'Successfully compiled all %s Vulkan 1.1 shaders.\n' "${#shaders[@]}"
