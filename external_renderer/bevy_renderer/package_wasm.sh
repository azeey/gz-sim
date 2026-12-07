#!/usr/bin/env bash
set -euo pipefail

# Build size-optimized Bevy 0.20 WebGPU Wasm package (`pkg/gz_bevy_renderer.{js,wasm,d.ts}`)
# using Cargo's `[profile.wasm-release]` (`opt-level = "z"`, fat LTO, `strip = "symbols"`,
# `panic = "abort"`) followed by modern Binaryen `wasm-opt -Oz` (when available).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
export PATH="/opt/homebrew/bin:${HOME}/.cargo/bin:${HOME}/.local/bin:${PATH}"

wasm-pack build "${SCRIPT_DIR}" \
  --target web \
  --profile wasm-release \
  --no-opt

WASM_FILE="${SCRIPT_DIR}/pkg/gz_bevy_renderer_bg.wasm"
WASM_OPT=""
if [[ -x "${WS_ROOT}/scratch/emsdk/upstream/bin/wasm-opt" ]]; then
  WASM_OPT="${WS_ROOT}/scratch/emsdk/upstream/bin/wasm-opt"
elif command -v wasm-opt >/dev/null 2>&1; then
  WASM_OPT="$(command -v wasm-opt)"
fi

if [[ -n "${WASM_OPT}" && -f "${WASM_FILE}" ]]; then
  TMP_OUT="${WASM_FILE}.opt"
  # Enable only standard browser-supported Wasm proposals (avoid --all-features
  # which emits experimental compact-imports rejected by Chrome).
  "${WASM_OPT}" -Oz --strip-debug --strip-producers \
    --enable-bulk-memory \
    --enable-bulk-memory-opt \
    --enable-nontrapping-float-to-int \
    --enable-sign-ext \
    --enable-mutable-globals \
    --enable-multivalue \
    --enable-reference-types \
    --enable-simd \
    "${WASM_FILE}" -o "${TMP_OUT}"
  mv "${TMP_OUT}" "${WASM_FILE}"
fi

RAW_BYTES="$(wc -c < "${WASM_FILE}" | tr -d ' ')"
GZ_BYTES="$(gzip -c "${WASM_FILE}" | wc -c | tr -d ' ')"
printf "[bevy-wasm] Ready: %s (raw=%s bytes, gzip=%s bytes)\n" "${WASM_FILE}" "${RAW_BYTES}" "${GZ_BYTES}"
