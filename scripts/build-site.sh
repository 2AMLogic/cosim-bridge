#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}"
DIST_DIR="$ROOT/site/dist"

echo "[build-site] compiling cosim-bridge-wasm (wasm32-wasip1 --release)..."
RUSTFLAGS="${RUSTFLAGS:-} -C strip=symbols" \
  cargo build --manifest-path "$ROOT/Cargo.toml" \
    -p cosim-bridge-wasm \
    --target wasm32-wasip1 \
    --release

WASM_BIN="$TARGET_DIR/wasm32-wasip1/release/cosim_bridge_wasm.wasm"
if [[ ! -f "$WASM_BIN" ]]; then
  echo "[build-site] error: expected WASM artifact at $WASM_BIN" >&2
  exit 1
fi

rm -rf "$DIST_DIR"
mkdir -p "$DIST_DIR/assets/wasm" "$DIST_DIR/assets/brand"

cp "$ROOT/site/index.html" "$DIST_DIR/index.html"
cp "$ROOT/site/404.html" "$DIST_DIR/404.html"
cp "$ROOT/site/assets/styles.css" "$DIST_DIR/assets/styles.css"
cp "$ROOT/site/assets/workbench.js" "$DIST_DIR/assets/workbench.js"
cp "$ROOT/site/assets/workbench-worker.js" "$DIST_DIR/assets/workbench-worker.js"
cp "$ROOT/site/assets/brand/"*.webp "$DIST_DIR/assets/brand/"
cp "$WASM_BIN" "$DIST_DIR/assets/wasm/cosim_bridge_wasm.wasm"

WASM_BYTES="$(wc -c < "$DIST_DIR/assets/wasm/cosim_bridge_wasm.wasm" | tr -d ' ')"
echo "[build-site] staged $DIST_DIR (cosim_bridge_wasm.wasm: ${WASM_BYTES} bytes)"
