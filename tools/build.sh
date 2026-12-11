#!/usr/bin/env bash
set -euo pipefail
if command -v rustup >/dev/null 2>&1; then
  export PATH="$(dirname "$(rustup which rustc)"):$HOME/.cargo/bin:$PATH"
fi
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
cargo test --release -p dbd-core
wasm-pack build --release --target web --out-dir ../../web/pkg crates/dbd-wasm
rm -f web/pkg/.gitignore
echo "Built web/pkg successfully."

