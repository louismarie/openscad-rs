#!/usr/bin/env bash
set -euo pipefail

cargo build --locked --release -p openscad_rs-cli -p openscad_rs-parity
BIN="${CARGO_TARGET_DIR:-target}/release/openscad-rs"

echo "==> Benchmarking $BIN on parity fixtures"
"$BIN" --version
"${CARGO_TARGET_DIR:-target}/release/openscad_rs-parity" bench
