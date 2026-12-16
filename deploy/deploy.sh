#!/usr/bin/env bash
# From a development machine: build the bridge, copy it and the deploy files to the
# TemuCore, and run install.sh there. Usage: deploy/deploy.sh [user@host]
set -euo pipefail

target="${1:-systemcore@robot.local}"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
triple=aarch64-unknown-linux-musl

cargo build --release -p temucore-gyro-bridge --target "$triple" --manifest-path "$root/Cargo.toml"

stage="$(mktemp -d)"
trap 'rm -rf "$stage"' EXIT
cp "$root/target/$triple/release/temucore-gyro-bridge" \
   "$root/deploy/install.sh" "$root/deploy/99-temucore-gyro.rules" "$root/deploy/temucore-gyro.service" \
   "$stage/"

ssh "$target" 'rm -rf /tmp/temucore-gyro && mkdir -p /tmp/temucore-gyro'
scp "$stage"/* "$target:/tmp/temucore-gyro/"
ssh -t "$target" 'sudo /tmp/temucore-gyro/install.sh'
