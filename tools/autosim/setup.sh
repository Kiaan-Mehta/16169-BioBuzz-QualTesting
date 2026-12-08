#!/bin/sh
# One-time: fetch the Pedro Pathing and Ivy sources the simulator compiles against (same versions as the robot).
set -e
cd "$(dirname "$0")"
mkdir -p .deps
[ -d .deps/PedroPathing ] || git clone -q --depth 1 --branch v3.0.2 https://github.com/Pedro-Pathing/PedroPathing .deps/PedroPathing
[ -d .deps/Ivy ] || git clone -q --depth 1 --branch v1.1.1 https://github.com/Pedro-Pathing/Ivy .deps/Ivy
echo "ok: .deps ready"
