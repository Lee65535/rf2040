#!/bin/sh
# SPDX-License-Identifier: MIT
# codegen_baseline.sh - build the codegen-identity baseline (docs/m3-design.md §12.3, review fix S1 finding 15).
#
# usage: sh tools/codegen_baseline.sh <empty destination dir>
#
# Extract firmware from the release tag, then build the demo variants at
# both clock ratios. RF2040_CODEGEN_REV selects another baseline.
# Use the resulting objects with:
#   RF2040_CODEGEN_BASE=<dest>/firmware ./build.sh all
set -e
dest=${1:-}
if [ -z "$dest" ]; then
  echo "usage: sh tools/codegen_baseline.sh <empty destination dir>" >&2
  exit 2
fi
rev=${RF2040_CODEGEN_REV:-1.0.0}
root=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$dest"
if [ -n "$(ls -A "$dest")" ]; then
  echo "codegen_baseline.sh: $dest is not empty" >&2
  exit 2
fi
git -C "$root" archive "$rev" firmware | tar -x -C "$dest"   # from the repository top: paths keep firmware/
cd "$dest/firmware"
# The archive contains only firmware. Reuse the original SDK and toolchain.
export RF2040_PICO_SDK_PATH="${RF2040_PICO_SDK_PATH:-$root/pico-sdk}"
export RF2040_TOOL_ROOT="${RF2040_TOOL_ROOT:-$root/tool}"
unset RF2040_CODEGEN_BASE RF2040_BUILD_ROOT RF2040_BUILD_DIR
export RF2040_CODEGEN_SKIP=1 RF2040_RATIOS="${RF2040_RATIOS:-25 10}"
RF2040_VARIANTS="reader tag mf1 felica tagfelica iso14b tag14b iso15693 tag15693" sh ./build.sh all
echo
echo "baseline $rev ready: RF2040_CODEGEN_BASE=$dest/firmware"
