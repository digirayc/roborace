#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
lib="$1"
dump="$(mktemp)"
trap 'rm -f "$dump"' EXIT
objdump -d "$lib" > "$dump"
if grep -E -i '(^|[[:space:]])(fmadd|fmsub|fnmadd|fnmsub|fmla|fmls|vfmadd|vfmsub|vfnmadd|vfnmsub)' "$dump"; then
    echo "fused multiply-add instruction found" >&2
    exit 1
fi
echo "disassembly: no fused multiply-add instructions"
