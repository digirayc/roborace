#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
lib="$1"
status=0

is_core_name()
{
    case "$1" in
        rc_*|rcm_*) return 0 ;;
        *) return 1 ;;
    esac
}

is_compiler_support()
{
    case "$1" in
        memcpy|memset|__stack_chk_fail|__stack_chk_guard) return 0 ;;
        *) return 1 ;;
    esac
}

# Defined global names must be rc_ or rcm_ only.
nm -g --defined-only "$lib" | while read -r addr type name rest; do
    case "$addr" in
        *:|"") continue ;;
    esac
    if [ -z "${name:-}" ]; then
        name="$type"
        type="$addr"
    fi
    name="${name%%@*}"
    if ! is_core_name "$name"; then
        echo "exported symbol is not on the allowlist: $name" >&2
        exit 1
    fi
done || status=1

# Undefined names may be rc_, rcm_, or a short compiler-support list.
nm -u "$lib" | while read -r type name rest; do
    case "$type" in
        *:|"") continue ;;
    esac
    if [ "$type" != "U" ] && [ "$type" != "u" ] && [ "$type" != "w" ]; then
        name="$type"
    fi
    name="${name%%@*}"
    if [ -z "$name" ]; then
        continue
    fi
    if is_core_name "$name" || is_compiler_support "$name"; then
        continue
    fi
    echo "undefined symbol is not on the allowlist: $name" >&2
    exit 1
done || status=1

if [ "$status" -ne 0 ]; then
    exit 1
fi
echo "nm: exported and undefined symbols are on the allowlist"
