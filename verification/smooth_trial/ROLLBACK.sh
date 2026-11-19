#!/bin/sh
set -eu
[ "$#" -eq 1 ] || { printf '%s\n' 'Usage: ROLLBACK.sh TARGET_COPY' >&2; exit 2; }
here=$(CDPATH= cd "$(dirname "$0")" && pwd)
case "$1" in -*) target="./$1";; *) target="$1";; esac
[ -f "$target" ] || { printf '%s\n' 'Target must be an existing copy.' >&2; exit 2; }
cp "$here/baseline.c" "$target"
