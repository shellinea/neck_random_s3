#!/bin/sh
# Only restore an explicitly named scratch *.c copy; do not modify either project.
set -eu
[ "$#" -eq 1 ] || { echo 'Usage: ROLLBACK.sh path/to/scratch.c' >&2; exit 2; }
here=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
source=$(CDPATH='' cd -- "$here/../main" && pwd -P)/neck_random.c
case "$1" in *.c) ;; *) echo 'Target copy must end in .c' >&2; exit 2;; esac
target_dir=$(CDPATH='' cd -- "$(dirname -- "$1")" && pwd -P)
target=$target_dir/$(basename -- "$1")
[ "$source" != "$target" ] || { echo 'Refusing to write the original source' >&2; exit 2; }
[ ! -L "$target" ] || { echo 'Refusing a symlink target' >&2; exit 2; }
test -f "$target" || { echo 'Create a scratch copy first' >&2; exit 2; }
tmp=$(mktemp "$target_dir/.neck-rollback.XXXXXX")
trap 'rm -f -- "$tmp"' EXIT HUP INT TERM
cp -- "$source" "$tmp"
mv -f -- "$tmp" "$target"
cmp -s -- "$source" "$target"
printf 'Restored C reference bytes: %s\n' "$target"
