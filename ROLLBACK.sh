#!/bin/sh
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
BASE="$HERE/verification/baseline.c"
if [ "$#" -eq 2 ] && [ "$1" = "--previous-committed" ]; then
    BASE="$HERE/verification/before_random_v7.c"
    shift
fi
[ "$#" -eq 1 ] || { echo "usage: ROLLBACK.sh [--previous-committed] TARGET_COPY" >&2; exit 2; }
cp "$BASE" "$1"
