#!/bin/sh
set -eu
baseline=before_right_sweep.c
case "${1-}" in
  --balanced) baseline=before_yaw_max.c; shift;;
  --recalibrated) baseline=before_balanced.c; shift;;
  --auto-demo) baseline=before_recalibration.c; shift;;
  --keys) baseline=before_auto_demo.c; shift;;
  --smooth) baseline=before_action_keys.c; shift;;
  --v8) baseline=baseline.c; shift;;
esac
[ "$#" -eq 1 ] || { printf '%s\n' 'Usage: ROLLBACK.sh [--balanced|--recalibrated|--auto-demo|--keys|--smooth|--v8] TARGET_COPY' >&2; exit 2; }
here=$(CDPATH= cd "$(dirname "$0")" && pwd)
case "$1" in -*) target="./$1";; *) target="$1";; esac
[ -f "$target" ] || { printf '%s\n' 'Target must be an existing copy.' >&2; exit 2; }
cp "$here/$baseline" "$target"
