#!/bin/sh
set -eu
baseline=before_monitor_sweep_grades.c
case "${1-}" in
  --no-sweep-tempo) baseline=before_sweep_tempo.c; shift;;
  --no-upper-sweep) baseline=before_upper_sweep.c; shift;;
  --manual-boot) baseline=before_autoplay_boot.c; shift;;
  --pre-measured) baseline=before_measured_motifs.c; shift;;
  --motifs1310) baseline=before_motifs_center1500.c; shift;;
  --upper-mirror) baseline=before_motifs.c; shift;;
  --upper-align) baseline=before_upper_mirror.c; shift;;
  --no-upper-align) baseline=before_upper_face.c; shift;;
  --center1800) baseline=before_center1310.c; shift;;
  --monitor-center) baseline=before_center1800.c; shift;;
  --right-sweep) baseline=before_monitor_center.c; shift;;
  --yaw-max) baseline=before_right_sweep.c; shift;;
  --balanced) baseline=before_yaw_max.c; shift;;
  --recalibrated) baseline=before_balanced.c; shift;;
  --auto-demo) baseline=before_recalibration.c; shift;;
  --keys) baseline=before_auto_demo.c; shift;;
  --smooth) baseline=before_action_keys.c; shift;;
  --v8) baseline=baseline.c; shift;;
esac
[ "$#" -eq 1 ] || { printf '%s\n' 'Usage: ROLLBACK.sh [--manual-boot|--pre-measured|--motifs1310|--upper-mirror|--upper-align|--no-upper-align|--center1800|--monitor-center|--right-sweep|--yaw-max|--balanced|--recalibrated|--auto-demo|--keys|--smooth|--v8] TARGET_COPY' >&2; exit 2; }
here=$(CDPATH= cd "$(dirname "$0")" && pwd)
case "$1" in -*) target="./$1";; *) target="$1";; esac
[ -f "$target" ] || { printf '%s\n' 'Target must be an existing copy.' >&2; exit 2; }
cp "$here/$baseline" "$target"
