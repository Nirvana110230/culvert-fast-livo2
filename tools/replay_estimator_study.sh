#!/usr/bin/env bash
set -eo pipefail

if [[ $# != 5 ]]; then
  printf 'usage: %s <A|B|C|candidate|native-offsets> <mapping-elf> <p1-yaml> <bag> <new-output-dir>\n' "$0" >&2
  exit 2
fi
mode=$1
binary=$(realpath -e "$2")
source_config=$(realpath -e "$3")
bag=$(realpath -e "$4")
output=$(realpath -m "$5")
case "$mode" in A|B|C|candidate|native-offsets) ;; *) exit 2 ;; esac
test -x "$binary"
test -f "$bag/metadata.yaml"
mkdir "$output"
cd "$output"
mkdir -p Log/{result,pcd,colmap}
cp "$source_config" input.yaml
sha256sum "$binary" "$source_config" "$bag/metadata.yaml" > inputs.sha256

unset STUDY_MUTE_VISION STUDY_PREFIX_SECONDS FAST_LIVO2_SESSION_ID FAST_LIVO2_GRAVITY_DIR
export FAST_LIVO2_OFFLINE_BAG="$bag"
export FAST_LIVO_DIAGNOSTICS_DIR="$PWD/timing"
export FAST_LIVO_KEYFRAMES="$PWD/keyframes"
export FAST_LIVO2_ESTIMATOR_TRACE=1
if [[ $mode == B ]]; then export STUDY_MUTE_VISION=1; fi
ros_options=()
if [[ $mode == C ]]; then ros_options+=(-p common.img_en:=0); fi
if [[ $mode == candidate ]]; then
  ros_options+=(-p "vio.min_update_patches:=${FAST_LIVO2_STUDY_MIN_PATCHES:-16}")
fi
if [[ $mode == native-offsets ]]; then ros_options+=(-p preprocess.preserve_livox_offsets:=true); fi
printf 'mode=%s\nstart_stamp=%s\nimu_start_stamp=%s\nunpaced=%s\nros_options=%s\n' "$mode" \
  "${FAST_LIVO2_OFFLINE_START_STAMP:-}" "${FAST_LIVO2_OFFLINE_IMU_START_STAMP:-}" \
  "${FAST_LIVO2_OFFLINE_UNPACED:-}" "${ros_options[*]}" > replay.env
exec "$binary" --ros-args --params-file input.yaml "${ros_options[@]}" > mapping.log 2>&1
