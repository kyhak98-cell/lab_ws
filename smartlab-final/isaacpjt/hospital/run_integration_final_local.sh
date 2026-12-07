#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
  sim)
    shift
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --integration-cctv "$@"
    ;;
  integrated)
    shift
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --integrated-handoff "$@"
    ;;
  integrated2)
    shift
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --integrated-handoff --logs-only "$@"
    ;;
  handoff)
    shift
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --handoff-test "$@"
    ;;
  lab-unit)
    shift
    usd=("$HOME"/isaacsim/extscache/omni.usd.libs-*)
    archive=("$HOME"/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle)
    PYTHONPATH="${usd[0]}:${archive[0]}" LD_LIBRARY_PATH="${usd[0]}/bin" \
      exec "${ISAAC_SIM_ROOT:-$HOME/isaacsim}/kit/python/bin/python3" "$root/test_lab_a_actions.py" "$@"
    ;;
  lab-action)
    shift
    if [[ ${1:-} == --help || ${1:-} == -h ]]; then
      exec bash "$root/v5_light_zip/open_v5_light.sh" --help
    fi
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --no-cctv --lab-action "$@"
    ;;
  lab-extract)
    shift
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --no-cctv --lab-extract-test "$@"
    ;;
  lab-station)
    shift
    exec bash "$root/v5_light_zip/open_v5_light.sh" --play --no-cctv --lab-station-test "$@"
    ;;
  lab-cycle)
    shift
    completion=(--publish-completion)
    if [[ "${1:-}" == --offline ]]; then
      shift
      completion=()
    else
      source "$root/v5_light_zip/env.sh"
    fi
    exec "${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" "$root/../specimen_lab/vacuum/run_vacuum_transfer.py" \
      --inspection-station-test "${completion[@]}" "$@"
    ;;
  nav|listener|vision|monitor|rqt|cycle)
    source "$root/v5_light_zip/env.sh"
    ;;
  *)
    printf 'Usage: %s {sim|integrated|integrated2|handoff|lab-unit|lab-action|lab-extract|lab-station|lab-cycle|nav|listener|vision|monitor|rqt|cycle}\n' "$0" >&2
    exit 2
    ;;
esac
mode="$1"
shift
case "$mode" in
  nav) exec ros2 launch lab_pkg nav_lobby.launch.py "$@" ;;
  listener) exec ros2 run lab_pkg sign_goal_listener --ros-args -p use_sim_time:=true "$@" ;;
  vision)
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages"
    exec "${SMARTLAB_VISION_PYTHON:-$root/../../.venv-vision/bin/python}" "$root/conveyor_sort_vision.py" --device 0 "$@"
    ;;
  monitor) exec python3 "$root/integration_v2_monitor.py" "$@" ;;
  rqt) exec ros2 run rqt_image_view rqt_image_view "$@" ;;
  cycle) exec python3 "$root/integration_v2.py" "$@" ;;
esac
