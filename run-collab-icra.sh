#!/usr/bin/env bash
# Run the collab_icra demo. Each step goes in its own terminal, in this order:
#
#   ~/ws/run-collab-icra.sh sim        # 1. simulation (first run builds the model)
#   ~/ws/run-collab-icra.sh bdd        # 2. BDD test process
#   ~/ws/run-collab-icra.sh viz        # 3. (optional) web visualizer
#   ~/ws/run-collab-icra.sh trigger    # 4. start the test
#
#   ~/ws/run-collab-icra.sh rerun [GEN_DIR]  # rerun a built generation, no rebuild
#                                            # (default: newest one)
#   ~/ws/run-collab-icra.sh dashboard  # motion-spec dashboard (runs + model files)
#   ~/ws/run-collab-icra.sh latest     # print the newest run folder
set -eo pipefail

WS="${GRC_WS:-$HOME/ws}"
export MOTION_SPEC_GEN="${MOTION_SPEC_GEN:-$WS/generation}"
# collab_icra_sim.robmot was split into four place-spot variants upstream (2026-09-04).
# Pick one with VARIANT=near_left|near_right|far_left|far_right (default near_left).
VARIANT="${VARIANT:-near_left}"
MODEL="src/bdd_collab_bhv_cpp/models/collab_icra/collab_icra_sim_${VARIANT}.robmot"
REC=(--record perception --record rk --record spectator --rtf 1.0)

# Make sure the workspace environment is loaded (motion-spec, ros2, ...).
if ! command -v motion-spec >/dev/null 2>&1 || [ -z "${GRC_WS:-}" ]; then
    if [ -f "$WS/setup-grc.bash" ]; then
        # shellcheck disable=SC1091
        source "$WS/setup-grc.bash"
    else
        echo "Workspace not sourced. Open a new terminal, or run:  source $WS/setup-grc.zsh" >&2
        exit 1
    fi
fi

newest_gen() { ls -1dt "$MOTION_SPEC_GEN"/collab_icra_sim_"$VARIANT"/*/ 2>/dev/null | head -1; }

cd "$WS"
case "${1:-help}" in
    sim)       exec motion-spec run "$MODEL" "${REC[@]}" ;;
    rerun)     g="${2:-$(newest_gen)}"; [ -n "$g" ] || { echo "no generation yet, run 'sim' first" >&2; exit 1; }
               echo "rerunning $g"; exec motion-spec run "${g%/}" "${REC[@]}" ;;
    bdd)       exec ros2 launch bdd_collab_bhv_cpp launch_collab_icra_sim.yaml ;;
    viz)       exec ros2 run bdd_exec_ros2 web_visualizer --ros-args -p use_sim_time:=true ;;
    trigger)   exec ros2 topic pub /bdd/start std_msgs/msg/Empty "{}" -1 ;;
    dashboard) exec motion-spec dashboard -b ;;
    latest)    g="$(newest_gen)"; ls -1dt "${g%/}"/runs/run-* 2>/dev/null | head -1 ;;
    *)         sed -n '2,13p' "$0" ;;
esac
