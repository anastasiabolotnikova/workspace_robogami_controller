#!/bin/bash
# Run WorkspaceRobogamiController headless on a targets file, from the build tree (no install needed), and stop when
# the results are written.
#
#   scripts/run_headless.sh OUT_DIR TARGETS_CSV [options]
#     --modules "[big, medium, small]"   arm (default: the config's)
#     --tilt DEG                         torsoTiltDeg (0: x_up, 45: x_up_tilt45; default 0)
#     --yaw "60.0, 0.0"                  connectionYawDeg
#     --arm NAME                         workspace.arm (e.g. B-M-S-yaw60)
#     --no-dynamics                      dynamics.enabled false (kinematic, ~10x faster; no torque limit)
#     --posture FILE                     initialPostureFile (scripts/start_configuration.py)
#     --port N                           GUI server TCP ports N, N+1 (default 4330)
#     --stall S                          stop after S wall seconds without a new target (default 360)
#
# Writes OUT_DIR/results.csv (compare with scripts/check_targets.py compare --results ...), out.log, status (DONE /
# STALLED / CRASHED) and logs/. Paths (environment): BUILD (default build/), MC_RTC_PREFIX (default: where
# mc_rtc_ticker is), PERSON_DESCRIPTION (default ../../catkin_data_ws/install/share/person_description),
# MC_ROBOGAMI_WORKSPACE_DIR (default ../../robot_modules/mc_robogami/workspace/data when it exists, else the installed
# workspaces), MC_RTC_VENV (default ~/.mc-rtc-venv, sourced when it exists).
set -u
[ $# -lt 2 ] && { sed -n '2,20p' "$0"; exit 1; }
OUT=$(readlink -f "$1"); TARGETS=$(readlink -f "$2"); shift 2
MODULES=""; TILT=0; YAW=""; ARM=""; DYN=1; POSTURE=""; PORT=4330; STALL_S=360
while [ $# -gt 0 ]; do
  case $1 in
    --modules) MODULES=$2; shift 2 ;; --tilt) TILT=$2; shift 2 ;; --yaw) YAW=$2; shift 2 ;; --arm) ARM=$2; shift 2 ;;
    --no-dynamics) DYN=0; shift ;; --posture) POSTURE=$(readlink -f "$2"); shift 2 ;; --port) PORT=$2; shift 2 ;;
    --stall) STALL_S=$2; shift 2 ;; *) echo "unknown option $1"; exit 1 ;;
  esac
done
REPO=$(dirname "$(dirname "$(readlink -f "$0")")")
VENV=${MC_RTC_VENV:-$HOME/.mc-rtc-venv}; [ -f "$VENV/bin/activate" ] && source "$VENV/bin/activate"
B=${BUILD:-$REPO/build}
TICKER=$(command -v mc_rtc_ticker || echo "${MC_RTC_PREFIX:-}/bin/mc_rtc_ticker")
I=${MC_RTC_PREFIX:-$(dirname "$(dirname "$TICKER")")}
TORSO=${PERSON_DESCRIPTION:-$(readlink -f "$REPO/../../catkin_data_ws/install/share/person_description")}
SRC_WS=$(readlink -f "$REPO/../../robot_modules/mc_robogami/workspace/data" 2>/dev/null)
[ -z "${MC_ROBOGAMI_WORKSPACE_DIR:-}" ] && [ -d "$SRC_WS" ] && export MC_ROBOGAMI_WORKSPACE_DIR=$SRC_WS
mkdir -p "$OUT/ctl/etc" "$OUT/logs"; rm -f "$OUT/results.csv" "$OUT/out.log"
ln -sf "$B/src/WorkspaceRobogamiController_controller.so" "$OUT/ctl/"
cat > "$OUT/mc_rtc.yaml" <<EOF
MainRobot: [object, $TORSO, male_torso]
Enabled: WorkspaceRobogamiController
Timestep: 0.005
ClearControllerModulePath: true
ControllerModulePaths: ["$OUT/ctl"]
ClearGlobalPluginPath: true
Log: true
LogDirectory: $OUT/logs
GUIServer:   # kept enabled: mc_rtc_ticker crashes without it
  Enable: true
  IPC:
    Socket: /tmp/wsck_$(basename "$OUT")_$PORT
  TCP:
    Host: "127.0.0.1"
    Ports: [$PORT, $((PORT + 1))]
EOF
CFG=$OUT/ctl/etc/WorkspaceRobogamiController.yaml
sed -e "s#^- \".*/WorkspaceRobogamiController/states\"#- \"$B/src/states\"#" -e "s#^torsoTiltDeg: .*#torsoTiltDeg: $TILT#" \
    -e "s#targetsFile: .*#targetsFile: \"$TARGETS\"\n    resultsFile: \"$OUT/results.csv\"#" \
    "$B/etc/WorkspaceRobogamiController.yaml" > "$CFG"
[ -n "$MODULES" ] && sed -i "s#^modules: .*#modules: $MODULES#" "$CFG"
[ -n "$YAW" ] && sed -i "s#^modules: \(.*\)#modules: \1\nconnectionYawDeg: [$YAW]#" "$CFG"
[ -n "$ARM" ] && sed -i "s#^  arm: .*#  arm: \"$ARM\"#" "$CFG"
[ -n "$POSTURE" ] && sed -i "s#^initialPostureFile: .*#initialPostureFile: \"$POSTURE\"#" "$CFG"
[ "$DYN" = 0 ] && sed -i '/^dynamics:/,/^[^ ]/ s/^  enabled: true/  enabled: false/' "$CFG"
cd "$OUT"
echo RUNNING > status
LD_LIBRARY_PATH=$B/src:${LD_LIBRARY_PATH:-} "$TICKER" -f "$OUT/mc_rtc.yaml" -s --run-for 100000 > out.log 2>&1 &
PID=$!
last_n=0; last_t=$(date +%s)
while kill -0 $PID 2>/dev/null; do
  sleep 2
  if [ -s results.csv ]; then echo DONE > status; sleep 2; kill $PID 2>/dev/null; break; fi
  n=$(grep -c "\] target [0-9]*/" out.log)
  [ "$n" != "$last_n" ] && { last_n=$n; last_t=$(date +%s); }
  if [ $(( $(date +%s) - last_t )) -gt "$STALL_S" ]; then
    echo "STALLED after target $n" > status; kill $PID 2>/dev/null; break
  fi
done
wait $PID 2>/dev/null
grep -q RUNNING status && echo "CRASHED (the ticker exited before writing results)" > status
echo "$(cat status): $OUT"
