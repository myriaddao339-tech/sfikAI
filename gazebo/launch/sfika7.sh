#!/usr/bin/env bash
# Sfika 7" : lance Gazebo + ArduPilot SITL + pont ROS 2.  A lancer DANS le conteneur sim-env
# (depuis l'hote : ../lancer.sh fait le "docker run" puis appelle ce script).
#
#   sfika7.sh duo      Reco + Olpha ensemble (defaut)
#   sfika7.sh reco     Reco seul
#   sfika7.sh olpha    Olpha seul
#
# Variables :
#   HEADLESS=1       sans fenetre Gazebo (plus leger)
#   GCS_IP=<ip>      machine qui fait tourner Mission Planner (defaut : hote Windows sous WSL, sinon 127.0.0.1)
#   ROS_BRIDGE=0     ne lance pas le pont ROS 2
#   KEEP_PARAMS=1    garde les parametres ArduPilot du lancement precedent (sinon remis a ceux de params/sfika7.parm)
#   SFIKA7_LOG=<dir> dossier des journaux (defaut /tmp/sfika7)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-duo}"
case "$MODE" in
    reco)  DRONES=(RECO) ;;
    olpha) DRONES=(OLPHA) ;;
    duo)   DRONES=(RECO OLPHA) ;;
    *)     sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
# shellcheck disable=SC1091
source "$ROOT/config/drones.env"

AP="${ARDUPILOT_HOME:-/opt/ardupilot}"
AP_GZ="${ARDUPILOT_GAZEBO:-/opt/ardupilot_gazebo}"
LOG="${SFIKA7_LOG:-/tmp/sfika7}"
SITL_BIN="$AP/build/sitl/bin/arducopter"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
export GZ_SIM_SYSTEM_PLUGIN_PATH="$AP_GZ/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$ROOT/models:$ROOT/worlds:${GZ_SIM_RESOURCE_PATH:-}"

[ -x "$SITL_BIN" ] || { echo "ArduPilot SITL introuvable : $SITL_BIN (ARDUPILOT_HOME ?)" >&2; exit 1; }
[ -f "$ROOT/worlds/sfika7_$MODE.sdf" ] || { echo "Monde introuvable : relancer scripts/regenerer.ps1" >&2; exit 1; }

# Mission Planner : sous WSL, l'hote Windows est la passerelle par defaut
if [ -z "${GCS_IP:-}" ]; then
    if grep -qi microsoft /proc/version 2>/dev/null; then
        GCS_IP="$(ip route show default 2>/dev/null | awk '{print $3; exit}')"
    fi
    GCS_IP="${GCS_IP:-127.0.0.1}"
fi

PIDS=()
cleanup() {
    trap - EXIT INT TERM
    echo; echo "Arret de la simulation..."
    for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill "$p" 2>/dev/null || true; done
    pkill -x arducopter 2>/dev/null || true
    pkill -f "parameter_bridge" 2>/dev/null || true
    pkill -f "tof_range.py" 2>/dev/null || true
    pkill -f "gz sim" 2>/dev/null || true
}
trap cleanup EXIT INT TERM HUP        # HUP : fermer le terminal arrete aussi la simulation

# restes d'un lancement precedent (un "gz sim" orphelin garde les ports du plugin ArduPilot)
pkill -x arducopter 2>/dev/null || true
pkill -f "parameter_bridge" 2>/dev/null || true
pkill -f "gz sim" 2>/dev/null || true
sleep 1
mkdir -p "$LOG"

# ---------------------------------------------------------------- 1. Gazebo
GZ_ARGS=(-r -v2)
[ "${HEADLESS:-0}" = 1 ] && GZ_ARGS+=(-s)
( cd /tmp && exec gz sim "${GZ_ARGS[@]}" "$ROOT/worlds/sfika7_$MODE.sdf" ) > "$LOG/gazebo.log" 2>&1 &
GZ_PID=$!; PIDS+=("$GZ_PID")
echo "Gazebo demarre (monde sfika7_$MODE, journal $LOG/gazebo.log)..."
for _ in $(seq 1 90); do
    gz topic -l 2>/dev/null | grep -q "^/world/sfika7/clock" && break
    kill -0 "$GZ_PID" 2>/dev/null || { echo "Gazebo s'est arrete : voir $LOG/gazebo.log" >&2; exit 1; }
    sleep 1
done

# ---------------------------------------------------------------- 2. ArduPilot SITL, une instance par drone
RESUME=()
for D in "${DRONES[@]}"; do
    model_v="${D}_MODEL"; inst_v="${D}_INSTANCE"; sys_v="${D}_SYSID"
    model="${!model_v}"; inst="${!inst_v}"; sysid="${!sys_v}"
    gcs_port=$((14550 + 10 * inst)); ros_port=$((14555 + 10 * inst)); tcp_port=$((5763 + 10 * inst))
    dir="$LOG/$model"; mkdir -p "$dir"
    [ "${KEEP_PARAMS:-0}" = 1 ] || rm -f "$dir/eeprom.bin"
    ( cd "$dir" && exec "$SITL_BIN" --model JSON --speedup 1 --slave 0 --sim-address=127.0.0.1 \
          -I"$inst" --sysid "$sysid" --home "$HOME_LAT,$HOME_LON,$HOME_ALT,0" \
          --defaults "$AP/Tools/autotest/default_params/copter.parm,$ROOT/params/sfika7.parm" \
          --serial0 "udpclient:$GCS_IP:$gcs_port" --serial1 "udpclient:127.0.0.1:$ros_port" ) \
        > "$LOG/sitl_$model.log" 2>&1 < /dev/null &
    PIDS+=("$!")
    RESUME+=("$(printf '  %-13s SYSID %s | Mission Planner : UDP %s (vers %s) | MAVROS / scripts : udp 127.0.0.1:%s | TCP %s' "$model" "$sysid" "$gcs_port" "$GCS_IP" "$ros_port" "$tcp_port")")
done

# ---------------------------------------------------------------- 3. pont ROS 2
if [ "${ROS_BRIDGE:-1}" = 1 ]; then
    if ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1; then
        ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=$ROOT/config/bridge_$MODE.yaml" > "$LOG/pont_ros.log" 2>&1 &
        PIDS+=("$!")
        for D in "${DRONES[@]}"; do
            model_v="${D}_MODEL"; model="${!model_v}"
            if grep -q "/$model/tof/scan" "$ROOT/config/bridge_$MODE.yaml"; then
                python3 "$ROOT/ros/tof_range.py" --ros-args -p "drone:=$model" > "$LOG/tof_$model.log" 2>&1 &
                PIDS+=("$!")
            fi
        done
    else
        echo "ros_gz_bridge absent de cette image : pas de topics ROS 2 (reconstruire sim-env)." >&2
    fi
fi

echo
echo "Simulation lancee ($MODE). Journaux : $LOG"
printf '%s\n' "${RESUME[@]}"
echo "  Topics ROS 2 : ros2 topic list | grep sfika7"
echo "Ctrl-C pour tout arreter."
wait "$GZ_PID" || true
