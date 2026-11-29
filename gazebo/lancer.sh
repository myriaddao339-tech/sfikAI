#!/usr/bin/env bash
# Sfika 7" : lance la simulation depuis l'hote (terminal Ubuntu ; sous Windows : wsl ./lancer.sh duo).
# Demarre un conteneur sim-env avec CE dossier monte dans /workspace, puis launch/sfika7.sh.
#
#   ./lancer.sh duo      Reco + Olpha ensemble (defaut)
#   ./lancer.sh reco     Reco seul
#   ./lancer.sh olpha    Olpha seul
#
#   HEADLESS=1 ./lancer.sh duo           sans fenetre Gazebo
#   GCS_IP=192.168.1.20 ./lancer.sh duo  Mission Planner sur une autre machine
#   Autre terminal dans la simulation :  docker exec -it sfika7-sim bash
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="${SIM_IMAGE:-sim-env:1}"
NAME="${SFIKA7_CONTAINER:-sfika7-sim}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "Image $IMAGE introuvable : la construire avec sim-env (./sim.sh build)." >&2
    exit 1
fi
command -v xhost >/dev/null 2>&1 && xhost +local:root >/dev/null 2>&1 || true
docker rm -f "$NAME" >/dev/null 2>&1 || true

FLAGS=(-i)
[ -t 0 ] && [ -t 1 ] && FLAGS+=(-t)
exec docker run --rm "${FLAGS[@]}" --init \
    --name "$NAME" --network host --ipc host \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e HEADLESS="${HEADLESS:-0}" -e GCS_IP="${GCS_IP:-}" \
    -e ROS_BRIDGE="${ROS_BRIDGE:-1}" -e KEEP_PARAMS="${KEEP_PARAMS:-0}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$HERE":/workspace \
    "$IMAGE" /workspace/launch/sfika7.sh "$@"
