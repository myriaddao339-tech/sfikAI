#!/usr/bin/env bash
# Sfika 7" : refait toute la validation en simulation, sans fenetre (depuis l'hote : terminal Ubuntu, ou "wsl ./tests/valider.sh").
# Compter 20 a 25 minutes. Resultats : tests/resultats/*.json et le resume affiche a la fin.
#
#   ./tests/valider.sh              tout
#   ./tests/valider.sh statique     une seule etape : statique | vol_reco | tete_reco | vol_olpha | tete_olpha | duo
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${SIM_IMAGE:-sim-env:1}"
NAME="${SFIKA7_CONTAINER:-sfika7-sim}"
ETAPES=("${@:-statique vol_reco tete_reco vol_olpha tete_olpha duo}")
# shellcheck disable=SC2206
ETAPES=(${ETAPES[*]})

conteneur() {
    docker rm -f "$NAME" >/dev/null 2>&1
    docker run -d --rm --init --name "$NAME" --network host --ipc host -e DISPLAY="${DISPLAY:-:0}" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v "$HERE":/workspace "$IMAGE" sleep infinity >/dev/null
}

simulation() {      # $1 = reco | olpha | duo
    conteneur
    docker exec -d -e HEADLESS=1 "$NAME" bash -c "/workspace/launch/sfika7.sh $1 > /tmp/launch.log 2>&1"
    for _ in $(seq 1 90); do
        docker exec "$NAME" grep -q "Simulation lancee" /tmp/launch.log 2>/dev/null && return 0
        sleep 1
    done
    echo "La simulation n'a pas demarre :"; docker exec "$NAME" cat /tmp/launch.log; return 1
}

essai() {           # $1 = script python, reste = arguments
    docker exec "$NAME" bash -c "cd /workspace/tests && timeout 1500 python3 $* 2>&1" | tail -40
}

RESUME=()
for e in "${ETAPES[@]}"; do
    echo; echo "================ $e"
    case "$e" in
        statique)   conteneur; out="$(docker exec "$NAME" bash /workspace/tests/01_statique.sh 2>&1)" ;;
        vol_reco)   simulation reco  && out="$(essai 02_vol.py reco)" ;;
        tete_reco)  simulation reco  && out="$(essai 03_tete_telemetre.py reco)" ;;
        vol_olpha)  simulation olpha && out="$(essai 02_vol.py olpha)" ;;
        tete_olpha) simulation olpha && out="$(essai 03_tete_telemetre.py olpha)" ;;
        duo)        simulation duo   && out="$(essai 04_duo.py)" ;;
        *)          out="etape inconnue : $e" ;;
    esac
    echo "$out"
    RESUME+=("$(printf '%-11s %s' "$e" "$(echo "$out" | tail -1)")")
done
docker rm -f "$NAME" >/dev/null 2>&1

echo; echo "================ resume"
printf '%s\n' "${RESUME[@]}"
printf '%s\n' "${RESUME[@]}" | grep -q -E "ECHEC|inconnue|Traceback|Error" && exit 1
exit 0
