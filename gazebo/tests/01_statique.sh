#!/usr/bin/env bash
# Test statique (dans le conteneur) : validite des SDF, masse et centre de gravite, drone pose sur ses 4 pieds.
#   /workspace/tests/01_statique.sh
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${ARDUPILOT_GAZEBO:-/opt/ardupilot_gazebo}/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$ROOT/models:$ROOT/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export SDF_PATH="$ROOT/models"          # pour que "gz sdf -k" resolve model://
LOG=/tmp/sfika7_statique; mkdir -p "$LOG"
ok=1

echo "== 1. validite des SDF"
for f in "$ROOT"/models/*/model.sdf "$ROOT"/worlds/*.sdf; do
    out="$(gz sdf -k "$f" 2>&1)"
    if echo "$out" | grep -q "^Valid"; then echo "  ok   ${f#$ROOT/}"; else echo "  ECHEC ${f#$ROOT/} : $out"; ok=0; fi
done

echo "== 2. masse, centre de gravite (gz sdf --inertial-stats) contre donnees/liens_*.json"
for cfg in reco olpha; do
    gz sdf --inertial-stats "$ROOT/models/sfika7_$cfg/model.sdf" > "$LOG/stats_$cfg.txt" 2>&1
    python3 - "$ROOT" "$cfg" "$LOG/stats_$cfg.txt" <<'EOF' || ok=0
import json, re, sys
root, cfg, path = sys.argv[1:4]
txt = open(path).read()
d = json.load(open("%s/donnees/liens_%s.json" % (root, cfg), encoding="utf-8"))["controle"]
num = r"(-?\d+\.?\d*(?:e-?\d+)?)"
m = re.search(r"Total mass of the model:\s*" + num, txt)
c = re.search(r"Centre of mass in model frame:\s*X:\s*%s\s*Y:\s*%s\s*Z:\s*%s" % (num, num, num), txt)
if not (m and c):
    print("  ECHEC %s : sortie inattendue\n%s" % (cfg, txt)); sys.exit(1)
mass = float(m.group(1)) * 1e3; cg = [float(x) * 1e3 for x in c.groups()]
ref = d["cg_tete_0deg_mm"]; ref_gz = [ref[1], -ref[0], ref[2]]          # FreeCAD -> Gazebo
dm = abs(mass - d["masse_g"]); dc = max(abs(a - b) for a, b in zip(cg, ref_gz))
print("  %-5s masse %.2f g (attendu %.2f) | CG gz %s mm (attendu %s, tete a 0 deg)" % (cfg, mass, d["masse_g"], [round(x, 2) for x in cg], [round(x, 2) for x in ref_gz]))
import os
os.makedirs("%s/tests/resultats" % root, exist_ok=True)
json.dump(dict(masse_gz_g=round(mass, 2), cg_gz_mm=[round(x, 2) for x in cg], cg_attendu_gz_mm=[round(x, 2) for x in ref_gz]),
          open("%s/tests/resultats/statique_%s.json" % (root, cfg), "w"), indent=1)
sys.exit(0 if dm < 0.05 and dc < 0.05 else 1)
EOF
done

echo "== 3. pose au sol (monde reco puis olpha, sans ArduPilot, 5 s simulees)"
for cfg in reco olpha; do
    pkill -f "gz sim" 2>/dev/null; sleep 1
    ( cd /tmp && gz sim -s -r -v3 --iterations 5000 "$ROOT/worlds/sfika7_$cfg.sdf" > "$LOG/gz_$cfg.log" 2>&1 ) &
    pid=$!
    pose=""
    for _ in $(seq 1 60); do
        sleep 1
        p="$(gz model -m "sfika7_$cfg" -p 2>/dev/null | grep -A3 "XYZ" | tr -d '[]|' | xargs)"
        [ -n "$p" ] && pose="$p"
        kill -0 "$pid" 2>/dev/null || break
    done
    wait "$pid" 2>/dev/null
    python3 - "$cfg" "$pose" "$LOG/gz_$cfg.log" "$ROOT" <<'EOF' || ok=0
import json, re, sys
cfg, pose, log, root = sys.argv[1:5]
v = [float(x) for x in re.findall(r"-?\d+\.\d+(?:e-?\d+)?", pose)]
txt = open(log, errors="replace").read()
errs = [l for l in txt.splitlines() if "[Err]" in l or ("[Wrn]" in l and re.search(r"inerti|mass", l, re.I))]
if len(v) < 6:
    print("  ECHEC %s : pose illisible (%r)" % (cfg, pose)); sys.exit(1)
z, roll, pitch = v[2], v[3], v[4]
print("  %-5s z = %.4f m (attendu 0.0850) | roulis %.4f rad, tangage %.4f rad | erreurs ou avertissements d'inertie : %d" % (cfg, z, roll, pitch, len(errs)))
for l in errs[:8]:
    print("       ", l[:200])
p = "%s/tests/resultats/statique_%s.json" % (root, cfg)
d = json.load(open(p)); d.update(pose_au_sol=dict(z_m=round(z, 4), roulis_rad=round(roll, 4), tangage_rad=round(pitch, 4)), erreurs_au_chargement=len(errs))
d["verdict"] = bool(abs(z - 0.085) < 0.002 and abs(roll) < 0.01 and abs(pitch) < 0.01 and not errs)
json.dump(d, open(p, "w"), indent=1)
sys.exit(0 if abs(z - 0.085) < 0.002 and abs(roll) < 0.01 and abs(pitch) < 0.01 and not errs else 1)
EOF
done

[ "$ok" = 1 ] && echo "STATIQUE_OK" || echo "STATIQUE_ECHEC"
