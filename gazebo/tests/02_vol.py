#!/usr/bin/env python3
"""Test de vol (dans le conteneur, simulation lancee) : GUIDED 15 m, stationnaire, mission AUTO, RTL.

  python3 /workspace/tests/02_vol.py [reco|olpha]
"""
import math
import sys
import time

from outils import Drone, Gz, donnees, sauver

cfg = sys.argv[1] if len(sys.argv) > 1 else "reco"
model = "sfika7_" + cfg
ALT = 15.0
R = donnees("rotor.json"); att = R["stationnaire"][cfg]
res = dict(drone=model, attendu=dict(regime_tr_min=att["regime_tr_min"], regime_rad_s=att["regime_rad_s"], gaz=att["gaz"]))

gz = Gz(); gz.suivre(model); gz.suivre_monde()
d = Drone(model)
print("connecte : SYSID", d.sysid)
res["sysid"] = d.sysid
res["frame"] = [d.param("FRAME_CLASS"), d.param("FRAME_TYPE")]
res["mot_spin_max"] = d.param("MOT_SPIN_MAX")

assert d.mode("GUIDED"), "passage en GUIDED refuse"
t0 = time.time()
assert d.armer(), "armement refuse : %s" % d.textes[-5:]
print("arme apres %.0f s" % (time.time() - t0))
a = d.decoller(ALT)
assert a is not None, "decollage refuse : %s" % d.textes[-14:]
print("decollage : altitude %.2f m" % a)
res["altitude_atteinte_m"] = round(a, 2)
time.sleep(8)

print("stationnaire : mesure 30 s...")
h = d.mesurer(30, gz); res["stationnaire"] = h
res["stationnaire"]["ecart_regime_pct"] = round(100.0 * (h["regime_moyen_tr_min"] / att["regime_tr_min"] - 1), 1) if "regime_moyen_tr_min" in h else None
res["stationnaire"]["gaz_mesure"] = round((sum(h["pwm_moteurs"]) / 4.0 - 1000) / 1000.0, 3) if "pwm_moteurs" in h else None
res["mot_thst_hover_appris"] = d.param("MOT_THST_HOVER")
res["facteur_temps_reel"] = round(gz.rtf_moyen() or 0, 2)
print("  ", h)

print("mission AUTO : allers-retours de 30 m a %.0f m" % ALT)
ok, n = d.mission([(30, 0), (0, 0), (30, 0), (0, 0)], ALT)
assert ok, "mission refusee"
assert d.mode("AUTO"), "passage en AUTO refuse"
atteints, alts = d.suivre_mission(n)
res["mission"] = dict(points=n, atteints=atteints, altitude_min_m=round(min(alts), 2) if alts else None, altitude_max_m=round(max(alts), 2) if alts else None)
print("  points atteints :", atteints, "| altitude", res["mission"]["altitude_min_m"], "a", res["mission"]["altitude_max_m"])

print("RTL...")
assert d.mode("RTL"), "passage en RTL refuse"
res["rtl_pose_et_desarme"] = d.attendre_desarme(300)
time.sleep(2)
p = gz.pose(model)
if p:
    res["pose_finale"] = dict(x=round(p[0][0], 2), y=round(p[0][1], 2), z=round(p[0][2], 3))
print("  pose et desarme :", res["rtl_pose_et_desarme"], res.get("pose_finale"))

h = res["stationnaire"]
verdict = (abs(res["altitude_atteinte_m"] - ALT) < 0.5 and h.get("ecart_regime_pct") is not None and abs(h["ecart_regime_pct"]) < 5
           and h["roulis_deg"]["ecart_type"] < 1.0 and h["tangage_deg"]["ecart_type"] < 1.0 and h["altitude_m"]["ecart_type"] < 0.3
           and res["mission"]["atteints"][-1:] == [n] and res["rtl_pose_et_desarme"])
res["verdict"] = bool(verdict)
sauver("vol_%s.json" % cfg, res)
print("VOL_OK" if verdict else "VOL_ECHEC")
