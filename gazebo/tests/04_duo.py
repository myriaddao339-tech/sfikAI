#!/usr/bin/env python3
"""Test a deux drones (dans le conteneur, simulation "duo" lancee) : Reco et Olpha volent en meme temps, sans conflit.

Scenario : les deux decollent ensemble (Reco 15 m, Olpha 10 m). Reco va au-dessus de la valise, camera vers le bas,
           mesure la distance, puis s'ecarte de 6 m. Olpha rejoint alors les memes coordonnees. Les deux rentrent (RTL).

  python3 /workspace/tests/04_duo.py
"""
import math
import threading
import time

from outils import PORTS, Drone, Gz, distance_attendue, donnees, objets_du_monde, ros, sauver, tete_monde

res = {}
gz = Gz(); gz.suivre("sfika7_reco"); gz.suivre("sfika7_olpha"); gz.suivre_monde()
reco = Drone("sfika7_reco"); olpha = Drone("sfika7_olpha")
res["identifiants"] = dict(reco=dict(sysid=reco.sysid, port=PORTS["sfika7_reco"]), olpha=dict(sysid=olpha.sysid, port=PORTS["sfika7_olpha"]))
print("connectes :", res["identifiants"])
assert (reco.sysid, olpha.sysid) == (1, 2), "identifiants MAVLink inattendus"


def par(*fs):
    """Lance les fonctions en parallele et retourne leurs resultats."""
    out = [None] * len(fs)

    def run(i, fn):
        out[i] = fn()
    th = [threading.Thread(target=run, args=(i, fn)) for i, fn in enumerate(fs)]
    [t.start() for t in th]; [t.join() for t in th]
    return out


depart = dict((m, gz.pose(m)[0]) for m in ("sfika7_reco", "sfika7_olpha"))
ok = par(lambda: reco.mode("GUIDED") and reco.armer(), lambda: olpha.mode("GUIDED") and olpha.armer())
assert all(ok), "armement refuse : %s %s" % (reco.textes[-4:], olpha.textes[-4:])
alts = par(lambda: reco.decoller(15.0), lambda: olpha.decoller(10.0))
assert None not in alts, "decollage refuse"
res["altitudes_m"] = dict(reco=round(alts[0], 2), olpha=round(alts[1], 2))
print("decollage simultane :", res["altitudes_m"])

# Cible : la valise. Les deux drones ont le MEME repere local : origine = point --home de SITL = origine du monde
# (nord = y monde, est = x monde). Reco peut donc envoyer a Olpha des coordonnees directement utilisables.
objets = objets_du_monde("duo")
nom, c, taille, lacet = objets[0]
F = donnees("liens_reco.json")["frames"]
off = tete_monde(((0, 0, 0), (1, 0, 0, 0)), math.pi / 2, F["tof"])[0]
reco.nacelle(-90)
reco.aller(c[1] - off[0], c[0] + off[1], 15.0, tol=0.25, lacet=0.0); time.sleep(4)
pr = gz.pose("sfika7_reco"); th = gz.joint("sfika7_reco", "cam_tilt_joint")[0]
o, axe = tete_monde(pr, th, F["tof"])
att, cible = distance_attendue(o, axe, objets)
vals = []; vu = None; t = time.time()
while len(vals) < 40 and time.time() - t < 5:
    with gz.lock:
        s = gz.scan.get("sfika7_reco")
    if s and s[0] != vu:
        vu = s[0]; vals.append(s[1][0])
    time.sleep(0.005)
mes = sum(vals) / len(vals) if vals else None
res["reco_sur_la_cible"] = dict(cible=nom, telemetre_voit=cible, telemetre_attendu_m=round(att, 3), telemetre_mesure_m=round(mes, 3) if mes else None)
print("Reco sur la cible :", res["reco_sur_la_cible"])

# Reco s'ecarte de 6 m vers l'ouest, Olpha rejoint les coordonnees de la cible
par(lambda: reco.aller(c[1], c[0] - 6.0, 15.0, lacet=0.0), lambda: olpha.aller(c[1], c[0], 10.0, tol=0.3, lacet=0.0))
time.sleep(6)
pr, po = gz.pose("sfika7_reco"), gz.pose("sfika7_olpha")
res["olpha_sur_la_cible"] = dict(reco_xyz=[round(x, 2) for x in pr[0]], olpha_xyz=[round(x, 2) for x in po[0]],
                                 ecart_olpha_cible_m=round(math.hypot(po[0][0] - c[0], po[0][1] - c[1]), 2),
                                 ecart_horizontal_reco_olpha_m=round(math.hypot(pr[0][0] - po[0][0], pr[0][1] - po[0][1]), 2))
print("Olpha sur la cible :", res["olpha_sur_la_cible"])

print("stationnaire des deux drones : mesure 20 s...")
h = par(lambda: reco.mesurer(20, gz), lambda: olpha.mesurer(20, gz))
res["stationnaire"] = dict(reco=h[0], olpha=h[1])
res["facteur_temps_reel"] = round(gz.rtf_moyen(1000) or 0, 2)
print("   reco  :", h[0]); print("   olpha :", h[1]); print("   facteur temps reel :", res["facteur_temps_reel"])

liste = ros("ros2 topic list", 20)
res["topics_ros2"] = sorted(l for l in liste.splitlines() if l.startswith("/sfika7_"))
print("   ROS 2 :", res["topics_ros2"])

reco.nacelle(0)
ok = par(lambda: reco.mode("RTL") and reco.attendre_desarme(300), lambda: olpha.mode("RTL") and olpha.attendre_desarme(300))
time.sleep(2)
fin = dict((m, gz.pose(m)[0]) for m in ("sfika7_reco", "sfika7_olpha"))
res["retour"] = dict((m, dict(pose_et_desarme=bool(ok[i]), ecart_au_depart_m=round(math.hypot(fin[m][0] - depart[m][0], fin[m][1] - depart[m][1]), 2), z=round(fin[m][2], 3)))
                     for i, m in enumerate(("sfika7_reco", "sfika7_olpha")))
print("retour :", res["retour"])

v = (all(ok) and all(r["ecart_au_depart_m"] < 1.0 for r in res["retour"].values())
     and res["olpha_sur_la_cible"]["ecart_olpha_cible_m"] < 1.0
     and res["reco_sur_la_cible"]["telemetre_voit"] == nom and mes is not None and abs(mes - att) < 0.05
     and all(x["roulis_deg"]["ecart_type"] < 1.0 and x["tangage_deg"]["ecart_type"] < 1.0 and x["altitude_m"]["ecart_type"] < 0.3 for x in h)
     and len([t for t in res["topics_ros2"] if "/camera/image" in t]) == 2)
res["verdict"] = bool(v)
sauver("duo.json", res)
print("DUO_OK" if v else "DUO_ECHEC")
