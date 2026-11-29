#!/usr/bin/env python3
"""Test de la tete (dans le conteneur, simulation lancee) : servo de 0 a 90 deg en vol, camera, telemetre, topics ROS 2.

  python3 /workspace/tests/03_tete_telemetre.py [reco|olpha]
"""
import math
import os
import re
import sys
import time

import numpy as np

from outils import RES, Drone, Gz, distance_attendue, donnees, objets_du_monde, q_rot, ros, sauver, tete_monde

cfg = sys.argv[1] if len(sys.argv) > 1 else "reco"
model = "sfika7_" + cfg
ALT = 15.0
F = donnees("liens_%s.json" % cfg)["frames"]
HFOV, W, H = 0.9338, 640, 480
res = dict(drone=model)
os.makedirs(RES, exist_ok=True)

gz = Gz(); gz.suivre(model); gz.suivre_monde()
d = Drone(model)
DEPART = gz.pose(model)[0]                      # position monde du drone pose sur son aire de depart
assert d.mode("GUIDED") and d.armer(), "armement refuse"
a = d.decoller(ALT)
assert a is not None, "decollage refuse : %s" % d.textes[-14:]
# Repere local d'ArduPilot : origine = point --home de SITL = origine du monde Gazebo, pour les DEUX drones
# (nord = y monde, est = x monde). L'aire de depart du drone est donc en (DEPART[1], DEPART[0]).
d.aller(DEPART[1], DEPART[0], ALT, lacet=0.0)
print("stationnaire a %.2f m au-dessus de l'aire de depart, nez au nord" % a)


def tilt():
    j = gz.joint(model, "cam_tilt_joint")
    return j[0] if j else None


def tof(n=25, attente=4.0):
    """Moyenne de n mesures du telemetre (None si le drone n'en a pas, inf si hors portee)."""
    if "tof" not in F:
        return None
    vals = []; vu = None; t = time.time()
    while len(vals) < n and time.time() - t < attente:
        with gz.lock:
            s = gz.scan.get(model)
        if s and s[0] != vu:
            vu = s[0]; vals.append(s[1][0] if s[1] else math.nan)
        time.sleep(0.005)
    if not vals:
        return math.nan
    fin = [v for v in vals if math.isfinite(v)]
    return (sum(fin) / len(fin), max(fin) - min(fin)) if len(fin) > len(vals) / 2 else (math.inf, 0.0)


# ---------------------------------------------------------------- 1. servo : 0 a 90 deg, et telemetre a chaque angle
objets = objets_du_monde(cfg)
lignes = []
for ang in (0, 10, 20, 30, 45, 60, 75, 90):
    d.nacelle(-ang); time.sleep(2.5)
    th = tilt(); pose = gz.pose(model)
    ligne = dict(consigne_deg=ang, angle_mesure_deg=round(math.degrees(th), 2) if th is not None else None)
    if "tof" in F:
        o, axe = tete_monde(pose, th, F["tof"], cfg)
        att, cible = distance_attendue(o, axe, objets)
        m = tof()
        ligne.update(telemetre_attendu_m=None if math.isinf(att) else round(att, 3), cible=cible,
                     telemetre_mesure_m=None if (m is None or isinstance(m, float) or math.isinf(m[0])) else round(m[0], 3),
                     dispersion_m=None if (m is None or isinstance(m, float) or math.isinf(m[0])) else round(m[1], 3),
                     formule_15_sur_sin_m=None if ang == 0 else round(ALT / math.sin(math.radians(ang)), 2))
    lignes.append(ligne); print("  ", ligne)
res["servo_et_telemetre"] = lignes

# vitesse du servo, en temps simule : passage de 20 a 70 deg pendant une course de 0 a 90 deg
d.nacelle(0); time.sleep(2.5)
with gz.lock:
    gz.trace[model] = []
d.nacelle(-90); time.sleep(3.0)
with gz.lock:
    tr = gz.trace.pop(model)


def passage(seuil_deg):
    for (t0, a0), (t1, a1) in zip(tr, tr[1:]):
        if math.degrees(a0) < seuil_deg <= math.degrees(a1):
            return t0 + (t1 - t0) * (math.radians(seuil_deg) - a0) / (a1 - a0)
    return None


t20, t70 = passage(20.0), passage(70.0)
res["servo_vitesse_deg_s"] = round(50.0 / (t70 - t20), 0) if t20 and t70 and t70 > t20 else None
res["facteur_temps_reel"] = round(gz.rtf_moyen() or 0, 2)
print("   vitesse du servo :", res["servo_vitesse_deg_s"], "deg/s simules (SG90 : 600) | facteur temps reel", res["facteur_temps_reel"])
time.sleep(2)

# ---------------------------------------------------------------- 2. camera a 90 deg : l'aire de depart doit etre la ou la geometrie la prevoit
th = tilt(); pose = gz.pose(model)
cam, axe = tete_monde(pose, th, F["camera"], cfg)
res["axe_camera_a_90deg"] = [round(x, 4) for x in axe]
with gz.lock:
    img = gz.image.get(model)
ok_img = False
if img:
    w, h, data = img
    im = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3).astype(np.float32)
    mx, mn = im.max(axis=2), im.min(axis=2)
    masque = ((mx - mn) / np.maximum(mx, 1) < 0.15) & (mx > 140)            # aire de depart : gris clair, peu sature
    ys, xs = np.nonzero(masque)
    y_cam = q_rot(pose[1], (0.0, 1.0, 0.0)); s, c = math.sin(th), math.cos(th); z_cam = q_rot(pose[1], (s, 0.0, c))
    v = (DEPART[0] - cam[0], DEPART[1] - cam[1], 0.002 - cam[2])            # centre de l'aire de depart du drone
    dot = lambda p, q: p[0] * q[0] + p[1] * q[1] + p[2] * q[2]
    fx = (w / 2.0) / math.tan(HFOV / 2.0)
    u_att = w / 2.0 - fx * dot(v, y_cam) / dot(v, axe); v_att = h / 2.0 - fx * dot(v, z_cam) / dot(v, axe)
    res["camera"] = dict(largeur=w, hauteur=h, pixels_aire=int(len(xs)), aire_attendue_px=[round(u_att, 1), round(v_att, 1)],
                         aire_vue_px=[round(float(xs.mean()), 1), round(float(ys.mean()), 1)] if len(xs) else None,
                         largeur_aire_attendue_px=round(fx * 1.0 / dot(v, axe), 1), largeur_aire_vue_px=int(xs.max() - xs.min() + 1) if len(xs) else None)
    if len(xs):
        ok_img = abs(xs.mean() - u_att) < 6 and abs(ys.mean() - v_att) < 6
    try:
        import cv2
        cv2.imwrite(os.path.join(RES, "camera_%s_90deg.png" % cfg), im[:, :, ::-1].astype(np.uint8))
    except Exception as e:
        print("   image non enregistree :", e)
    print("   camera :", res["camera"])

# ---------------------------------------------------------------- 3. topics ROS 2
liste = ros("ros2 topic list", 20)
res["topics_ros2"] = sorted(l for l in liste.splitlines() if l.startswith("/" + model))
hz = ros("timeout 14 ros2 topic hz /%s/camera/image --window 100" % model, 20)
taux = re.findall(r"average rate: ([\d.]+)", hz)
res["image_ros2_hz_horloge_reelle"] = float(taux[-1]) if taux else None
res["image_ros2_taille"] = ros("timeout 15 ros2 topic echo --once --field width /%s/camera/image; timeout 15 ros2 topic echo --once --field height /%s/camera/image" % (model, model), 40).split("---")[:2]
res["image_ros2_taille"] = [x.strip() for x in res["image_ros2_taille"]]
js = ros("timeout 15 ros2 topic echo --once /%s/joint_state" % model, 25)
res["joint_state_ros2"] = "cam_tilt_joint" in js
if "tof" in F:
    rg = ros("timeout 15 ros2 topic echo --once --field range /%s/tof/range" % model, 25)
    num = re.findall(r"-?\d+\.\d+", rg)
    res["tof_range_ros2_m"] = float(num[0]) if num else rg.strip()[:60]
print("   ROS 2 :", res["topics_ros2"], "| image", res["image_ros2_hz_horloge_reelle"], "Hz reels |", res.get("tof_range_ros2_m"))

# ---------------------------------------------------------------- 4. telemetre sur un objet pose au sol (camera a 90 deg)
if "tof" in F:
    nom, c, taille, lacet = objets[0]                    # premier objet du monde (valise)
    off = tete_monde(((0, 0, 0), (1, 0, 0, 0)), math.pi / 2, F["tof"], cfg)[0]      # decalage du rayon dans le repere du drone
    nord, est = c[1] - off[0], c[0] + off[1]             # nez au nord : avant = nord (y monde), gauche = ouest
    essais = []
    for k in range(4):
        d.aller(nord, est, ALT, tol=0.25, lacet=0.0); time.sleep(3)
        th = tilt(); pose = gz.pose(model)
        o, axe = tete_monde(pose, th, F["tof"], cfg)
        att, cible = distance_attendue(o, axe, objets)
        m = tof(40)
        essais.append(dict(cible=cible, attendu_m=round(att, 3), mesure_m=round(m[0], 3), dispersion_m=round(m[1], 3), ecart_au_centre_m=round(math.hypot(o[0] - c[0], o[1] - c[1]), 3)))
        print("   objet :", essais[-1])
        if cible == nom:
            break
        nord += c[1] - o[1]; est += c[0] - o[0]          # corrige l'ecart entre la position estimee et la position vraie
    res["telemetre_sur_objet"] = dict(objet=nom, hauteur_objet_m=taille[2], essais=essais)
    with gz.lock:
        img = gz.image.get(model)
    if img:
        try:
            import cv2
            cv2.imwrite(os.path.join(RES, "camera_%s_objet.png" % cfg), np.frombuffer(img[2], dtype=np.uint8).reshape(img[1], img[0], 3)[:, :, ::-1])
        except Exception:
            pass

# ---------------------------------------------------------------- retour
d.nacelle(0)
d.mode("RTL"); res["pose_et_desarme"] = d.attendre_desarme(300)

ok_servo = all(l["angle_mesure_deg"] is not None and abs(l["angle_mesure_deg"] - l["consigne_deg"]) < 1.5 for l in lignes)
ok_tof = True
if "tof" in F:
    for l in lignes:
        if l["telemetre_attendu_m"] is None:
            ok_tof = ok_tof and l["telemetre_mesure_m"] is None
        else:
            # tolerance : 5 cm + effet de 0,1 deg d'assiette (la distance varie de d / tan(angle) par radian : 120 m/rad a 20 deg)
            tol = 0.05 + l["telemetre_attendu_m"] / math.tan(math.radians(l["consigne_deg"])) * math.radians(0.1)
            l["tolerance_m"] = round(tol, 3)
            ok_tof = ok_tof and l["telemetre_mesure_m"] is not None and abs(l["telemetre_mesure_m"] - l["telemetre_attendu_m"]) < tol
    e = res["telemetre_sur_objet"]["essais"][-1]
    ok_tof = ok_tof and e["cible"] == res["telemetre_sur_objet"]["objet"] and abs(e["mesure_m"] - e["attendu_m"]) < 0.05
ok_ros = bool(res["image_ros2_hz_horloge_reelle"]) and res["joint_state_ros2"] and ("tof" not in F or isinstance(res.get("tof_range_ros2_m"), float))
res["verdict"] = dict(servo=ok_servo, camera=bool(ok_img and axe[2] < -0.99 or (ok_img and "tof" not in F)), telemetre=ok_tof if "tof" in F else None, ros2=ok_ros)
res["verdict"]["camera"] = bool(ok_img and res["axe_camera_a_90deg"][2] < -0.99)
sauver("tete_%s.json" % cfg, res)
print("verdict :", res["verdict"])
print("TETE_OK" if all(v is not False for v in res["verdict"].values()) else "TETE_ECHEC")
