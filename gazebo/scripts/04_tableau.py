# -*- coding: utf-8 -*-
"""04_tableau.py - ecrit le tableau attendu / obtenu (donnees/tableau_validation.md) a partir des resultats des tests.

Entrees : donnees/liens_*.json, donnees/rotor.json, tests/resultats/*.json (ecrits par tests/valider.sh).
Python standard seulement. A relancer apres tests/valider.sh, puis recopier le tableau dans README_gazebo.md.
"""
import json, math, os, sys

GZ = os.environ.get("SFIKA7_GAZEBO_DIR") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def lire(*p):
    f = os.path.join(GZ, *p)
    return json.load(open(f, encoding="utf-8")) if os.path.isfile(f) else None


def fr(x, n=1):
    if x is None:
        return "—"
    return (("%%.%df" % n) % x).replace(".", ",")


def ok(b):
    return "non testé" if b is None else ("oui" if b else "**NON**")


def main():
    R = lire("donnees", "rotor.json")
    L = dict((c, lire("donnees", "liens_%s.json" % c)) for c in ("reco", "olpha"))
    S = dict((c, lire("tests", "resultats", "statique_%s.json" % c)) for c in ("reco", "olpha"))
    V = dict((c, lire("tests", "resultats", "vol_%s.json" % c)) for c in ("reco", "olpha"))
    T = dict((c, lire("tests", "resultats", "tete_%s.json" % c)) for c in ("reco", "olpha"))
    D = lire("tests", "resultats", "duo.json")
    md = ["| Contrôle | Attendu | Obtenu Reco | Obtenu Olpha |", "|---|---|---|---|"]

    def row(nom, att, f):
        md.append("| %s | %s | %s | %s |" % (nom, att, f("reco"), f("olpha")))

    c = dict((k, L[k]["controle"]) for k in L)
    row("Masse en vol (g)", "%s / %s" % (fr(c["reco"]["masse_json_g"]), fr(c["olpha"]["masse_json_g"])), lambda k: fr(S[k]["masse_gz_g"], 1) if S[k] else fr(c[k]["masse_g"], 1) + " (export)")
    row("Centre de gravité, tête à 30° (mm, repère FreeCAD)", "%s / %s" % (c["reco"]["cg_json_mm"], c["olpha"]["cg_json_mm"]), lambda k: str([round(x, 1) for x in c[k]["cg_tete_dessin_mm"]]))
    row("Masse de la tête mobile (g)", "≈ 20,6 / ≈ 9,2", lambda k: fr(c[k]["masse_tete_g"], 1))
    row("Chargement sans erreur ni avertissement d'inertie", "0", lambda k: str(S[k]["erreurs_au_chargement"]) if S[k] else "non testé")
    row("Posé au sol : hauteur de l'origine (m), roulis / tangage (rad)", "0,085 ; 0 / 0", lambda k: "%s ; %s / %s" % (fr(S[k]["pose_au_sol"]["z_m"], 3), fr(S[k]["pose_au_sol"]["roulis_rad"], 3), fr(S[k]["pose_au_sol"]["tangage_rad"], 3)) if S[k] else "non testé")
    att = R["stationnaire"]
    row("Stationnaire à 15 m : altitude (m)", "15,0", lambda k: "%s ± %s" % (fr(V[k]["stationnaire"]["altitude_m"]["moyenne"], 2), fr(V[k]["stationnaire"]["altitude_m"]["ecart_type"], 2)) if V[k] else "non testé")
    row("Régime des rotors en stationnaire (tr/min)", "%d / %d" % (att["reco"]["regime_tr_min"], att["olpha"]["regime_tr_min"]),
        lambda k: "%d (%s %%)" % (V[k]["stationnaire"]["regime_moyen_tr_min"], fr(V[k]["stationnaire"]["ecart_regime_pct"])) if V[k] else "non testé")
    row("Gaz en stationnaire (0 à 1)", "%s / %s" % (fr(att["reco"]["gaz"], 3), fr(att["olpha"]["gaz"], 3)), lambda k: fr(V[k]["stationnaire"]["gaz_mesure"], 3) if V[k] else "non testé")
    row("Oscillation : écart-type roulis / tangage (°)", "< 1", lambda k: "%s / %s" % (fr(V[k]["stationnaire"]["roulis_deg"]["ecart_type"], 2), fr(V[k]["stationnaire"]["tangage_deg"]["ecart_type"], 2)) if V[k] else "non testé")
    row("Mission AUTO : points atteints, altitude mini / maxi (m)", "4 sur 4 ; 15", lambda k: "%d sur %d ; %s / %s" % (len(V[k]["mission"]["atteints"]), V[k]["mission"]["points"], fr(V[k]["mission"]["altitude_min_m"], 2), fr(V[k]["mission"]["altitude_max_m"], 2)) if V[k] else "non testé")
    row("RTL : posé et désarmé au point de départ", "oui", lambda k: ok(V[k]["rtl_pose_et_desarme"]) if V[k] else "non testé")

    def servo(k):
        if not T[k]:
            return "non testé"
        e = max(abs(l["angle_mesure_deg"] - l["consigne_deg"]) for l in T[k]["servo_et_telemetre"])
        return "écart maxi %s°" % fr(e, 2)
    row("Servo en vol : consignes 0 à 90°", "angle = consigne", servo)
    row("Servo : vitesse en temps simulé (°/s)", "600 (0,1 s pour 60°)", lambda k: fr(T[k].get("servo_vitesse_deg_s"), 0) if T[k] else "non testé")
    row("Caméra à 90° : axe de visée (z monde)", "−1", lambda k: fr(T[k]["axe_camera_a_90deg"][2], 4) if T[k] else "non testé")
    row("Caméra à 90° : aire de départ dans l'image (pixel prévu → vu)", "identiques", lambda k: "%s → %s" % (T[k]["camera"]["aire_attendue_px"], T[k]["camera"]["aire_vue_px"]) if T[k] and T[k].get("camera") else "non testé")
    row("Image sur ROS 2", "640 × 480, 30 images/s simulées", lambda k: "%s × %s, %s images/s réelles (temps réel × %s)" % (T[k]["image_ros2_taille"][0], T[k]["image_ros2_taille"][1], fr(T[k]["image_ros2_hz_horloge_reelle"]), fr(T[k]["facteur_temps_reel"], 2)) if T[k] else "non testé")
    if T["reco"]:
        for l in T["reco"]["servo_et_telemetre"]:
            a = l["consigne_deg"]
            md.append("| Télémètre à 15 m, caméra à %d° (m) | %s | %s | sans télémètre |"
                      % (a, "hors portée" if l["telemetre_attendu_m"] is None else "%s (15 / sin = %s)" % (fr(l["telemetre_attendu_m"], 2), fr(l["formule_15_sur_sin_m"], 2)),
                         "hors portée" if l["telemetre_mesure_m"] is None else fr(l["telemetre_mesure_m"], 2)))
        o = T["reco"].get("telemetre_sur_objet")
        if o:
            e = o["essais"][-1]
            md.append("| Télémètre sur la %s (hauteur %s m), à la verticale (m) | %s | %s (touche : %s) | sans télémètre |" % (o["objet"], fr(o["hauteur_objet_m"], 2), fr(e["attendu_m"], 2), fr(e["mesure_m"], 2), e["cible"]))
    if D:
        md.append("| Deux drones ensemble : identifiants MAVLink, ports | 1 et 2, distincts | SYSID %d, UDP %d | SYSID %d, UDP %d |"
                  % (D["identifiants"]["reco"]["sysid"], D["identifiants"]["reco"]["port"], D["identifiants"]["olpha"]["sysid"], D["identifiants"]["olpha"]["port"]))
        md.append("| Deux drones : stationnaire simultané, écart-type roulis / tangage (°) | < 1 | %s / %s | %s / %s |"
                  % (fr(D["stationnaire"]["reco"]["roulis_deg"]["ecart_type"], 2), fr(D["stationnaire"]["reco"]["tangage_deg"]["ecart_type"], 2),
                     fr(D["stationnaire"]["olpha"]["roulis_deg"]["ecart_type"], 2), fr(D["stationnaire"]["olpha"]["tangage_deg"]["ecart_type"], 2)))
        md.append("| Deux drones : Reco mesure la cible, Olpha la rejoint, retour des deux | télémètre %s m ; écart < 1 m ; posés au départ | télémètre %s m ; posé à %s m du départ | à %s m de la cible ; posé à %s m du départ |"
                  % (fr(D["reco_sur_la_cible"]["telemetre_attendu_m"], 2), fr(D["reco_sur_la_cible"]["telemetre_mesure_m"], 2), fr(D["retour"]["sfika7_reco"]["ecart_au_depart_m"], 2),
                     fr(D["olpha_sur_la_cible"]["ecart_olpha_cible_m"], 2), fr(D["retour"]["sfika7_olpha"]["ecart_au_depart_m"], 2)))
        md.append("| Deux drones : facteur temps réel (sans fenêtre) | — | %s | idem |" % fr(D["facteur_temps_reel"], 2))
    p = R["plafond"]
    md.append("| Poussée / poids avec la limite de 40 A | ≈ 2,7 | %s (modèle) | %s (modèle) |" % (fr(p["poussee_poids"]["reco"], 2), fr(p["poussee_poids"]["olpha"], 2)))
    out = os.path.join(GZ, "donnees", "tableau_validation.md")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(md) + "\n")
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")      # console Windows en cp1252
    except Exception:
        pass
    print("\n".join(md))


if __name__ == "__main__":
    main()
