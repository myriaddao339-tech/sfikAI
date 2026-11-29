# -*- coding: utf-8 -*-
"""02_calage_rotors.py - cale le modele de rotor Gazebo sur le banc du constructeur (MAD BSC2807 1300 KV, helice 7040, 6S).

Entree  : donnees/liens_reco.json (masse, helice, inertie du rotor), table du banc ci-dessous.
Sorties : donnees/rotor.json (parametres pour le SDF et pour ArduPilot), donnees/calage_rotors.md (le calcul ecrit).

Python standard seulement (le python.exe de FreeCAD convient).

Modele retenu : plugin LiftDrag de Gazebo, un element par pale (3 par rotor), commande en vitesse par le plugin ArduPilot.
En statique un element donne  T = 1/2 rho cla a0 S (w r)^2  et un couple  Q = 1/2 rho cda a0 S (w r)^2 r : la poussee et le
couple sont en w^2, comme MulticopterMotorModel (T = k w^2). Les deux modeles reproduisent donc le banc avec le meme ecart ;
LiftDrag est garde parce que le plugin ArduPilot le pilote directement (MulticopterMotorModel attend des messages
gz.msgs.Actuators que le plugin ArduPilot ne publie pas) et parce qu'il fait baisser la poussee quand l'air traverse le disque.
"""
import os, json, math, re

GZ = os.environ.get("SFIKA7_GAZEBO_DIR") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(GZ, "donnees")
G0 = 9.80665

# ------------------------------------------------------------------ donnees publiees
# Banc MAD Components BSC2807 1300 KV, helice 7040, 6S : gaz %, tension V, courant A, puissance W, regime tr/min, poussee g
# Source : https://rcdrone.top/products/src-mad-622-bsc-2807-fpv-drone-motor (copie : v0.8/scripts_budget/mk_note_moteur.py, TAB)
BANC = [(30, 24.11, 2.30, 55.5, 8279, 375), (35, 24.09, 3.47, 83.6, 9429, 500), (40, 24.06, 4.71, 113.3, 10575, 618),
        (45, 24.02, 6.87, 165.0, 11803, 780), (50, 23.97, 8.99, 215.5, 12888, 969), (55, 23.93, 11.53, 275.9, 13978, 1159),
        (60, 23.88, 14.51, 346.5, 14911, 1317), (70, 23.77, 20.88, 496.3, 16506, 1613), (80, 23.65, 27.97, 661.5, 17843, 1893),
        (90, 23.50, 36.97, 868.8, 18969, 2237), (100, 23.35, 45.35, 1058.9, 19721, 2388)]
KV = 1300.0            # tr/min/V (fiche MAD)
R_MOT = 0.077          # ohm (fiche MAD)
I0 = 1.06              # A a vide a 10 V (fiche MAD)
I_MAX = 45.4           # A (fiche MAD)
PAS_HELICE_M = 4 * 0.0254          # HQProp 7x4x3 : pas de 4 pouces
# Batterie et limite de courant (valeurs de l'equipe, v0.8/scripts_budget/mk_note_moteur.py)
V_NOMINAL = 21.6       # V (6S, 3,6 V par element)
R_PACK = 0.120         # ohm (estimation de l'equipe, non publiee)
P_AVIONIQUE = 8.0      # W
I_LIMITE = 40.0        # A : MOT_BAT_CURR_MAX, pack 10C. None = pas de plafond dans la simulation
CAPACITE_MAH = 4000

# ------------------------------------------------------------------ hypotheses (reprises dans le README)
RHO = 1.225            # kg/m3 : conditions du banc non decrites, atmosphere standard au niveau de la mer
R_CP = 0.75            # position de l'element de pale, en fraction du rayon (station de reference habituelle d'une helice)
PAS_SIM = 0.001        # s : pas de la physique Gazebo
MOT_SPIN_ARM, MOT_SPIN_MIN = 0.10, 0.15      # valeurs par defaut d'ArduPilot
PWM_MIN, PWM_MAX = 1000, 2000                # plage de l'ESC (MOT_PWM_MIN / MOT_PWM_MAX) : 0 a 100 % des gaz du banc


def interp(x, xs, ys):
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i])
    raise ValueError("hors table : %s" % x)


def check_table():
    """Compare la table avec la copie de l'equipe (v0.8), si elle est la."""
    p = os.path.join(os.path.dirname(GZ), "v0.8", "scripts_budget", "mk_note_moteur.py")
    if not os.path.isfile(p):
        return "copie v0.8 introuvable, table non recoupee"
    m = re.search(r"^TAB\s*=\s*(\[.*?\])\s*$", open(p, encoding="utf-8").read(), re.M | re.S)
    if not m:
        return "variable TAB introuvable dans la copie v0.8"
    tab = eval(m.group(1), {})
    same = len(tab) == len(BANC) and all(tuple(a[:6]) == tuple(b) for a, b in zip(tab, BANC))
    return "identique à la copie v0.8" if same else "DIFFÉRENTE de la copie v0.8 : à vérifier"


def main():
    L = json.load(open(os.path.join(DATA, "liens_reco.json"), encoding="utf-8"))
    Lo = json.load(open(os.path.join(DATA, "liens_olpha.json"), encoding="utf-8"))
    masse = dict(reco=L["controle"]["masse_g"], olpha=Lo["controle"]["masse_g"])
    hel = L["helice"]; R = hel["rayon"]; S = hel["aire_pale_m2"]; N = hel["pales"]
    J = L["links"]["rotor_0"]["inertia"]["izz"]
    thr = [b[0] / 100.0 for b in BANC]; P = [b[3] for b in BANC]
    w = [b[4] * 2 * math.pi / 60.0 for b in BANC]; T = [b[5] * 1e-3 * G0 for b in BANC]

    # ---- 1. plafond de poussee : puissance que le pack peut fournir a la limite de courant (methode de la note moteur v0.8)
    if I_LIMITE:
        p_mot = ((V_NOMINAL - I_LIMITE * R_PACK) * I_LIMITE - P_AVIONIQUE) / 4.0
        t_cap = interp(p_mot, P, T); w_cap_banc = interp(p_mot, P, w)
    else:
        p_mot = P[-1]; t_cap = T[-1]; w_cap_banc = w[-1]
    utile = [i for i in range(len(BANC)) if T[i] <= t_cap * 1.001] or [0, 1]

    # ---- 2. poussee : T = kT w^2, moindres carres sur la plage utile (points du banc sous le plafond)
    kT = sum(T[i] * w[i] ** 2 for i in utile) / sum(w[i] ** 4 for i in utile)

    # ---- 3. couple : non publie. Estime par le modele du moteur a courant continu (KV, resistance, courant a vide de la fiche)
    #         f.e.m. E = w / KV ; P = E I + R I^2 -> I ; Q = Kt (I - I0), Kt = 60 / (2 pi KV). ESC suppose sans pertes.
    Kt = 60.0 / (2 * math.pi * KV)
    Q = []
    for i in range(len(BANC)):
        E = BANC[i][4] / KV
        I = (-E + math.sqrt(E * E + 4 * R_MOT * P[i])) / (2 * R_MOT)
        Q.append(Kt * (I - I0))
    kQ = sum(Q[i] * w[i] ** 2 for i in utile) / sum(w[i] ** 4 for i in utile)

    # ---- 4. parametres LiftDrag (un element par pale)
    r_cp = R_CP * R
    a0 = math.atan(PAS_HELICE_M / (2 * math.pi * r_cp))            # calage de la pale a r_cp, donne par le pas de l'helice
    cla = kT / (N * 0.5 * RHO * a0 * S * r_cp ** 2)
    cda = kQ / (N * 0.5 * RHO * a0 * S * r_cp ** 3)

    # ---- 5. gaz -> regime : w = multiplier x gaz (droite par l'origine, moindres carres sur la plage utile)
    mult = sum(thr[i] * w[i] for i in utile) / sum(thr[i] ** 2 for i in utile)
    w_cap = math.sqrt(t_cap / kT)                                  # regime du modele qui donne la poussee plafond
    spin_max = round(min(0.95, w_cap / mult), 3) if I_LIMITE else 0.95
    t_min = kT * (mult * MOT_SPIN_MIN) ** 2; t_max = kT * (mult * spin_max) ** 2
    expo = (spin_max - MOT_SPIN_MIN) / (spin_max + MOT_SPIN_MIN)

    # ---- 6. boucle de vitesse du plugin ArduPilot (couple = p_gain x ecart de regime, borne a cmd_max)
    q_max = Kt * I_MAX                                             # couple maximal = constante de couple x courant maximal de la fiche
    p_gain = 0.01
    assert PAS_SIM * p_gain / J < 1.0, "p_gain trop grand pour l'inertie du rotor : boucle instable"

    def hover(m_g):
        t = m_g * 1e-3 * G0 / 4.0; wh = math.sqrt(t / kT); qh = kQ * wh * wh
        return dict(poussee_g=round(m_g / 4.0, 1), regime_rad_s=round(wh, 1), regime_tr_min=round(wh * 60 / (2 * math.pi)),
                    gaz=round(wh / mult, 4), couple_Nm=round(qh, 4), puissance_meca_W=round(qh * wh, 1),
                    erreur_statique_rad_s=round(qh / p_gain, 1), mot_thst_hover=round((t - t_min) / (t_max - t_min), 3))
    H = dict((k, hover(v)) for k, v in masse.items())

    table = []
    for i in range(len(BANC)):
        ws = mult * thr[i]; capped = bool(I_LIMITE) and thr[i] > spin_max
        table.append(dict(gaz=BANC[i][0], regime_banc=BANC[i][4], poussee_banc_g=BANC[i][5],
                          poussee_modele_au_regime_banc_g=round(kT * w[i] ** 2 / G0 * 1e3), ecart_poussee_pct=round(100 * (kT * w[i] ** 2 / T[i] - 1), 1),
                          regime_modele=round(ws * 60 / (2 * math.pi)), ecart_regime_pct=round(100 * (ws / w[i] - 1), 1),
                          couple_estime_Nm=round(Q[i], 4), rendement_moteur=round(Q[i] * w[i] / P[i], 2),
                          utile=i in utile, au_dessus_du_plafond=capped))

    out = dict(
        modele="LiftDrag (3 elements par rotor) + ArduPilotPlugin VELOCITY",
        banc=dict(source="https://rcdrone.top/products/src-mad-622-bsc-2807-fpv-drone-motor", recoupement=check_table()),
        kT_N_s2=kT, kQ_Nm_s2=kQ, rapport_couple_poussee_m=kQ / kT,
        liftdrag=dict(a0=round(a0, 5), cla=round(cla, 4), cda=round(cda, 4), area=S, air_density=RHO, r_cp=round(r_cp, 6),
                      alpha_stall=1.4, cla_stall=0.0, cda_stall=0.0, cma=0.0),
        commande=dict(multiplier=round(mult, 1), offset=0.0, servo_min=PWM_MIN, servo_max=PWM_MAX, p_gain=p_gain,
                      cmd_max=round(q_max, 4), cmd_min=round(-q_max, 4), damping=0.0),
        plafond=dict(courant_A=I_LIMITE, puissance_par_moteur_W=round(p_mot, 1), poussee_par_moteur_g=round(t_cap / G0 * 1e3),
                     regime_banc_tr_min=round(w_cap_banc * 60 / (2 * math.pi)), regime_modele_rad_s=round(w_cap, 1),
                     poussee_poids=dict((k, round(4 * t_cap / (v * 1e-3 * G0), 2)) for k, v in masse.items()),
                     poussee_poids_banc_sans_limite=dict((k, round(4 * T[-1] / (v * 1e-3 * G0), 2)) for k, v in masse.items())),
        stationnaire=H,
        ardupilot=dict(MOT_PWM_MIN=PWM_MIN, MOT_PWM_MAX=PWM_MAX, MOT_SPIN_ARM=MOT_SPIN_ARM, MOT_SPIN_MIN=MOT_SPIN_MIN, MOT_SPIN_MAX=spin_max,
                       MOT_THST_EXPO=round(expo, 3), MOT_THST_HOVER=H["reco"]["mot_thst_hover"], MOT_BAT_CURR_MAX=I_LIMITE or 0,
                       BATT_CAPACITY=CAPACITE_MAH, SIM_BATT_VOLTAGE=V_NOMINAL),
        rotor=dict(inertie_izz_kgm2=J, temps_reponse_petit_signal_s=round(J / p_gain, 4),
                   temps_stationnaire_vers_plafond_s=round(J * (w_cap - H["reco"]["regime_rad_s"]) / (q_max - kQ * w_cap ** 2), 3)),
        hypotheses=dict(rho=RHO, r_cp_fraction=R_CP, esc_sans_pertes=True, courant_a_vide_constant=I0, pas_physique_s=PAS_SIM),
        table=table)
    with open(os.path.join(DATA, "rotor.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)

    # ---- rapport
    fr = lambda x, n=1: (("%%.%df" % n) % x).replace(".", ",")
    md = []
    md.append("# Calage des rotors sur le banc (généré par `scripts/02_calage_rotors.py`)\n")
    md.append("Moteur MAD BSC2807 1300 KV, hélice 7040, 6S. Table : %s.\n" % out["banc"]["recoupement"])
    md.append("## 1. Plafond de poussée (limite de courant de %s A)\n" % (fr(I_LIMITE, 0) if I_LIMITE else "—"))
    if I_LIMITE:
        md.append("- Puissance disponible : (%s − %s × %s) × %s − %s = **%s W**, soit %s W par moteur."
                  % (fr(V_NOMINAL), fr(I_LIMITE, 0), fr(R_PACK, 3), fr(I_LIMITE, 0), fr(P_AVIONIQUE, 0), fr(4 * p_mot, 0), fr(p_mot, 0)))
        md.append("- Sur le banc, %s W correspondent à **%s g** par moteur à %s tr/min." % (fr(p_mot, 0), fr(t_cap / G0 * 1e3, 0), fr(w_cap_banc * 60 / (2 * math.pi), 0)))
        md.append("- Poussée / poids : **%s** (Reco). Sans limite, le banc donne %s." % (fr(out["plafond"]["poussee_poids"]["reco"], 2), fr(out["plafond"]["poussee_poids_banc_sans_limite"]["reco"], 1)))
        md.append("- SITL ne reçoit pas le courant de Gazebo (courant batterie = 0) : `MOT_BAT_CURR_MAX` n'agit pas en simulation. Le plafond est reproduit par `MOT_SPIN_MAX = %s`.\n" % fr(spin_max, 3))
    md.append("## 2. Poussée : T = kT · ω²\n")
    md.append("- Moindres carrés sur les %d points du banc sous le plafond : **kT = %.4e N·s²/rad²**." % (len(utile), kT))
    md.append("- Stationnaire Reco : %s g par moteur → **%s tr/min** (%s rad/s). Ce point est sous le premier point du banc (375 g) : extrapolation.\n"
              % (fr(H["reco"]["poussee_g"]), fr(H["reco"]["regime_tr_min"], 0), fr(H["reco"]["regime_rad_s"])))
    md.append("## 3. Couple de traînée : Q = kQ · ω² (non publié, estimé)\n")
    md.append("- Modèle du moteur : f.é.m. E = ω / KV ; P = E·I + R·I² donne I ; Q = Kt·(I − I0), avec Kt = 60 / (2π·KV) = %.5f N·m/A." % Kt)
    md.append("- Moindres carrés sur la plage utile : **kQ = %.4e N·m·s²/rad²**, soit Q / T = %s mm." % (kQ, fr(kQ / kT * 1e3, 2)))
    E100 = BANC[-1][4] / KV; I100 = (-E100 + math.sqrt(E100 * E100 + 4 * R_MOT * P[-1])) / (2 * R_MOT)
    md.append("- Hypothèses : ESC sans pertes, courant à vide constant (%s A). Rendement moteur calculé : %s à %s."
              % (fr(I0, 2), fr(min(t["rendement_moteur"] for t in table), 2), fr(max(t["rendement_moteur"] for t in table), 2)))
    md.append("- Limite : à 100 %% des gaz ce modèle donne %s A dans le moteur, plus que les %s A mesurés. Il n'est utilisé que sur la plage utile.\n" % (fr(I100, 0), fr(BANC[-1][2], 1)))
    md.append("## 4. Paramètres LiftDrag (un élément par pale, 3 par rotor)\n")
    md.append("| Paramètre | Valeur | Origine |\n|---|---|---|")
    md.append("| `cp` (rayon) | %s mm | %s × rayon de l'hélice (hypothèse) |" % (fr(r_cp * 1e3, 2), fr(R_CP, 2)))
    md.append("| `a0` | %s rad (%s°) | calage donné par le pas de 4 pouces à ce rayon |" % (fr(a0, 4), fr(math.degrees(a0), 1)))
    md.append("| `area` | %s mm² | contour d'une pale dans le modèle 3D (représentatif) |" % fr(S * 1e6, 0))
    md.append("| `air_density` | %s kg/m³ | atmosphère standard (hypothèse) |" % fr(RHO, 3))
    md.append("| `cla` | %s | calé sur kT |" % fr(cla, 4))
    md.append("| `cda` | %s | calé sur kQ |\n" % fr(cda, 4))
    md.append("## 5. Gaz → régime et boucle de vitesse\n")
    md.append("- `multiplier` = **%s rad/s** pour 100 %% (droite par l'origine, plage utile), PWM %d à %d." % (fr(mult, 1), PWM_MIN, PWM_MAX))
    md.append("- Couple maximal `cmd_max` = Kt × %s A = **%s N·m**." % (fr(I_MAX), fr(q_max, 3)))
    md.append("- `p_gain` = %s N·m par rad/s : écart de régime de %s rad/s en stationnaire (%s %%)." % (fr(p_gain, 3), fr(H["reco"]["erreur_statique_rad_s"]), fr(100 * H["reco"]["erreur_statique_rad_s"] / H["reco"]["regime_rad_s"], 1)))
    md.append("- Inertie du rotor %.3e kg·m² (formes du modèle 3D) : du stationnaire au plafond en %s s, limité par le couple.\n" % (J, fr(out["rotor"]["temps_stationnaire_vers_plafond_s"], 3)))
    md.append("## 6. Paramètres ArduPilot qui en découlent\n")
    md.append("| Paramètre | Valeur |\n|---|---|")
    for k, v in out["ardupilot"].items():
        md.append("| `%s` | %s |" % (k, v))
    md.append("\n`MOT_THST_EXPO` = (SPIN_MAX − SPIN_MIN) / (SPIN_MAX + SPIN_MIN) : courbe exacte d'un rotor dont le régime est proportionnel aux gaz.\n")
    md.append("## 7. Modèle contre banc\n")
    md.append("| Gaz % | Régime banc | Poussée banc g | Poussée modèle au même régime g | Écart % | Régime modèle aux mêmes gaz | Écart % | Plage |\n|---|---|---|---|---|---|---|---|")
    for t in table:
        md.append("| %d | %d | %d | %d | %s | %d | %s | %s |" % (t["gaz"], t["regime_banc"], t["poussee_banc_g"], t["poussee_modele_au_regime_banc_g"], fr(t["ecart_poussee_pct"]),
                                                             t["regime_modele"], fr(t["ecart_regime_pct"]), "utile" if t["utile"] else ("hors plafond" if t["au_dessus_du_plafond"] else "—")))
    md.append("\nAu-dessus du plafond, le modèle n'est pas calé : le régime réel sature, celui du modèle resterait proportionnel aux gaz.")
    with open(os.path.join(DATA, "calage_rotors.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")

    print("kT = %.4e  kQ = %.4e  cla = %.4f  cda = %.4f  a0 = %.4f" % (kT, kQ, cla, cda, a0))
    print("multiplier = %.1f rad/s  cmd_max = %.3f N.m  spin_max = %.3f  expo = %.3f" % (mult, q_max, spin_max, expo))
    print("plafond : %.0f g par moteur, poussee/poids %.2f" % (t_cap / G0 * 1e3, out["plafond"]["poussee_poids"]["reco"]))
    print("stationnaire reco :", H["reco"])
    for t in table:
        print("  %3d %%  banc %5d tr/min %4d g | modele %4d g (%+.1f %%) | regime modele %5d (%+.1f %%) | Q %.4f eta %.2f %s"
              % (t["gaz"], t["regime_banc"], t["poussee_banc_g"], t["poussee_modele_au_regime_banc_g"], t["ecart_poussee_pct"], t["regime_modele"], t["ecart_regime_pct"],
                 t["couple_estime_Nm"], t["rendement_moteur"], "utile" if t["utile"] else ""))
    print("CALAGE_OK")


if __name__ == "__main__":
    main()
