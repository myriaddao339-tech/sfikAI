# Calage des rotors sur le banc (généré par `scripts/02_calage_rotors.py`)

Moteur MAD BSC2807 1300 KV, hélice 7040, 6S. Table : identique à la copie v0.8.

## 1. Plafond de poussée (limite de courant de 40 A)

- Puissance disponible : (21,6 − 40 × 0,120) × 40 − 8 = **664 W**, soit 166 W par moteur.
- Sur le banc, 166 W correspondent à **784 g** par moteur à 11824 tr/min.
- Poussée / poids : **2,66** (Reco). Sans limite, le banc donne 8,1.
- SITL ne reçoit pas le courant de Gazebo (courant batterie = 0) : `MOT_BAT_CURR_MAX` n'agit pas en simulation. Le plafond est reproduit par `MOT_SPIN_MAX = 0,445`.

## 2. Poussée : T = kT · ω²

- Moindres carrés sur les 4 points du banc sous le plafond : **kT = 4.9806e-06 N·s²/rad²**.
- Stationnaire Reco : 294,5 g par moteur → **7272 tr/min** (761,5 rad/s). Ce point est sous le premier point du banc (375 g) : extrapolation.

## 3. Couple de traînée : Q = kQ · ω² (non publié, estimé)

- Modèle du moteur : f.é.m. E = ω / KV ; P = E·I + R·I² donne I ; Q = Kt·(I − I0), avec Kt = 60 / (2π·KV) = 0.00735 N·m/A.
- Moindres carrés sur la plage utile : **kQ = 7.0080e-08 N·m·s²/rad²**, soit Q / T = 14,07 mm.
- Hypothèses : ESC sans pertes, courant à vide constant (1,06 A). Rendement moteur calculé : 0,77 à 0,82.
- Limite : à 100 % des gaz ce modèle donne 55 A dans le moteur, plus que les 45,4 A mesurés. Il n'est utilisé que sur la plage utile.

## 4. Paramètres LiftDrag (un élément par pale, 3 par rotor)

| Paramètre | Valeur | Origine |
|---|---|---|
| `cp` (rayon) | 66,68 mm | 0,75 × rayon de l'hélice (hypothèse) |
| `a0` | 0,2379 rad (13,6°) | calage donné par le pas de 4 pouces à ce rayon |
| `area` | 1158 mm² | contour d'une pale dans le modèle 3D (représentatif) |
| `air_density` | 1,225 kg/m³ | atmosphère standard (hypothèse) |
| `cla` | 2,2137 | calé sur kT |
| `cda` | 0,4672 | calé sur kQ |

## 5. Gaz → régime et boucle de vitesse

- `multiplier` = **2791,0 rad/s** pour 100 % (droite par l'origine, plage utile), PWM 1000 à 2000.
- Couple maximal `cmd_max` = Kt × 45,4 A = **0,333 N·m**.
- `p_gain` = 0,010 N·m par rad/s : écart de régime de 4,1 rad/s en stationnaire (0,5 %).
- Inertie du rotor 2.219e-05 kg·m² (formes du modèle 3D) : du stationnaire au plafond en 0,047 s, limité par le couple.

## 6. Paramètres ArduPilot qui en découlent

| Paramètre | Valeur |
|---|---|
| `MOT_PWM_MIN` | 1000 |
| `MOT_PWM_MAX` | 2000 |
| `MOT_SPIN_ARM` | 0.1 |
| `MOT_SPIN_MIN` | 0.15 |
| `MOT_SPIN_MAX` | 0.445 |
| `MOT_THST_EXPO` | 0.496 |
| `MOT_THST_HOVER` | 0.296 |
| `MOT_BAT_CURR_MAX` | 40.0 |
| `BATT_CAPACITY` | 4000 |
| `SIM_BATT_VOLTAGE` | 21.6 |

`MOT_THST_EXPO` = (SPIN_MAX − SPIN_MIN) / (SPIN_MAX + SPIN_MIN) : courbe exacte d'un rotor dont le régime est proportionnel aux gaz.

## 7. Modèle contre banc

| Gaz % | Régime banc | Poussée banc g | Poussée modèle au même régime g | Écart % | Régime modèle aux mêmes gaz | Écart % | Plage |
|---|---|---|---|---|---|---|---|
| 30 | 8279 | 375 | 382 | 1,8 | 7996 | -3,4 | utile |
| 35 | 9429 | 500 | 495 | -1,0 | 9328 | -1,1 | utile |
| 40 | 10575 | 618 | 623 | 0,8 | 10661 | 0,8 | utile |
| 45 | 11803 | 780 | 776 | -0,5 | 11994 | 1,6 | utile |
| 50 | 12888 | 969 | 925 | -4,5 | 13326 | 3,4 | hors plafond |
| 55 | 13978 | 1159 | 1088 | -6,1 | 14659 | 4,9 | hors plafond |
| 60 | 14911 | 1317 | 1238 | -6,0 | 15992 | 7,2 | hors plafond |
| 70 | 16506 | 1613 | 1517 | -5,9 | 18657 | 13,0 | hors plafond |
| 80 | 17843 | 1893 | 1773 | -6,3 | 21322 | 19,5 | hors plafond |
| 90 | 18969 | 2237 | 2004 | -10,4 | 23987 | 26,5 | hors plafond |
| 100 | 19721 | 2388 | 2166 | -9,3 | 26653 | 35,1 | hors plafond |

Au-dessus du plafond, le modèle n'est pas calé : le régime réel sature, celui du modèle resterait proportionnel aux gaz.
