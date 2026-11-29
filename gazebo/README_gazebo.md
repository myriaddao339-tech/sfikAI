# Sfika 7″ — modèle Gazebo (v0.9)

Deux modèles générés depuis le modèle 3D `..\v0.9\sfika7_v09.py` : **`sfika7_reco`** (caméra sur servo + télémètre TOFSense F2P) et **`sfika7_olpha`** (caméra sur servo, module BME688 en masse et forme seulement).
Ils volent sous ArduPilot SITL. Testés dans l'image Docker `sim-env:1` : Gazebo Harmonic (gz-sim 8.15.0), ArduPilot `9bbfed9` (4.8.0-dev), `ardupilot_gazebo` `082a0fe`, ROS 2 Humble.

> L'image doit contenir `ros_gz_bridge` : reconstruire `sim-env` depuis la branche `feat/sim-env-ros-gz-bridge` du dépôt `sfikAI` (`./sim.sh build`, quelques minutes).

## 1. Lancer

Dans le terminal Ubuntu (WSL), depuis ce dossier :

```bash
./lancer.sh duo      # Reco + Olpha ensemble
./lancer.sh reco     # Reco seul
./lancer.sh olpha    # Olpha seul
```

Depuis PowerShell, dans ce dossier : `wsl ./lancer.sh duo`. `Ctrl-C` arrête tout.

| Option (devant la commande) | Effet |
|---|---|
| `HEADLESS=1` | sans fenêtre Gazebo (plus léger) |
| `GCS_IP=192.168.1.20` | Mission Planner sur une autre machine (par défaut : l'hôte Windows sous WSL) |
| `ROS_BRIDGE=0` | sans topics ROS 2 |
| `KEEP_PARAMS=1` | garde les paramètres ArduPilot du lancement précédent |

Autre terminal dans la simulation : `docker exec -it sfika7-sim bash` (ROS 2 déjà sourcé). Journaux : `/tmp/sfika7/` dans le conteneur.

Le pôle software peut aussi monter ce dossier dans son conteneur `sim-env` (`SIM_WS=<ce dossier> ./sim.sh start`) puis lancer `/workspace/launch/sfika7.sh duo`.

### Ports et identifiants

| Drone | SYSID | Mission Planner | MAVROS ou scripts | TCP | Gazebo ↔ SITL |
|---|---|---|---|---|---|
| Reco | 1 | UDP **14550** | UDP local 14555 | 5763 | 9002 (instance 0) |
| Olpha | 2 | UDP **14560** | UDP local 14565 | 5773 | 9012 (instance 1) |

- **Mission Planner** : choisir `UDP`, `Connect`, port `14550`. Pour le second drone : clic droit dans la zone de connexion, `Connection Options`, `UDP`, port `14560`. Si rien n'arrive, autoriser Mission Planner dans le pare-feu Windows.
- **MAVROS** (un par drone) : `ros2 launch mavros apm.launch fcu_url:=udp://:14555@ namespace:=reco/mavros tgt_system:=1`, et `udp://:14565@`, `olpha/mavros`, `tgt_system:=2` pour Olpha.
- **Repère local commun** : les deux drones ont la même origine locale NED (l'aire de départ de Reco ; Olpha part 3 m à l'est). Une position locale relevée par Reco est directement utilisable par Olpha.

## 2. Topics ROS 2

| Topic | Type | Contenu |
|---|---|---|
| `/sfika7_reco/camera/image` | `sensor_msgs/Image` | 640 × 480, RGB, 30 images/s simulées |
| `/sfika7_reco/camera/camera_info` | `sensor_msgs/CameraInfo` | champ horizontal 53,5° |
| `/sfika7_reco/tof/range` | `sensor_msgs/Range` | **distance du télémètre** en m ; `inf` = hors portée (0,05 à 50 m), 50 Hz |
| `/sfika7_reco/tof/scan` | `sensor_msgs/LaserScan` | la même mesure, balayage à un rayon |
| `/sfika7_reco/joint_state` | `sensor_msgs/JointState` | `cam_tilt_joint` : **angle du servo** en rad (0 = horizontale, 1,5708 = verticale vers le bas) ; `rotor_i_joint` : régime en rad/s |
| `/clock` | `rosgraph_msgs/Clock` | temps simulé |

Olpha a les mêmes topics sous `/sfika7_olpha/`, sans `tof`. Les topics ne sont relayés que s'ils ont un abonné.
Le télémètre n'est **pas** déclaré dans ArduPilot : il est branché sur le Raspberry Pi, pas sur le contrôleur de vol.

## 3. Incliner la caméra

Le servo est sur la **sortie 5** du contrôleur, en inclinaison de nacelle (`SERVO5_FUNCTION = 7`, `MNT1_TYPE = 1`). On commande un angle en degrés par MAVLink : **0 = horizontale, −90 = verticale vers le bas**.

```python
# pymavlink : caméra à 45° vers le bas
m.mav.command_long_send(m.target_system, m.target_component,
                        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                        -45, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
```

ArduPilot compense le tangage du drone : l'angle demandé est compté par rapport à l'horizon. Avec MAVROS : `/…/mavros/mount_control/command`.

## 4. Attendu / obtenu

Mesuré par `tests/valider.sh` (simulation sans fenêtre). Détail : `tests/resultats/*.json`.

| Contrôle | Attendu | Obtenu Reco | Obtenu Olpha |
|---|---|---|---|
| Masse en vol (g) | 1178,0 / 1178,7 | 1178,0 | 1178,7 |
| Centre de gravité, tête à 30° (mm, repère FreeCAD) | [0.2, 1.5, 24.5] / [0.5, 0.5, 24.6] | [0.2, 1.5, 24.5] | [0.5, 0.5, 24.6] |
| Masse de la tête mobile (g) | ≈ 20,6 / ≈ 9,2 | 20,6 | 9,2 |
| Chargement sans erreur ni avertissement d'inertie | 0 | 0 | 0 |
| Posé au sol : hauteur de l'origine (m), roulis / tangage (rad) | 0,085 ; 0 / 0 | 0,085 ; 0,000 / 0,000 | 0,085 ; 0,000 / 0,000 |
| Stationnaire à 15 m : altitude (m) | 15,0 | 15,00 ± 0,01 | 15,00 ± 0,01 |
| Régime des rotors en stationnaire (tr/min) | 7272 / 7274 | 7269 (-0,0 %) | 7271 (-0,0 %) |
| Gaz en stationnaire (0 à 1) | 0,273 / 0,273 | 0,274 | 0,274 |
| Oscillation : écart-type roulis / tangage (°) | < 1 | 0,03 / 0,03 | 0,02 / 0,01 |
| Mission AUTO : points atteints, altitude mini / maxi (m) | 4 sur 4 ; 15 | 4 sur 4 ; 14,94 / 15,03 | 4 sur 4 ; 14,94 / 15,03 |
| RTL : posé et désarmé au point de départ | oui | oui | oui |
| Servo en vol : consignes 0 à 90° | angle = consigne | écart maxi 0,08° | écart maxi 0,10° |
| Servo : vitesse en temps simulé (°/s) | 600 (0,1 s pour 60°) | 600 | 600 |
| Caméra à 90° : axe de visée (z monde) | −1 | -1,0000 | -1,0000 |
| Caméra à 90° : aire de départ dans l'image (pixel prévu → vu) | identiques | [320.1, 243.0] → [319.5, 243.0] | [319.4, 243.9] → [319.0, 243.5] |
| Image sur ROS 2 | 640 × 480, 30 images/s simulées | 640 × 480, 23,1 images/s réelles (temps réel × 0,68) | 640 × 480, 25,6 images/s réelles (temps réel × 0,91) |
| Télémètre à 15 m, caméra à 0° (m) | hors portée | hors portée | sans télémètre |
| Télémètre à 15 m, caméra à 10° (m) | hors portée | hors portée | sans télémètre |
| Télémètre à 15 m, caméra à 20° (m) | 43,78 (15 / sin = 43,86) | 43,77 | sans télémètre |
| Télémètre à 15 m, caméra à 30° (m) | 29,87 (15 / sin = 30,00) | 29,89 | sans télémètre |
| Télémètre à 15 m, caméra à 45° (m) | 21,15 (15 / sin = 21,21) | 21,17 | sans télémètre |
| Télémètre à 15 m, caméra à 60° (m) | 17,27 (15 / sin = 17,32) | 17,27 | sans télémètre |
| Télémètre à 15 m, caméra à 75° (m) | 15,47 (15 / sin = 15,53) | 15,47 | sans télémètre |
| Télémètre à 15 m, caméra à 90° (m) | 14,94 (15 / sin = 15,00) | 14,94 | sans télémètre |
| Télémètre sur la valise (hauteur 0,22 m), à la verticale (m) | 14,72 | 14,72 (touche : valise) | sans télémètre |
| Deux drones ensemble : identifiants MAVLink, ports | 1 et 2, distincts | SYSID 1, UDP 14555 | SYSID 2, UDP 14565 |
| Deux drones : stationnaire simultané, écart-type roulis / tangage (°) | < 1 | 0,07 / 0,12 | 0,04 / 0,13 |
| Deux drones : Reco mesure la cible, Olpha la rejoint, retour des deux | télémètre 14,72 m ; écart < 1 m ; posés au départ | télémètre 14,72 m ; posé à 0,02 m du départ | à 0,01 m de la cible ; posé à 0,01 m du départ |
| Deux drones : facteur temps réel (sans fenêtre) | — | 0,64 | idem |
| Poussée / poids avec la limite de 40 A | ≈ 2,7 | 2,66 (modèle) | 2,66 (modèle) |

## 5. Hypothèses

Valeurs non publiées ou choix de simulation. Aucune ne vient d'une mesure sur le drone.

| Sujet | Hypothèse | Effet |
|---|---|---|
| Part tournante du moteur | 45 % de la masse du moteur (21 g) tourne avec l'hélice | inertie du rotor : 2,2 × 10⁻⁵ kg·m² |
| Couple de traînée de l'hélice | estimé par le modèle du moteur (KV, résistance, courant à vide de la fiche), ESC sans pertes | Q / T ≈ 14 mm ; autorité en lacet |
| Réponse du moteur | pas de constante de temps publiée : boucle de vitesse rapide, couple borné à Kt × 45,4 A = 0,33 N·m | du stationnaire au plafond en ≈ 0,05 s |
| Banc moteur | hélice « 7040 » assimilée à la HQProp 7×4×3 ; le stationnaire (294 g) est sous le premier point (375 g) : extrapolation en T ∝ ω² | régime en stationnaire |
| Air | 1,225 kg/m³ ; élément de pale à 75 % du rayon ; aire de pale = contour du modèle 3D | paramètres `cla`, `cda` du calage |
| Limite de 40 A | SITL ne reçoit pas le courant de Gazebo : `MOT_BAT_CURR_MAX` est sans effet. Le plafond est reproduit par `MOT_SPIN_MAX` | poussée / poids plafonnée à ≈ 2,7 ; au-dessus, le modèle n'est pas calé |
| Batterie | tension fixe de 21,6 V, pas de décharge | l'autonomie n'est pas simulée |
| Traînée du drone | non modélisée (seule la traînée des rotors existe) | vitesse maximale optimiste |
| Réglages de vol | PID par défaut d'ArduPilot SITL (`copter.parm`) | ce ne sont pas les réglages du vrai drone |
| Servo SG90 | 0,1 s pour 60° et 1,8 kgf·cm (valeurs typiques de fiche) ; PWM 1000 = verticale, 2000 = horizontale | à régler sur le vrai servo (`SERVO5_MIN/MAX`) |
| Caméra | optique de la caméra officielle (53,5°), 640 × 480, sans distorsion ni bruit | le clone OV5647 n'est pas mesuré |
| Télémètre | un seul rayon (pas le cône de 1 à 2°), bruit gaussien σ = 1 cm (± 3 cm pris comme 3 σ), 50 Hz, fenêtre au centre de la face avant | |
| Lidar simulé | Gazebo lit la distance 0,45° à côté de l'axe ; le capteur est tourné d'autant pour compenser (`TOF_CORRECTION`) | sans correction : −1,3 % à 30°, −2,1 % à 20° |
| Collisions | boîtes simples : 4 pieds, châssis, batterie, ventre, bras, GPS, tête | |
| Géométrie | celles du modèle 3D : contours du châssis représentatifs, hauteur du moteur 20 mm | |
| Lieu | origine par défaut d'ArduPilot SITL (CMAC, Australie), nez au nord | changer `LIEU` dans `03_generer_sdf.py` |

Le calcul complet du calage des rotors est dans `donnees/calage_rotors.md`.

## 6. Refaire le modèle quand le 3D change

```powershell
powershell -ExecutionPolicy Bypass -File scripts\regenerer.ps1
```

| Étape | Script | Sortie |
|---|---|---|
| 1 | `01_export_freecad.py` (FreeCADCmd) | maillages, masses, centres de gravité, inerties : `donnees/liens_*.json` |
| 2 | `02_calage_rotors.py` | calage sur le banc : `donnees/rotor.json`, `donnees/calage_rotors.md` |
| 3 | `03_generer_sdf.py` | `models/`, `worlds/`, `params/sfika7.parm`, `config/` |

Pour une nouvelle version du modèle 3D : `-Source <script .py> -Controles <controles .json>`. L'étape 1 s'arrête sur un avertissement si la masse ou le centre de gravité ne correspondent plus au fichier de contrôles.

Puis, dans WSL : `./tests/valider.sh` (20 à 25 minutes) refait toute la validation, et `scripts/04_tableau.py` refait le tableau ci-dessus.

## 7. Fichiers

```
gazebo/
├── README_gazebo.md
├── lancer.sh                 # lance la simulation depuis l'hôte (docker run)
├── launch/sfika7.sh          # Gazebo + SITL + pont ROS 2, dans le conteneur
├── models/sfika7_reco/       # model.sdf, model.config, meshes/ (générés)
├── models/sfika7_olpha/
├── worlds/                   # sfika7_reco.sdf, sfika7_olpha.sdf, sfika7_duo.sdf : sol plat, valise, deux sacs
├── params/sfika7.parm        # paramètres ArduPilot SITL (cadre, moteurs, batterie, nacelle)
├── config/                   # pont ROS 2 (bridge_*.yaml), drones.env
├── ros/tof_range.py          # distance du télémètre en sensor_msgs/Range
├── scripts/                  # 01 à 04 + regenerer.ps1
├── donnees/                  # liens_*.json, rotor.json, calage_rotors.md, tableau_validation.md
└── tests/                    # valider.sh, 01 à 05, resultats/
```

## 8. Limites connues

- **Vitesse** : tout est rendu sur le processeur. Facteur temps réel mesuré sur le PC de développement (12 cœurs) : 0,7 à 0,9 avec un drone sans fenêtre, 0,6 avec deux drones sans fenêtre, **0,44 avec deux drones, la fenêtre et les caméras actives**. Pour la vidéo, accélérer l'enregistrement d'un facteur 2,3.
- **Démarrage** : attendre environ 40 s après le lancement (message `EKF3 IMU0 is using GPS`) avant d'armer en GUIDED. Un mode demandé dans les toutes premières secondes peut être écrasé par l'interrupteur de mode de la radio simulée.
- **Mission Planner** n'a pas été essayé lui-même. Vérifié : les trames MAVLink des deux drones arrivent bien sur Windows, ports 14550 et 14560.
- **MAVROS** avec les deux drones n'a pas été essayé (la commande du §1 est donnée telle quelle).
- **Batterie** : pas de décharge, pas de limite de courant réelle (voir §5).
- **Odeurs** : le BME688 d'Olpha n'est pas simulé.
- Fermer le terminal arrête la simulation. WSL s'éteint tout seul quand plus rien ne tourne.
