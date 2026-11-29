# Sfika 7″ dans Gazebo : notice rapide pour l'équipe

Ce dossier contient les deux drones simulés (**Reco** et **Olpha**), un monde de test et un script qui lance tout.
Il faut Docker et l'image `sim-env` du dépôt `sfikAI`. Toutes les commandes se tapent dans le terminal Ubuntu (WSL).

## 1. Mettre l'image Docker à jour (une seule fois, environ 5 minutes)

L'image a reçu un ajout : le pont entre Gazebo et ROS 2. Sans lui, pas d'image caméra ni de distance sur ROS 2.

```bash
cd sfikAI                                # pas encore le dépôt ? git clone https://github.com/myriaddao339-tech/sfikAI.git
git pull
git switch feat/sim-env-ros-gz-bridge    # inutile une fois la branche fusionnée dans main
cd sim-env
./sim.sh build
```

Si tu avais déjà construit l'image, Docker ne refait que la nouvelle étape (quelques minutes). Sinon, compte 30 à 50 minutes.

## 2. Récupérer ce dossier

Rien à faire : le dossier `gazebo` est dans le dépôt `sfikAI`, tu l'as reçu avec le `git pull`.

## 3. Lancer

```bash
cd sfikAI/gazebo
./lancer.sh duo      # les deux drones ; "reco" ou "olpha" pour un seul
```

La fenêtre Gazebo s'ouvre. Attends 40 secondes avant d'armer. `Ctrl-C` arrête tout.

## 4. Se connecter

| | Reco | Olpha |
|---|---|---|
| Mission Planner (UDP) | port 14550 | port 14560 |
| Scripts ou MAVROS (UDP local) | port 14555 | port 14565 |

Pour ouvrir un second terminal dans la simulation : `docker exec -it sfika7-sim bash`.

## 5. Lire les capteurs sur ROS 2

```bash
ros2 topic list | grep sfika7
```

- Image caméra : `/sfika7_reco/camera/image`
- Distance du télémètre : `/sfika7_reco/tof/range`
- Angle du servo : `/sfika7_reco/joint_state`

## 6. Utiliser les drones dans ta propre simulation

Les modèles sont dans `models/`. Indique ce dossier à Gazebo, puis ajoute le drone dans ton monde :

```bash
export GZ_SIM_RESOURCE_PATH=/chemin/vers/gazebo/models:$GZ_SIM_RESOURCE_PATH
```

```xml
<include><uri>model://sfika7_reco</uri><pose>0 0 0.087 0 0 1.5708</pose></include>
```

Lance ensuite ArduPilot SITL avec le fichier `params/sfika7.parm` (voir `launch/sfika7.sh` pour la commande exacte).

## 7. Refaire le modèle quand le 3D change (pôle hardware seulement)

Inutile pour lancer la simulation. Il faut FreeCAD sous Windows et le dossier du modèle 3D (`Sfika7p\v0.9\`), qui n'est **pas** dans ce dépôt : indique son chemin avec `-Source` et `-Controles`. Dans PowerShell, depuis le dossier `gazebo` :

```powershell
powershell -ExecutionPolicy Bypass -File scripts\regenerer.ps1 -Source "C:\chemin\vers\Sfika7p\v0.9\sfika7_v09.py" -Controles "C:\chemin\vers\Sfika7p\v0.9\controles_v0.9.json"
```

Puis, dans le terminal Ubuntu, `./tests/valider.sh` revérifie tout en simulation (environ 25 minutes).

Le détail (hypothèses, résultats des tests) est dans `README_gazebo.md`.
