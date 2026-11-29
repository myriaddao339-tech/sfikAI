# Sfika 7″ dans Gazebo : notice rapide pour l'équipe

Ce dossier contient les deux drones simulés (**Reco** et **Olpha**), un monde de test et un script qui lance tout.
Il faut Docker et l'image `sim-env` du dépôt `sfikAI`. Toutes les commandes se tapent dans le terminal Ubuntu (WSL).

## 1. Mettre l'image Docker à jour (une seule fois, environ 5 minutes)

L'image a reçu un ajout : le pont entre Gazebo et ROS 2. Sans lui, pas d'image caméra ni de distance sur ROS 2.

```bash
cd sfikAI
git pull
git switch feat/sim-env-ros-gz-bridge    # inutile une fois la branche fusionnée dans main
cd sim-env
./sim.sh build
```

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

Le détail (hypothèses, résultats des tests, comment refaire le modèle) est dans `README_gazebo.md`.
