# PR0 · Rover agricole de traitement localisé

Projet technique Robotique 2026-2027 : un rover autonome qui repère, confirme et traite, plant par plant, la cercosporiose
de la betterave sucrière. Ce dépôt contient la **simulation complète** du Prototype 0 (Rév. C, échelle 1:3), construite
depuis sa CAO SolidWorks (ROS 2 Jazzy, Gazebo Harmonic).

## Vidéo de la mission

[![Extrait du film : départ, traitement, arrêt devant un obstacle](docs/PR0_apercu.gif)](docs/PR0_Film_simulation.mp4)

**[Film complet (2 min 22 s, 720p, avec le son)](docs/PR0_Film_simulation.mp4)** : si la lecture ne démarre pas dans la page,
utiliser le bouton de téléchargement.

## En images

![Rover PR0 à la station, dans Gazebo](docs/images_pr0/01_Gazebo_rendu.png)

| Mission en cours, vue caméra | Arrêt LiDAR devant un obstacle | Bilan de fin de mission |
|---|---|---|
| ![Centre de commande en suivi de rang](docs/images_pr0/04_Console_camera_SC0874.png) | ![Arrêt devant un obstacle](docs/images_pr0/13_Arret_LiDAR_obstacle.png) | ![Bilan de fin de mission](docs/images_pr0/07_Bilan_fin_de_mission.png) |

## Contenu

| Dossier | Rôle |
|---|---|
| [`pr0_sim/`](pr0_sim/README.md) | Paquet ROS 2 : modèle du rover, parcelle, mission, vision, sécurité LiDAR, capteurs du milieu, centre de commande web. Son README détaille tout. |
| `docs/` | Film, captures, lanceur Windows, note de clarification initiale du projet |

## Installation (Ubuntu 24.04, WSL2 ou natif)

Prérequis : [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

```bash
sudo apt install ros-jazzy-ros-gz python3-opencv python3-numpy python3-tornado python3-colcon-common-extensions
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
git clone https://github.com/tchemou/Projet_Rover-Drone.git .
cd ~/turtlebot3_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select pr0_sim
```

Cette installation n'a pas encore été testée sur une machine vierge. Le lanceur attend l'espace de travail `~/turtlebot3_ws`.

## Lancer la simulation

```bash
bash ~/turtlebot3_ws/src/pr0_sim/outils/lancer_pr0.sh       # cran haut T3 (plantes de 230 mm)
bash ~/turtlebot3_ws/src/pr0_sim/outils/lancer_pr0.sh T1    # cran bas (170 mm)
```

Depuis Windows : `docs/Lancer_Simulation_PR0.bat` (WSL2, distribution nommée `Ubuntu`).

Le centre de commande s'ouvre sur http://127.0.0.1:8765 ; le premier lancement demande de créer le compte administrateur.
Le rover attend à sa station : cliquer sur **Lancer**. Le bilan est enregistré dans `~/pr0_rapports/`.

## Résultats en simulation

Mission du film, comparée à la vérité terrain du monde Gazebo :

| Indicateur | Résultat |
|---|---|
| Foyers traités | 39 / 39 |
| Faux positifs / oublis | 0 / 0 |
| Erreur moyenne du jet | 8,0 mm |
| Eau utilisée | 117 mL sur 550 mL |
| Durée simulée | 4,2 min pour 3 passes |
| Arrêt devant un obstacle | à 38 cm, reprise automatique |

## Limites

- Résultats de simulation uniquement : sol plat, images propres, 6 modèles de plants. Les performances réelles seront moins bonnes.
- La vision repose sur des seuils de couleur, pas sur un modèle d'IA entraîné.
- Détail dans la section « Limites » du [README de `pr0_sim`](pr0_sim/README.md).
