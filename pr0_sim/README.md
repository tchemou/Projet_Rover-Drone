# pr0_sim — Simulation Gazebo du rover PR0 (Prototype 0, Rév. C)

Simulation **rover seul** (le drone est abandonné : le rover repère, confirme et traite) du PR0, construite
directement depuis la CAO SolidWorks et les cotes gelées des documents
*PR0 Étape 0 — Contraintes et dimensionnement* et *PR0 Étape 1 — Préparation SolidWorks* (ROS 2 Jazzy, Gazebo Harmonic).

## Ce qui est repris de la CAO, sans retouche

| Élément | Source | Dans la simulation |
|---|---|---|
| Géométrie et couleurs | `STEP/PR0_T3_230.STEP`, `PR0_T1_170.STEP` | 47 pièces triangulées à leur place (OBJ à normales lissées), couleurs SolidWorks, matériaux physiques : alu anodisé, tiges chromées, buse laiton, PETG satiné, pneus caoutchouc, cuve translucide (`outils/step_vers_maillages.py`) |
| Arbre cinématique | `URDF/pr0.urdf` (SW2URDF) | mêmes 8 articulations : 2 roues AR motrices, 2 pivots de direction ±60°, 2 roues AV folles, portique X ±90 mm, chariot Y ±170 mm |
| Masses, CdG, inerties | `pr0.urdf`, `bilan_cao_pr0.json` | châssis 6,532 kg (CdG Z = 237,6 mm en T3, 210,5 mm en T1), roues 180 g, portique 969 g, chariot 214 g |
| Train roulant | Étape 0, point 4 | E = 350 mm, V = 450 mm, 4 roues Ø120×30, JGY-370 40 tr/min (0,25 m/s, couple limité à 1,5 N·m), DS3218 (2 N·m) |
| Direction | Étape 0, point 4 | Ackermann (différentiel électronique AR) + mode pivot −57,3° / +57,3° autour de l'essieu moteur, sans ripage |
| Empilement Z | Étape 0, point 2 | 2 crans : T3 (plantes 230 mm, buse 300 mm) et T1 (170 mm, buse 240 mm), jet de 70 mm |
| Caméra | Étape 1 | RPi Camera 3 Wide SC0874 sous P01_AV (X = 201 mm, Z = 346 / 286 mm), 102° × 67°, inclinée de 25° vers l'arrière |
| Hydraulique | Étape 0, points 5 et 7 | cuve 0,55 L, pompe 12 V ON/OFF sans électrovanne, 3 mL par rosette (latence 150 ms) |
| Parcelle | Étape 0, points 0 et 1 | similitude 1:3 : inter-rang 150 mm, pas 66,7 mm, robot à cheval sur 3 rangs, roues dans 1 allée sur 3 |

Les collisions sont simplifiées (cylindres pour les pneus, boîtes pour le châssis) ; les maillages servent à l'affichage.

## Lancer

Depuis Windows : double-clic sur `Lancer_Simulation_PR0.bat` (dossier du projet), ou `Lancer_Simulation_PR0.bat T1` pour le cran bas.
Le **centre de commande** s'ouvre seul dans le navigateur, sur **http://127.0.0.1:8765** (accessible uniquement depuis ce PC).
Au tout premier lancement, la page demande de créer le compte administrateur ; les comptes suivants se créent dans *Administration*.

Depuis Ubuntu (WSL) :

```bash
cd ~/turtlebot3_ws && colcon build --symlink-install --packages-select pr0_sim
bash src/pr0_sim/outils/lancer_pr0.sh            # cran T3 : rover à la station, en attente de « Lancer »
bash src/pr0_sim/outils/lancer_pr0.sh T1         # cran bas
ros2 launch pr0_sim pr0.launch.py mission:=true  # le parcours démarre seul, sans attendre l'opérateur
ros2 launch pr0_sim pr0.launch.py suivi:=true    # vue 3D accrochée au rover
ros2 launch pr0_sim pr0.launch.py port:=8770     # centre de commande sur un autre port
ros2 launch pr0_sim pr0.launch.py meteo:=humide  # climat simulé : sec, chaud (défaut) ou humide
```

`lancer_pr0.sh` nettoie la simulation à la sortie (Ctrl+C, fermeture du terminal ou fin de `ros2 launch`) : aucun serveur
Gazebo ne reste en arrière-plan à consommer le processeur.

## Interfaces

**Gazebo** : thème sombre vert, scène de cour de ferme (hangar, haies, arbres), station de recharge au départ, panneau de la piste,
caméra SC0874 annotée incrustée en haut à droite, temps simulé et facteur temps réel en bas à droite.
Rendu : ciel bleu nuageux (cubemap générée par `outils/ciel.py`), soleil à 45° avec ombres, lumière d'appoint froide
et contre-jour, ambiante faible pour garder le modelé, végétation étalonnée (vert naturel, moins saturé), objectif 60°.
Gazebo Harmonic n'acceptant pas de ciel personnalisé, `pr0.launch.py` lui fournit dans `~/.cache/pr0_sim/rendu` un miroir
de ses ressources (liens symboliques, rien n'est modifié dans `/opt`) où seul `skybox.dds` est remplacé.

**Centre de commande web** (nœud `console`, http://127.0.0.1:8765) :

- **Jumeau numérique 3D** (Three.js) : le rover est reconstruit à partir des maillages SolidWorks du modèle Gazebo, avec son
  arbre cinématique ; roues, direction et portique CoreXY bougent en direct (`/pr0/joint_states`). Le reste de la scène
  est **converti tel quel depuis le monde Gazebo** (`/api/champ`, `/api/decor`) : les 333 rosettes avec leurs maillages,
  poses, lacets et échelles exacts, le sol, la planche, la station, le panneau, le hangar, les haies et les arbres avec leurs
  textures. Les rosettes reçoivent toutes la texture saine : l'état réel n'est jamais envoyé avant la fin de mission. Marqueurs de diagnostic flottants, anneaux et traces bleues des traitements, cône d'eau animé pendant la pulvérisation,
  champ de la caméra SC0874, fenêtre de travail du portique et sa cible, trajectoire et route prévue (calques activables).
  Caméras : orbite, suivi, **vue de la caméra SC0874** (même champ horizontal que la caméra réelle, donc même cadrage que
  l'image Gazebo), dessus, cinéma. Clic sur une rosette = inspecteur.
- **Carte sanitaire 2D** zoomable (molette, glisser) et **carte de pression** (densité de foyers, σ = 0,15 m, simple
  visualisation). L'indicateur *Pression de maladie* compte les **voisins sains d'un foyer** : plants analysés sains dont un
  des 8 voisins de grille (même rang à ± 6,7 cm, rangs adjacents à 15 cm, diagonales à 16,4 cm ; seuil 17 cm) est malade
  ou en début d'infection. Ce sont les premiers candidats à la contamination, à surveiller au passage suivant.
- **Commande** : lancer, pause / reprise, retour à la station (sortie par l'avant puis trajet hors des plants), remplissage
  de la cuve à quai, **pilotage manuel** (manette ou Z Q S D, homme mort : relâcher = arrêt ; rotation seule = pivot),
  **traitement manuel** d'une rosette choisie dans l'inspecteur (robot en pause, plant à portée du portique).
- **Arrêt d'urgence** (bouton rouge ou touche Espace) : moteurs et pompe coupés, jet en cours interrompu (volume partiel
  décompté), mission figée ; réarmement par un opérateur puis *Reprendre*.
- **Perte de liaison** : la console d'un opérateur envoie un signe de vie 5 fois par seconde (minuterie dans un Worker,
  non ralentie quand l'onglet passe en arrière-plan). Sans signe de vie pendant 0,5 s (onglet fermé, réseau coupé,
  console arrêtée), le nœud `mission` arrête le robot : vitesse nulle, mission en pause, téléopération coupée, commandes
  refusées tant que la liaison n'est pas rétablie ; la reprise est ensuite manuelle. Le chien de garde ne s'arme qu'une fois
  une console opérateur connectée (une mission `mission:=true` sans opérateur n'est pas bloquée).
  Le nœud `mission` mesure lui-même l'arrêt sur les vitesses des roues (encodeurs) et l'inscrit au journal. Mesuré le
  15/12/2026 (onglet fermé en plein suivi de rang, robot à 136 mm/s) : **arrêt complet 0,54 s après le dernier signe de
  vie** (0,50 à 0,54 s sur 15 coupures), pour une exigence de moins d'1 s. Dans Gazebo, les roues s'arrêtent presque
  instantanément ; sur le vrai robot, il faudra ajouter le temps de freinage des JGY-370 (quelques centièmes de seconde à
  0,16 m/s), ce qui laisse environ 0,4 s de marge.
- **LiDAR et obstacles** : pastille « LiDAR » dans la barre du haut (devient « Obstacle 35 cm » quand une zone est
  occupée), points mesurés en rouge sur la carte et dans le jumeau 3D, zone de sécurité avant dessinée devant le rover.
  Ligne « Obstacle de test » du panneau de commande : place une personne (1,75 m) ou une caisse (60 cm) dans Gazebo, 1 m
  devant le rover, puis la retire. Voir la section « Sécurité LiDAR ».
- **Milieu** (onglet du panneau Journal, et pastille de la barre du haut) : température et humidité de l'air, humidité et
  température du sol, 2 mesures par seconde ; courbes des 24 dernières heures ; **risque de cercosporiose** à 3 niveaux
  (règle EF-09 du cahier des charges) ; choix du scénario climatique ; export CSV de toutes les mesures.
- **Scénario GNSS** : RTK fixe / flottant (σ 15 mm) / perte. Sans RTK fixé, la mission s'arrête et ne traite rien,
  puis reprend seule au retour du fix.
- Inspecteur de rosette : meilleure vue caméra de la rosette (la plus proche du nadir), indice de jaunissement, taches,
  nombre de vues, évolution de l'indice, traitement reçu, portée du portique.
- Indicateurs, frise des 3 passes avec la position des jets, télémétrie (vitesse en moyenne glissante sur 2 s, le robot
  s'arrêtant tous les 3 plants ; écart à l'axe du rang avec la bande
  ±10 mm, cuve) à réticule synchronisé, journal filtrable, table des foyers, portique CoreXY et train roulant dessinés.
- **Bilan de fin de mission** (ouvert automatiquement) : rappel, précision, matrice de confusion contre la vérité terrain,
  distribution de l'erreur de jet, export JSON / CSV / impression, et révélation de la vérité terrain dans le jumeau 3D
  (disponible uniquement une fois la mission terminée). Page *Rapports* : historique de toutes les missions.

Sécurité de la console :

- écoute sur 127.0.0.1 uniquement ; comptes dans `~/.pr0_console` (droits 700 / 600), mots de passe hachés (scrypt) ;
- rôles : **administrateur** (comptes + commande), **opérateur** (commande du robot), **observateur** (lecture seule ;
  l'arrêt d'urgence reste accessible à tous, le réarmement non) ;
- session par cookie HttpOnly / SameSite=Strict (8 h d'inactivité), blocage après 5 échecs de connexion par minute,
  vérification d'origine sur toutes les commandes (requêtes et WebSocket) ;
- journal d'audit (`~/.pr0_console/audit.log`, consultable dans *Administration*) : connexions, commandes, arrêts d'urgence.
  Mot de passe oublié : supprimer `~/.pr0_console/comptes.json`, la page proposera de recréer l'administrateur.

Couleurs vérifiées pour les daltoniens (rouge / ambre / bleu, séparation ΔE ≥ 10) et toujours doublées d'une forme :
l'état d'un plant ne repose jamais sur la seule couleur.

Pilotage manuel par ROS (robot à la station, mission non lancée) :

```bash
ros2 topic pub -r 10 /pr0/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.1}}"   # Ackermann
ros2 topic pub -r 10 /pr0/cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"                    # pivot sur place
ros2 topic pub --once /pr0/outil/commande std_msgs/msg/String "{data: '{\"seq\": 1, \"action\": \"viser\", \"x\": 0.05, \"y\": -0.1}'}"
ros2 topic pub --once /pr0/outil/commande std_msgs/msg/String "{data: '{\"seq\": 2, \"action\": \"pulveriser\", \"ml\": 3}'}"
```

## Mission

1. Le robot attend à sa station (tournière ouest). Il ne part que lorsqu'un opérateur clique « Lancer » dans le centre de commande ;
   il entre alors dans la parcelle, à cheval sur les rangs 0-1-2.
2. Suivi de rang en Ackermann (braquage limité à ±10°, poursuite pure sur l'axe de la passe), arrêt strict tous les 3 plants (200 mm).
3. Pendant qu'il roule, la caméra observe chaque rosette des dizaines de fois (voir *Vision*).
4. À chaque arrêt, chaque rosette classée *malade* ou *début* et à portée du portique (±90 × ±170 mm) reçoit 3 mL au centre de la rosette :
   le chariot CoreXY vise le point (repère robot calculé depuis la pose GNSS, ce qui compense l'erreur d'arrêt), puis la pompe tourne.
   Un cône d'eau s'affiche sous la buse, puis une trace bleue reste sur la rosette.
5. En bout de passe : sortie de la parcelle, demi-tour en mode pivot (hors plantes), décalage de 450 mm, passe suivante en sens inverse.
6. Le nœud `bilan` compare tout à la vérité terrain et écrit `~/pr0_rapports/bilan_<date>.json` et `.txt` (dossier modifiable par la variable `PR0_RAPPORTS`).

## Nœuds

| Nœud | Rôle |
|---|---|
| `localisation` | GNSS RTK simulé : pose Gazebo + biais lent et bruit (σ = 4 mm, cap 0,3°) → `/pr0/pose` |
| `pilote` | `/pr0/cmd_vel` → consignes des 2 servos et des 2 moteurs ; Ackermann ou pivot, attente de la direction au changement de mode ; refuse tout mouvement dont la zone LiDAR est occupée |
| `obstacles` | LiDAR RPLIDAR A1 (`/pr0/lidar/scan`) → zones de sécurité avant, arrière et pivot sur `/pr0/obstacles` (10 Hz) ; place les obstacles de test |
| `vision` | caméra SC0874 → `/pr0/carte` (état estimé de chaque rosette) et `/pr0/vision/annotee` (incrustée dans Gazebo) |
| `outil` | portique CoreXY (angles des 2 NEMA 17 : θA = (x+y)/r, θB = (x−y)/r) et pompe ; cuve suivie |
| `mission` | parcours, arrêts, ciblage, demi-tours ; commandes (pause, reprise, retour station, traitement manuel, remplissage), arrêt d'urgence et sécurité RTK |
| `console` | centre de commande web (127.0.0.1) : comptes et rôles, WebSocket temps réel, jumeau 3D (maillages servis depuis le modèle), caméra, vignettes, rapports |
| `milieu` | capteurs du milieu (air : SHT31 ou DHT22, sol : sonde capacitive + DS18B20) → `/pr0/milieu` 2 fois par seconde (horloge du PC), historique 24 h, risque de cercosporiose ; scénario climatique sur `/pr0/milieu/scenario` |
| `horloge` | (C++) republie l'horloge simulée à 100 Hz au lieu de 500 Hz : la physique reste au pas de 2 ms, mais les nœuds Python ne traitent plus 500 messages par seconde (≈ 2,5 cœurs de processeur économisés, caméra 3,5 → 7,7 images/s) |
| `bilan` | seul nœud à lire la vérité terrain et la pose exacte : erreur de jet réelle, oublis, faux positifs |

## Sécurité LiDAR

**Capteur** : RPLIDAR A1 simulé (`gpu_lidar` Gazebo : 360°, 1°, 10 tours/s, 0,15 à 12 m, bruit 5 mm), posé à l'avant du
cadre haut. Son plan de balayage passe à 430 mm du sol au cran T3 (370 mm au cran T1) : au-dessus du robot (point le plus
haut à 394 mm) et des plants (230 mm au plus). Les rangs ne déclenchent donc jamais d'arrêt.

**Zones** (repère du robot) :
- **avant** : du pare-chocs jusqu'à 0,30 m + 0,6 s × vitesse (0,40 m à 0,16 m/s), sur la largeur du robot + 5 cm de chaque côté ;
- **arrière** : la même chose derrière, pour la marche arrière ;
- **pivot** : disque de 0,62 m autour du centre de l'essieu moteur, soit le balayage du robot en rotation sur place + 13 cm.

**Réaction**, à deux niveaux :
- le nœud `pilote` refuse tout mouvement dont la zone est occupée, qu'il vienne de la mission ou de la téléopération (le
  recul reste permis quand l'obstacle est devant) ;
- la mission passe en phase « Obstacle : arrêt », l'inscrit au journal avec la distance, puis repart seule 1 s après que la
  voie est libre (hystérésis de 10 cm).

Sans nouvelles du LiDAR depuis 0,5 s, plus rien ne bouge (sécurité positive). La borne de la station de recharge, connue
sur la carte, est exclue : sinon le robot ne pourrait pas s'y garer.

**Mesuré le 15/12/2026 (cran T3)** :
- personne placée sur le rang en pleine mission : **arrêt à 35 cm** ; reprise seule 4 s après le retrait ; la mission finit
  à 39/39, avec 0 faux positif, 0 oubli et aucun arrêt intempestif sur les plants ;
- départ de la station avec une personne devant : arrêt à 38 cm ;
- téléopération à 0,10 m/s vers une caisse : arrêt à 35 cm ; recul permis ; avance de nouveau possible après le retrait.

**Limite** : un LiDAR 2D ne voit que son plan de balayage. Un obstacle plus bas que 430 mm (pierre, animal couché, outil
au sol) n'est pas détecté. Il faudrait ajouter un capteur bas (ultrasons ou caméra de profondeur) pour le couvrir.

## Milieu et risque de cercosporiose

Capteurs de la liste du cahier des charges (§ 6.5) : air (température, humidité relative), sol (humidité volumique,
température). Le climat suit une journée type (cycle jour / nuit, maximum de température à 15 h) choisie dans la console :
*sec* (13 à 26 °C, 44 à 80 % HR), *chaud et sec* (20 à 32 °C, 40 à 80 %), *chaud et humide* (24 à 31 °C, 91 à 99 %).
L'heure locale part de 10 h et avance avec le temps simulé. S'y ajoutent une dérive lente du microclimat et le bruit des
capteurs (±0,2 °C, ±2 % HR ; sol ±3 %, DS18B20 au pas de 0,0625 °C). L'humidité du sol varie dans la parcelle (zone plus
humide vers x = 1,6 m) et se lit au point où se trouve le rover (l'enfoncement de la sonde n'est pas modélisé).

Risque (EF-09, conditions d'infection du Bulletin de santé du végétal), recalculé à chaque mesure sur les 24 dernières
heures : **élevé** si l'humidité reste ≥ 90 % pendant au moins 5 h consécutives avec une température de 27 à 32 °C sur cette
période ; **modéré** si une seule des deux conditions est remplie (≥ 90 % pendant 5 h, ou 27 à 32 °C pendant 5 h) ;
**faible** sinon. À la station, le rover enregistre le climat en continu : les heures qui précèdent le lancement sont
reconstituées à partir du scénario. Résultat : *sec* → faible, *chaud* → modéré, *humide* → élevé.

Fréquence : 2 mesures par seconde, cadencées par l'horloge du PC (et non par le temps simulé, plus lent), soit le double de
l'exigence « au moins 1 fois par seconde ». Point matériel : le DHT22 cité au cahier des charges ne fournit qu'une mesure
toutes les 2 s ; pour tenir 1 mesure par seconde, il faut le SHT31.

Enregistrement : le nœud `bilan` garde toutes les mesures de la mission et écrit `milieu_<date>.csv` à côté du rapport
(séparateur `;`, virgule décimale) ; le rapport JSON en contient le résumé (minimum, moyenne, maximum, risque en fin de
mission). La console exporte à tout moment toutes les mesures reçues (`/api/milieu.csv`).

## Vision

Le plan de semis (positions théoriques des rosettes, `config/plan_semis.yaml`) est connu du robot ; l'état sanitaire ne l'est pas.
Pour chaque image, la pose GNSS du même instant permet de projeter chaque rosette dans l'image. Deux mesures en HSV s'additionnent :
la part de jaune / brun-rouge dans un disque de 2 cm au cœur de la rosette, et la même part sur la cellule de la rosette
(chaque pixel est reprojeté au sommet du couvert et attribué à la rosette la plus proche, ce qui sépare les feuillages qui se chevauchent).

Décision : *malade* si le pic de la part de jaune cumulée (au moins 5 vues) atteint 0,44 : le jaune se voit surtout de loin, sur les feuilles externes vues de biais, et la moyenne baisse quand le plant passe sous la caméra ; mesuré sur T3 (et T1), sains et débuts culminent à 0,33 (0,31) au plus, malades à 0,55 (0,58) au moins. *Début* si la part de brun-rouge atteint 0,012 ; entre 0,006 et
0,012 (zone grise), seulement si la rosette vaut au moins 1,4 fois chacun de ses deux voisins de rang non malades, observés
au moins 3 fois. Raison : les taches d'un début d'infection, petites et en partie cachées sous les feuilles voisines,
débordent sur les cellules d'à côté. Un plant sain collé à un foyer fort peut ainsi monter à 0,010 (mesuré sur T1),
tandis qu'un vrai début peu visible peut tomber à 0,0080 ; la rosette source reste en revanche le maximum local du rang.
Un voisin malade est ignoré : son brun-rouge vient de la nécrose, et un début d'infection à côté d'un malade est le cas attendu.
Un plant traité garde sur la carte la classe de foyer qui a déclenché le jet : les vues prises ensuite (de biais, ou
masquées par le portique) diluent les mesures sans rien apporter de nouveau.

Similitude 1:3 : les feuilles sont 3 fois plus petites mais les lésions gardent leur taille réelle (1-4 mm) ; les taches
de la texture « début d'infection » sont donc agrandies ×2 (`outils/generer.py`, `taches_lesions`).

## Résultats

Mission complète, cran T3, avec l'horloge à 100 Hz et le critère de maximum local (14/12/2026) :

| Indicateur | Résultat |
|---|---|
| Plants atteints (vérité terrain) | 39 sur 333 : 22 malades, 17 en début d'infection |
| Traités | 39 : 22/22 malades, 17/17 début |
| Faux positifs / oublis | 0 / 0 (rappel 1,0, précision 1,0) |
| Vision sur les 333 plants | 39 vrais positifs, 294 vrais négatifs, aucune erreur |
| Erreur de jet réelle (pointe de buse → cœur de rosette) | 6,5 mm en moyenne, 13,7 mm au pire, pour une empreinte Ø ~117 mm |
| Jets tombés sur un autre plant | 0 |
| Eau | 117 mL sur 550 mL (cuve restante 433 mL) |
| Durée (temps simulé) | 4,1 min pour les 3 passes, demi-tours compris |
| Durée réelle | 7 min 46 s (facteur temps réel ~0,5 sur ce PC, caméra rendue par le GPU) |

Mission complète avec capteurs du milieu et coupure de liaison en plein suivi de rang (15/12/2026, T3) : 39/39 traités,
0 faux positif, 0 oubli, jet 6,6 mm en moyenne ; 926 mesures du milieu enregistrées dans `milieu_<date>.csv` ;
reprise manuelle après reconnexion de l'opérateur.

Avec la règle du pic de jaune (15/12/2026) : T3 39/39 (jet 6,4 mm en moyenne, mission filmée avec arrêt d'urgence et perte RTK),
T1 39/39 (jet 7,5 mm), 0 faux positif, 0 oubli. Mission précédente sur le cran T1 : 39/39 traités, 0 faux positif, 0 oubli, vision sans erreur sur les
333 plants, erreur de jet 6,2 mm en moyenne et 11,6 mm au pire, 117 mL, 4,1 min simulées, 6 min 48 s réelles.

## Régénérer après une modification de la CAO

```bash
python3 -m venv ~/.pr0_outils/venv && ~/.pr0_outils/venv/bin/pip install cadquery-ocp   # une seule fois
bash outils/regenerer_maillages.sh "/mnt/c/.../PR0/PR0/STEP"     # STEP -> maillages colorés par lien
python3 outils/generer.py                                         # modèles, URDF, parcelles, vérité terrain
```

`generer.py` contient les cotes (origines des liaisons, masses, caméra, crans) : les mettre à jour si `pr0.urdf` change.

## Limites

- Sol plat et rigide ; la résistance au roulement en sol meuble (Crr 0,08-0,15) et la pente de 5 % ne sont pas simulées.
- La caméra simulée n'a ni distorsion ni flou de bougé (on suppose la dédistorsion OpenCV faite).
- Les feuillages n'ont pas de collision : le contact souple feuilles / déflecteurs n'est pas simulé.
- Seuils de vision réglés sur cette piste (6 modèles de plants) : les performances réelles seront moins bonnes.
