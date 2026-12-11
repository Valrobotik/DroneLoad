# Simulation

La simulation fait tourner le vrai autopilote (ArduPilot SITL), un monde Gazebo de la volière et les mêmes topics ROS 2 que sur le drone. Le code applicatif ne voit pas la différence : seules les sources des topics changent (bridge Gazebo en simu, nœuds drivers sur le drone).

| Élément | Version |
|---|---|
| OS des conteneurs | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Simulateur | Gazebo Harmonic (fourni par `ros-jazzy-ros-gz`) |
| Autopilote | ArduCopter SITL, tag `ARDUPILOT_TAG` dans `sim/.env` |
| Liaison ROS 2 ↔ autopilote | MAVROS |

## Prérequis

- **Docker** : Docker Desktop (Mac, Windows) ou Docker Engine + plugin compose (Linux). Prévoir **4 Go de RAM** pour Docker et environ **20 Go de disque**.
- Sur Mac Apple Silicon, les images sont construites en arm64 natif. Vérifier avec `docker image inspect droneload-sim --format '{{.Architecture}}'` → `arm64` (une image amd64 émulée est extrêmement lente).
- Facultatif : [QGroundControl](https://qgroundcontrol.com), [Foxglove](https://foxglove.dev), GStreamer (voir [README](../README.md#pc-de-pilotage)).

## Lancer

**Toutes les commandes `docker compose` se lancent depuis le dossier `sim/`** (celui de `compose.yml`). Le repo entier est monté dans les conteneurs (`/workspace`) : une modification de code est visible sans reconstruire.

```bash
cd sim
docker compose build                 # la première fois : 20-40 min (compilation d'ArduPilot)
docker compose up -d                 # Mac / Windows
docker compose -f compose.yml -f compose.linux.yml up -d                     # Linux
docker compose -f compose.yml -f compose.linux.yml -f compose.gpu.yml up -d  # Linux + GPU NVIDIA
docker compose logs -f sitl          # suivre un service
docker compose down                  # tout arrêter
```

Lancer le code du drone (les paquets ROS 2 de `drone/`, voir [architecture.md](architecture.md)) : le service `drone` le construit puis le lance avec `sim:=true`. Il est dans un profil à part, car il pilote l'autopilote : ne pas le lancer pendant le test `smoke` (le lanceur l'arrête le temps du test).
```bash
docker compose --profile drone up -d          # Linux : -f compose.yml -f compose.linux.yml --profile drone up -d
docker compose logs -f drone
docker compose restart drone                  # après une modification du code
docker compose --profile drone down           # tout arrêter, y compris le drone
```

Position UWB fusionnée dans l'EKF (surcouche `uwb.param`, vide par défaut comme sur le vrai drone sans UWB ; elle empêche l'armement sans UWB, donc le test `smoke` échoue avec elle ; le lanceur choisit la config de chaque test) :

```bash
PARAM_UWB=uwb docker compose --profile drone up -d
python3 ../tests/run.py avec_uwb             # uwb, position, carte_uwb, carte_mouvement, uwb_pilote
```
Pour changer `PARAM_UWB`, tout arrêter (`docker compose --profile '*' down`) puis relancer : un `up -d` sur une simu qui tourne ne recrée que le SITL, et MAVROS comme le code du drone restent sur les paramètres de l'ancien (`EK3_SRC1_POSXY` : ils croiraient la simu sans UWB).
Le dashboard se branche comme sur le vrai drone : `.venv/bin/python ground/launch.py --broker localhost`, avec le flux vidéo annoté.

Ouvrir un shell ROS 2 dans la simu (l'environnement ROS 2 est chargé par le shell ; pour une commande isolée, passer par `bash -lc '...'`). Dans les conteneurs, le dossier courant est la racine du repo :
```bash
docker compose exec companion bash
ros2 topic list
ros2 topic hz /camera/image_raw
```

## Tests

Les tests (unitaires et de bout en bout dans la simu) et leur lanceur sont décrits dans [tests.md](tests.md). En bref : `python3 tests/run.py --liste`, puis `python3 tests/run.py <test>` depuis la racine du repo ; le lanceur démarre la simu dans la bonne config et l'arrête ensuite.

## Services

| Service | Rôle |
|---|---|
| `gz-server` | Gazebo headless, monde `sim/worlds/voliere.sdf` |
| `sitl` | ArduCopter ; paramètres `config/ardupilot/*.parm`, rechargés à chaque démarrage |
| `mavros` | MAVLink ↔ ROS 2 (`/mavros/...`), avec le même `mavros.launch.py` que sur le drone |
| `bridge` | capteurs Gazebo → ROS 2 (`sim/bridge.yaml`) |
| `uwb` | UWB simulé (`sim/scripts/uwb_sim.py`) : vérité terrain Gazebo (`/sim/drone/pose`) dégradée comme un tag DWM1001 (10 Hz, bruit 0,10 m, pertes) → `/uwb/pose` ; panne : `ros2 param set /uwb_sim actif false` ; sauts (mesures décalées de 2 m) : `ros2 param set /uwb_sim taux_sauts 0.3` |
| `robot` | robot sol PULL-E simulé (`sim/scripts/robot_sim.py`, règlement 2027, annexe 5) : se déplace selon y dans Gazebo (`/sim/robot/cmd_vel`, plugin VelocityControl) et répond sur son UART, un port TCP local (5610) qui tient lieu de liaison série 57600 8N1 : reçoit `D` / `G` / `A`, renvoie à l'arrêt toutes les 100 ms `N`, `F` (premier ArUco d'alignement 2 ou 3 validé, ordre libre), `S` (second, 3 fois) puis le chiffre de la zone en boucle. Alignement : arrêt à moins de 3 cm (en y) d'un ArUco, jugé sur la vérité terrain `/sim/robot/pose`. Paramètres : `ros2 param set /robot_sim zone 3` (défaut 1), `vitesse` (0,10 m/s), `tolerance` (0,03 m). Droite = -y (hypothèse). Remise à zéro : `./scripts/reset_robot.sh`. Un seul client UART à la fois ; pour le piloter à la main : `docker compose stop esp32`, puis `docker compose exec companion python3 sim/scripts/robot_console.py` (touches d, g, a). Voir [robot/README.md](../robot/README.md) |
| `esp32` | ESP32 posé sur le robot : le sketch Arduino de la vraie carte (`robot/esp32/esp32.ino`, **squelette**) compilé pour Linux par `robot/simu/lancer.sh`, avec une imitation de `Serial2` (UART du robot simulé), du wifi et de PubSubClient (MQTT vers le broker local). Envoie `robot/ping` ; le relais des commandes et de l'état du robot sera écrit avec `mqtt_server` |
| `companion` | conteneur de développement (tests, `ros2 topic ...`) |
| `drone` | profil `drone` : code du drone (`drone.launch.py sim:=true`), relancé après `restart_script` |
| `mqtt` | broker MQTT, même rôle que le mosquitto de la Pi |
| `foxglove` | profil `foxglove` : `docker compose --profile foxglove up -d` |
| `gz-gui` | profil `gui` : `docker compose --profile gui up -d gz-gui` |

Tous les conteneurs partagent le même réseau et se parlent sur `127.0.0.1`. Les ports ne sont ouverts que sur la machine locale.

## Topics

| Topic | Type | Source en simu | Source sur le drone |
|---|---|---|---|
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | Gazebo (640×480, 15 Hz), vers le sol | caméra Module 3 vers le sol (`libcamerasrc` ; à valider : la libcamera d'Ubuntu 24.04 ne gère pas le Pi 5, essai de `camera_ros` en cours) |
| `/stereo/color/image_raw`, `/stereo/depth/image_raw`, `/stereo/camera_info` | Image, CameraInfo | Gazebo `rgbd_camera` (type RealSense D435), vers l'avant | caméra de profondeur USB vers l'avant |
| `/mavros/...` | état, pose, commandes | SITL via MAVROS | Pixhawk via MAVROS (`/dev/ttyAMA0:921600`) |
| `/clock` | Clock | Gazebo | — |
| `/sim/robot/pose`, `/sim/robot/cmd_vel` | PoseStamped, Twist | vérité terrain et consigne du robot sol (service `robot`) ; jamais lus par le code du drone | — (le robot PULL-E est fourni par l'organisation) |

Le MTF-01 (flux optique + lidar) est branché sur la Pixhawk : en simu il est transmis directement à l'autopilote, pas à ROS (flux optique calculé par le SITL, lidar Gazebo envoyé au SITL par le plugin ArduPilot). L'altitude estimée se lit dans `/mavros/local_position/pose`, la distance lidar dans `/mavros/optical_flow/ground_distance` (ou `/mavros/rangefinder/rangefinder` après avoir demandé le message RANGEFINDER à ArduPilot, `/mavros/set_message_interval` id 173).

## Outils du PC de pilotage

Ils tournent toujours **sur le PC, hors Docker**, en simu comme en réel. Seule l'adresse change :

| Outil | Réel | Simu |
|---|---|---|
| Dashboard : `python ground/launch.py` | `--broker <IP du Pi>` | `--broker localhost` |
| Flux vidéo GStreamer (UDP 5000, lancé par `launch.py`) | envoyé par la Pi vers l'IP du PC | envoyé par le conteneur vers `host.docker.internal` (Mac/Windows) ou `127.0.0.1` (Linux) |
| Foxglove | `ws://<IP du Pi>:8765` | `ws://localhost:8765` |
| QGroundControl | télémétrie ELRS | TCP `localhost:5760` |

Le PC n'a pas besoin de ROS 2.

## Vue 3D

- **Mac / Windows** : `docker compose --profile gui up -d gz-gui` puis http://localhost:6901. Le rendu est logiciel (5-10 FPS), suffisant pour vérifier une scène. Fermer la GUI pendant les tests de vision : elle consomme du CPU.
- **Linux** : GUI native, fluide avec GPU. Installer Gazebo une fois avec le playbook (`./install/apply.sh sim`), puis `gz sim -g` pendant que la simu tourne (même `GZ_PARTITION` que dans `sim/.env`).

## Performances

Mesuré sur un Mac Apple Silicon (rendu logiciel) : temps réel ≈ 0,87 (0,65 à 0,8 avec la GUI ouverte), caméras ≈ 12 Hz au lieu des 15 Hz réglés. Les performances de vision se valident sur le vrai drone, pas en simu. Mesures : `ros2 topic hz /camera/image_raw` (dans `companion`), `gz topic -f -t /camera/image_raw` (dans `gz-server`).

## Limites de la Pi

Par défaut, le code du drone (service `drone`) utilise tout le PC : un code qui tient le temps réel en simu peut décrocher sur la Pi 5. Trois façons de lancer, de la plus rapide à la plus fidèle :

| Mode | Lancement | Fidélité |
|---|---|---|
| Sans limites | `docker compose up -d` | aucune, pour développer |
| Limites Pi simulées | `docker compose -f compose.yml -f compose.pi.yml --profile drone up -d` (Linux : `compose.linux.yml` avant `compose.pi.yml`) | approchée : CPU et RAM |
| Code sur la vraie Pi | simu sur un PC Linux, code sur la Pi (voir plus bas) | complète |

**Ce que `compose.pi.yml` reproduit** : la RAM (`PI_MEM`, sans swap) et un budget CPU total (`PI_CPUS`, dans `sim/.env`). Seuls `drone` (le code du drone) et `companion` (où tourne le benchmark) sont limités, chacun séparément : Gazebo, le SITL et le bridge représentent le monde extérieur. MAVROS, qui tournera aussi sur la Pi, n'est pas compté (charge faible).

**Ce qu'il ne reproduit pas** : la vitesse d'un cœur (un cœur de PC ou de Mac va plus vite qu'un Cortex-A76 ; une boucle sur un seul thread reste donc plus rapide qu'en vrai), l'AI HAT Hailo (pas d'émulateur), la baisse de fréquence quand la Pi chauffe, la carte SD, l'UART et l'USB. Sur Mac Apple Silicon, le conteneur est en arm64 comme la Pi ; sur PC x86, émuler l'arm64 fausserait les temps.

**Régler `PI_CPUS`** avec `sim/scripts/bench_cpu.py` (détection ArUco sur des images 640×480, 1 puis 4 cœurs) :
1. Sur la Pi : `python3 sim/scripts/bench_cpu.py`, noter les images/s sur 4 cœurs.
2. Simu lancée avec `compose.pi.yml` : `docker compose exec companion bash -lc 'python3 sim/scripts/bench_cpu.py --ref <images/s de la Pi>'`. Le script donne un `PI_CPUS` conseillé.
3. Reporter la valeur dans `sim/.env` (une seule fois pour l'équipe si tout le monde a le même type de machine, sinon par variable d'environnement), puis `docker compose -f compose.yml -f compose.pi.yml up -d companion`. `PI_CPUS` ne peut pas dépasser le nombre de CPU donnés à Docker.

`docker stats` affiche la consommation de chaque conteneur par rapport à sa limite.

**Code sur la vraie Pi (Pi dans la boucle)** : pas encore testé. Principe : la simu tourne sur un PC Linux (réseau de l'hôte, `compose.linux.yml`) sans lancer `companion`, `drone` ni `mavros`. Sur la Pi, sur le même réseau local et avec le même `ROS_DOMAIN_ID`, le code du drone tourne avec MAVROS connecté au SITL du PC : `ros2 launch droneload_bringup drone.launch.py fcu_url:=udp://:14550@`, avec le `--serial1` du SITL pointé vers l'IP de la Pi. Les images Gazebo arrivent par DDS sur le réseau, ce qui ajoute de la latence par rapport à la caméra réelle.

## Modifier la simu

- **Monde** : `sim/worlds/voliere.sdf`, terrain du règlement 2027 (zones A, B, C, fenêtre, passage sûr, obstacles, robot et ArUco 0 à 9), **généré** par `python3 sim/tools/generate_voliere.py` : changer les cotes en tête du script (hauteur de la fenêtre, positions relevées sur la figure du règlement) et régénérer, sans éditer le `.sdf` à la main. Les ArUco (DICT_4X4_50, carré noir de 20 cm dans des boîtes de 24 cm, la texture ayant une marge blanche) sont des textures de `sim/models/aruco_markers/`, régénérables avec `python sim/tools/generate_aruco.py`.
- **Drone** : `sim/models/droneload_drone/model.sdf`, dérivé de `iris_with_ardupilot` (ardupilot_gazebo) avec en plus les caméras et le lidar du MTF-01. Géométrie, masse et poussée restent celles de l'iris (1,6 kg, hélices de 10"), proches du vrai drone (Tarot FY450, moteurs 2216 920 KV, hélices 1045, ~1,5 kg estimé) : à recaler seulement si la pesée s'en écarte nettement. Le lidar est placé comme sur le drone, 10 cm en arrière du centre.
- **Paramètres autopilote** : `config/ardupilot/pixhawk.param`, le fichier unique de la vraie Pixhawk (export Mission Planner, voir `docs/architecture.md`), puis la surcouche `interieur.param` (config volière sans GPS, `PARAM_SURCOUCHE` de `sim/.env` ; `PARAM_SURCOUCHE= docker compose up -d` pour la config extérieure avec le GPS simulé), puis, avec `PARAM_UWB=uwb`, la surcouche `uwb.param` (position UWB), puis `sitl.parm` qui ne remplace que le matériel simulé (moteurs, capteurs, calibrations). Les paramètres changés depuis QGC sont perdus au redémarrage du SITL : reportez-les dans `pixhawk.param`.
- **Version d'ArduPilot** : `ARDUPILOT_TAG` dans `sim/.env`, puis `docker compose build sitl`. Elle doit correspondre au firmware de la Pixhawk.
- **Dépendances** : tout s'installe via `install/` (Ansible), utilisé par les Dockerfiles de `sim/docker/` et par la Pi. Ajouter le paquet (apt ou pip, version figée) dans `install/packages.yml`, puis `docker compose build` (voir `install/README.md`).

## Plusieurs personnes sur la même machine

Chacun choisit un `ROS_DOMAIN_ID` et un `GZ_PARTITION` différents, et un nom de projet différent :
```bash
ROS_DOMAIN_ID=7 GZ_PARTITION=alice docker compose -p sim-alice up -d
```
Sur Mac, les ports publiés sont les mêmes : une seule simu à la fois par machine, sauf à changer les ports dans un override.

## Dépannage

- **Remettre le drone au départ** : le monde n'est pas réinitialisé entre deux vols. Drone posé et désarmé, `./scripts/reset_drone.sh` (depuis `sim/`) le replace sur l'ArUco 0 (pose de l'`<include>` du drone, lue dans `worlds/voliere.sdf`) et redémarre le SITL (prêt à armer ~30 s plus tard). `./scripts/reset_drone.sh 90` le pose tourné de 90° (vers le nord) au lieu du cap du monde. Pour tout remettre à zéro : `docker compose down && docker compose up -d`. Ne jamais redémarrer `gz-server` seul : les autres services partagent son réseau (`network_mode: service:gz-server`) et perdent alors tous les topics.

- **`docker compose build` échoue sur le SITL** : vérifier que `ARDUPILOT_TAG` existe (`git ls-remote --tags https://github.com/ArduPilot/ardupilot.git | grep Copter-`).
- **Le test de fumée reste bloqué à l'armement** : `docker compose logs sitl` et, dans QGC, les messages de pré-armement.
- **Pas d'image caméra** : `docker compose logs gz-server bridge` ; `docker compose exec gz-server bash -lc 'gz topic -l'` doit lister `/camera/image_raw`.
- **Simu lente (RTF < 1)** : `docker compose exec gz-server bash -lc 'gz topic -e -t /stats -n 1'` ; fermer la GUI, augmenter le CPU alloué à Docker.
