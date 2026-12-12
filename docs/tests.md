# Tests

Tous les tests sont dans `tests/`, jamais dans le code du drone :

```
tests/
  run.py           lanceur (sur le PC, Python standard) : prépare la simu, lance les tests, fait le bilan
  unitaires/       tests sans ROS ni simulation (pytest)
  simu/            tests de bout en bout, dans un conteneur de la simulation Docker
    commun.py      code partagé des tests de simu
  resultats/       journaux du lanceur (ignoré par git)
```

La simulation elle-même (installation, services, dépannage) est décrite dans [simulation.md](simulation.md).

## Lancer les tests

Depuis la racine du repo, sur le PC (macOS, Linux ; Windows avec Git Bash) :

```bash
python3 tests/run.py --liste              # tests, suites et ce qu'il leur faut
python3 tests/run.py mission              # un test
python3 tests/run.py mission carte        # plusieurs
python3 tests/run.py avec_uwb             # une suite : base, avec_uwb, tout
```

Pour chaque test de simu, le lanceur :
1. démarre la simu si elle ne tourne pas, dans la config du test : avec ou sans l'UWB simulé (`PARAM_UWB`), avec ou sans le code du drone (service `drone`, arrêté pour `smoke`) ;
2. remet le drone au départ (`sim/scripts/reset_drone.sh`) puis attend 40 s que le SITL accepte d'armer ;
3. lance le test dans le bon conteneur et affiche les lignes `[OK]` / `[ÉCHEC]` (et `OBSERVATION`) ;
4. garde la sortie complète dans `tests/resultats/<date>/<test>.log`.

À la fin : bilan par test et code de sortie (0 si tout est OK). La simu est arrêtée si le lanceur l'a démarrée.

**Config UWB.** Pour changer de config, le lanceur redémarre toute la simu (un SITL recréé seul laisserait MAVROS et le code du drone sur les paramètres de l'ancien). Il le fait seulement pour une simu qu'il a démarrée : une simu lancée à la main dans l'autre config n'est jamais touchée, le test est sauté (compté en échec) avec la commande pour la relancer. Les tests sont regroupés (sans UWB, puis avec) pour ne redémarrer qu'une fois.

| Option | Effet |
|---|---|
| `--garder` | laisser tourner la simu démarrée par le lanceur |
| `--attente S` | secondes après la remise au départ (40 par défaut) |
| `-v` | afficher toute la sortie des tests |

Pour regarder un test dans la vue 3D : lancer d'abord la simu à la main avec `--profile gui` dans la config du test (voir [simulation.md](simulation.md)), puis le lanceur ; il ne touche pas à une simu qu'il n'a pas démarrée.

## Les tests

| Test | Vérifie | Simu | Durée |
|---|---|---|---|
| `unitaires` | changements de repère de la carte (`reperes.py`) : caméra sol vers la carte, fenêtre par ses ArUco (recto, verso, tournée) ; réglage de la hauteur (`hauteur.py`) : vitesse, bornes, perte, corrections ; outil `Trajet` (`trajet.py`) : point, décalage, vitesse, orientation ; outil `Obstacles` (`obstacles.py`) sur balayages synthétiques : freinage, arrêt, aveugle, détours, cul-de-sac ; outil `Centrer` (`centrer.py`) : caméra sol (convergence, décalage du crochet selon le cap, durée avant `CENTRE`, `PERDU`, mesures aberrantes, cible de la carte) et caméra avant (face à la cible sur sa normale, côté du drone, cap, décalage de la caméra, écart vertical) ; mission `Largage` (`largage.py`) : crochet ouvert une fois à la hauteur visée drone immobile, remontée, refus hors GUIDED, échecs (hauteur non atteinte, inconnue, pilote) | aucune | < 1 s |
| `smoke` | autopilote seul : MAVROS, caméras, lidar, GUIDED refusé par MAVLink (`FLTMODE_GCSBLOCK`), GUIDED à la radio simulée et armement, décollage à 1 m, 5 s de stationnaire, atterrissage. Ne teste pas le code de `drone/` | sans le code du drone | 1 min |
| `mission` | 2 cycles décollage / attente stable 5 s / atterrissage commandés par MQTT comme le dashboard, GUIDED à la radio simulée ; `takeoff` attend GUIDED sans armer ; `land` refusé quand le pilote a repris la main (FlowHold) ; pose 3D de l'ArUco 0 cohérente avec le lidar | code du drone | 1,5 min |
| `carte` | carte en stationnaire (mission `releve`) : rien enregistré pendant `DELAI_STABILISATION` après l'entrée dans le mode, ArUco 0 placé à moins de 8 cm (erreur moyenne de l'EKF pendant l'enregistrement retirée), EKF à moins de 30 cm de la vérité, `reset_carte` | sans UWB | 1 min |
| `carte_uwb` | idem, avec l'UWB | avec UWB | 1 min |
| `carte_mouvement` | carte en mouvement : passage au-dessus de l'ArUco 0 à la vitesse du relevé (0,5 m/s ; point à moins de 15 cm), panne d'UWB et recalage de 3 s (rien enregistré), changement de repère refusé, nœud `carte` redémarré puis `charger_carte` | avec UWB, conteneur `drone` | 2,5 min |
| `largage` | objet à sa place sous le crochet au départ (remis par `reset_drone.sh`), resté accroché crochet fermé et pendant le décollage, lâché par `set_hook` en stationnaire au-dessus de l'ArUco 0 : premier contact avec le sol sur la cible (règlement : seul le premier contact compte ; vérité Gazebo `/sim/objet/pose` à 200 Hz), hauteur tenue 3 s après le largage, atterrissage | code du drone | 1 min |
| `largage_mission` | mission `largage` (drone déjà au-dessus de l'ArUco 0) : montée à 1,6 m, `set_mode largage`, crochet ouvert par la mission à `hauteur_largage` (± 15 cm, vérité Gazebo), premier contact sur la cible, `largage:TERMINE` et retour à la hauteur de départ, atterrissage | code du drone | 1,5 min |
| `position` | perte de position en mission `deplacement` : pause en moins de 2 s, reprise après le recalage, abandon après 30 s, reprise en main par le pilote (radio simulée en FlowHold) sans reprise seule | avec UWB | 2 min |
| `uwb` | position UWB dans l'EKF : stationnaire, 30 % de sauts de 2 m rejetés, carrés de 1,6 m en zone B à 0,5 et 1 m/s, pannes de 5 et 30 s, jeu de sources 3 (secours) | avec UWB | 4 min |
| `uwb_cap` | même EKF que `uwb`, drone posé tourné de 90° au départ (`reset_drone.sh 90`) : l'UWB ne donne pas de cap, la position de l'EKF ne doit pas tourner avec le drone (décollage, stationnaire 20 s, décalage EKF / vérité, atterrissage) | avec UWB | 1,5 min |
| `hauteur` | hauteur de vol et capteur : `set_source`, 1,5 m et 0,7 m sur place et en se déplaçant, RC9 en haut, lidar coupé (la Pixhawk atterrit) | sans UWB | 3 min |
| `hauteur_uwb` | idem, plus pilote hors GUIDED ; lidar coupé : passage au baromètre | avec UWB | 3 min |
| `hauteur_outil` | outil `Hauteur` seul, comme l'appellera la mission de la fenêtre : correction de 20 cm bruitée, passage au baromètre, baromètre en panne | sans UWB, sans le code du drone | 1,5 min |
| `hauteur_outil_uwb` | idem, avec l'UWB (le test lance `position_ext`) | avec UWB, code du drone construit mais arrêté | 1,5 min |
| `trajet` | outil `Trajet` seul, comme l'appelleront les missions : `aller_a` avec orientation (rotation d'abord, cap +90°), `decaler` de 1 m dans l'axe du drone, `vitesse` 0,3 m/s pendant 3 s puis arrêt (vrais déplacements Gazebo) | sans UWB, sans le code du drone | 2 min |
| `trajet_uwb` | idem, avec l'UWB (le test lance `position_ext`) | avec UWB, code du drone construit mais arrêté | 2 min |
| `centrer` | outil `Centrer`, caméra sol, par le mode `centrer_aruco` : décalage de 0,3 m à 1,5 m de haut, centrage sur l'ArUco 0 (`centrer_aruco:CENTRE`, centre du drone à moins de 10 cm de l'ArUco en moyenne sur 2 s, d'après Gazebo), ArUco absent (`SANS_CIBLE`, stationnaire : moins de 0,1 m/s) ; la caméra avant n'est testée qu'en unitaire | sans UWB, avec le code du drone | 2 min |
| `centrer_uwb` | idem, avec l'UWB (repère de l'EKF = celui de Gazebo) | avec UWB, avec le code du drone | 2 min |
| `uwb_pilote` | pilote du vrai tag UWB (`uwb.py`) contre un faux tag : décodage TLV, ancres, tag muet, port déjà ouvert | code du drone construit | 0,5 min |

Suites : `base` (unitaires, smoke, mission, carte, hauteur, hauteur_outil, trajet, centrer, largage, largage_mission), `avec_uwb` (uwb, uwb_cap, position, carte_uwb, carte_mouvement, hauteur_uwb, hauteur_outil_uwb, trajet_uwb, centrer_uwb, uwb_pilote), `tout` (les deux, ~29 min).

Le détail de chaque test (étapes, seuils) est en tête de son fichier dans `tests/simu/`.

**Quel test après une modification ?** Tout changement de `drone/` : au moins `mission` (le code du drone doit avoir tourné, `smoke` ne suffit pas). Missions, position, UWB : `position`, `uwb`. Hauteur, capteur de hauteur : `hauteur`, `hauteur_uwb`, `unitaires`. Déplacements, obstacles : `trajet`, `position`, `unitaires`. Centrage : `centrer`, `centrer_uwb`, `unitaires`. Carte : `carte`, `carte_mouvement`, `unitaires`. Paramètres ArduPilot ou monde Gazebo : `smoke`, puis `mission`. Crochet, modèle du drone ou objet : `largage`. Mission largage : `largage_mission`, `unitaires`.

**Ce que les tests ne couvrent pas** : le vrai drone et la vraie Pi (caméra, servo, MAVROS en série, vrai tag UWB) ; le flux optique simulé n'a qu'un bruit blanc générique (`SIM_FLOW_RND` 0,10 rad/s d'amplitude, soit un écart-type de 0,058, deux fois le défaut du SITL, pas mesuré sur le MTF-01P ; suite vérifiée aussi à 0,15) et des erreurs d'échelle de +5 % en latéral et −3 % en marche avant (`FLOW_FXSCALER` 50, `FLOW_FYSCALER` −30) ; ni biais, ni pertes de suivi sur un sol uni : la dérive réelle sera sans doute plus forte.

## Lancer un test à la main

Pour la mise au point d'un test. Simu dans la bonne config (voir [simulation.md](simulation.md)), drone au départ :

```bash
cd sim
./scripts/reset_drone.sh
docker compose exec companion bash -lc 'python3 tests/simu/mission.py'
```

`exec` ne passe pas par l'entrypoint du conteneur : `bash -lc '...'` charge l'environnement ROS 2. `carte_mouvement` se lance dans le conteneur `drone` (il redémarre le nœud `carte`) ; `uwb_pilote` a besoin de `. drone/install/setup.bash &&` avant. Lancés à la main, `uwb` et `position` s'adaptent à la config de la simu (avec ou sans UWB) ; par le lanceur, ils échouent si elle n'est pas celle attendue.

## Écrire un test

1. Un fichier dans `tests/simu/`, sans suffixe `_test` (pytest ne doit ramasser que `tests/unitaires/`), avec en tête ce qu'il vérifie et comment le lancer.
2. Utiliser `tests/simu/commun.py` :
   - `Etapes('TEST DE ...')` : `etape(nom, ok)` affiche `[OK]` / `[ÉCHEC]`, `etape.fin()` affiche le verdict et renvoie le code de sortie ;
   - `ClientMqtt(nom)` : le drone vu du dashboard (`telemetry`, `logs`, `position`, `carte`, `set_mode`, `set_point`, `commande`, `attendre`, `point`, `heure_log`) ;
   - `Radio()` : radio du pilote simulée (voies RC envoyées à l'entrée RC du SITL, UDP 5501) : `guided()` met l'interrupteur de modes sur GUIDED (seule façon d'y passer, `FLTMODE_GCSBLOCK`), `envoyer('flowhold', gaz=1500)` simule une reprise en main ; à appeler avant tout décollage, après chaque remise au départ (le SITL redémarré oublie les voies) ;
   - `Pixhawk(node)` : paramètres et flux lidar de l'autopilote pendant un test ; `Radio.set_rc9()` : jeu de sources choisi par le pilote ;
   - `depart_sdf()` (départ du drone lu dans le monde Gazebo), `position_sdf('aruco_0')` (position d'un visuel du monde) : lire les cotes dans `sim/worlds/voliere.sdf` plutôt que les recopier dans le test ;
   - `param_drone(noeud, nom)` (réglage lu dans `drone.yaml`, plutôt que d'en garder une copie dans le test), `xy(pose)`, `entier(reponse)` (paramètre entier lu par `GetParameters`), `ros2(...)`, `set_uwb()`, `set_vitesse()` (en ligne de commande ; un test qui a déjà son nœud ROS passe plutôt par ses services, plus rapides), `verifier_uwb()` ;
   - toujours `atterrir_si_arme()` dans un `finally` : un test interrompu ne laisse jamais le drone en vol.
3. Piloter le drone comme le dashboard (MQTT : `set_mode`, `set_point`…) plutôt qu'en envoyant des consignes à MAVROS : on teste le vrai code du drone.
4. Une ligne dans la table `TESTS` de `tests/run.py` : commande, conteneur, config UWB (`True`, `False`, `None` : indifférente), code du drone requis ou non, remise au départ (et cap de départ, `cap=90` pour `uwb_cap`) ; et l'ajouter à une suite.
5. Un résultat qui dépend du hasard de la simu et qui n'est pas une erreur (ex. ArUco pas vu à 1 m/s) : l'afficher en `OBSERVATION`, sans `[ÉCHEC]`.

Un test unitaire (sans ROS) va dans `tests/unitaires/test_*.py`, exécutable aussi directement (`python3 <fichier>`).

## CI

`.github/workflows/tests.yml` lance `python3 tests/run.py unitaires` sur chaque PR vers `main` (sans ROS ni simulation). Les tests de simu se lancent en local : une simu dans la CI reste à faire.
