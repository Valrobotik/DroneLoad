# Robot sol PULL-E et ESP32

Mission « Dépôt d'objet et Coopération » du règlement 2027 (§7.4.1, annexe 5) : le robot PULL-E, fourni par l'organisation, roule derrière un cache visuel (zone G). Le drone doit l'arrêter devant les ArUco 2 et 3 ; le robot donne alors le numéro de la zone de livraison. L'équipe pose un **ESP32** sur le robot : il parle au robot par son UART et au drone par MQTT (wifi, broker mosquitto de la Pi).

```
robot PULL-E  <-- UART 57600 8N1 -->  ESP32  <-- MQTT (wifi) -->  Pi (mosquitto, mqtt_server)
```

## Protocole UART du robot (annexe 5)

| Sens | Octet | Sens |
|---|---|---|
| ESP32 → robot | `D` (0x44) | aller à droite |
| | `G` (0x47) | aller à gauche |
| | `A` (0x41) | arrêt |
| robot → ESP32 | `N` (0x4E) | pas aligné |
| | `F` (0x46) | premier alignement validé (le règlement écrit 0x56, qui est `V` : coquille) |
| | `S` (0x53) | second alignement validé |
| | `1`…`4` | zone de livraison, une fois les deux alignements faits |

Le robot ne répond qu'à l'arrêt, un octet toutes les 100 ms (§7.4.1 ; l'annexe 5 dit « 3 fois après un STOP »). Il démarre à l'arrêt. LED : bleu clignotant = alignement réussi, rouge = échec, puis X fois bleu / X fois rouge = zone X.

## Câblage

Le robot fournit des fils Dupont femelles 5 V, GND, RX, TX, à côté de son ArUco ; le module se pose sur la zone devant l'ArUco du robot. Le 5 V suffit pour un ESP32 (pas pour une Pi). **L'ESP32 est en 3,3 V** : si l'UART du robot est en 5 V (l'annexe parle d'Arduino), il faut un convertisseur de niveau sur le RX de l'ESP32. À vérifier sur le robot.

## Simulation

Dans la simu (`sim/`), le robot et l'ESP32 sont simulés :

- `sim/scripts/robot_sim.py` (service `robot`) : le robot dans Gazebo, son UART sur le port TCP 5610 ;
- `robot/esp32/esp32.ino` (service `esp32`) : **le code de la vraie carte**, un sketch Arduino (`setup()`, `loop()`, `Serial2`, `WiFi`, `PubSubClient`), aujourd'hui un squelette. Il se connecte au wifi et au broker, envoie `robot/ping` chaque seconde et affiche ce que dit le robot. Le relais (commande MQTT → `D`/`G`/`A`, octet du robot → MQTT) est marqué `A FAIRE` : à écrire avec la modification de `mqtt_server`, quand les topics MQTT seront choisis ;
- `robot/simu/` : compile ce même fichier pour Linux (`lancer.sh`, g++) avec une imitation de la carte : `Serial2` relié au port TCP du robot simulé, wifi toujours connecté, PubSubClient réduit (MQTT 3.1.1, QoS 0) vers le broker de la simu. Si le sketch utilise une fonction Arduino de plus, l'ajouter dans `robot/simu/`.

Seul `robot/esp32/config.h` change entre la simu (`SIMU` défini par `lancer.sh`) et la carte : IP du broker (celle de la Pi sur le wifi), SSID et mot de passe wifi (ne pas committer le vrai), broches de `Serial2` (16 et 17 par défaut).

Sur la vraie carte : Arduino IDE (ou `arduino-cli`), paquet de cartes « esp32 » d'Espressif, carte « ESP32 Dev Module », bibliothèque **PubSubClient** (Nick O'Leary) ; ouvrir `robot/esp32/esp32.ino`, remplir `config.h`, téléverser. Console série à 115200 bauds.

```bash
cd sim && docker compose logs -f esp32 robot                               # ce que disent l'ESP32 et le robot
docker compose restart esp32                                               # après une modification du sketch (recompilé)
docker compose stop esp32 && docker compose exec companion python3 sim/scripts/robot_console.py   # piloter à la main
python3 tests/run.py robot                                                  # test du robot simulé
```

`UART_test` : premier brouillon C++ de l'équipe (pour Linux, pas pour l'ESP32), à reprendre dans `esp32/esp32.ino`.
