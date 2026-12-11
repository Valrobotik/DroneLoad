#!/bin/bash
# Remet le drone à sa position de départ sans relancer la simu :
# replace le modèle dans Gazebo avec l'objet du largage raccroché sous lui, puis redémarre le SITL (EKF et
# paramètres repartent de zéro).
# Drone posé et désarmé : ./sim/scripts/reset_drone.sh (depuis la racine) ou ./scripts/reset_drone.sh (depuis sim/)
# Argument facultatif : cap de départ en degrés (sens trigonométrique, 0 = vers l'est), à la place du cap du monde,
# ex. ./sim/scripts/reset_drone.sh 90 (drone tourné vers le nord, pour tests/simu/uwb.py).
set -e
cd "$(dirname "$0")/.."   # dossier du compose.yml
# Poses de départ lues dans le monde (<include> du drone et modèle objet de worlds/voliere.sdf) : suivent la
# volière, sans copie ici. Cap passé en argument : remplace le lacet du monde, l'objet tourne avec le drone.
# Sortie : pose du drone, pose de l'objet (requêtes set_pose), puis position attendue de l'objet « x y z ».
POSES=$("${PYTHON:-python3}" - worlds/voliere.sdf "${1:-}" <<'EOF'
import math, sys
import xml.etree.ElementTree as ET
monde = ET.parse(sys.argv[1]).getroot().find('world')
drone = next((i for i in monde.findall('include') if i.findtext('name') == 'drone'), None)
objet = next((m for m in monde.findall('model') if m.get('name') == 'objet'), None)
if drone is None or objet is None:
    sys.exit('pas de drone ou pas de modèle objet dans ' + sys.argv[1])
x, y, z, _, _, lacet_monde = (float(v) for v in drone.findtext('pose').split())
ox, oy, oz = (float(v) for v in objet.findtext('pose').split()[:3])
lacet = math.radians(float(sys.argv[2])) if sys.argv[2] else lacet_monde
# Décalage drone -> objet du monde, tourné du changement de cap
dx, dy, a = ox - x, oy - y, lacet - lacet_monde
ox, oy = x + dx * math.cos(a) - dy * math.sin(a), y + dx * math.sin(a) + dy * math.cos(a)
qz, qw = math.sin(lacet / 2), math.cos(lacet / 2)
print(f'name: "drone", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {qz}, w: {qw}}}')
print(f'name: "objet", position: {{x: {ox}, y: {oy}, z: {oz}}}, orientation: {{z: {qz}, w: {qw}}}')
print(f'{ox} {oy} {oz}')
EOF
)
POSE=$(echo "$POSES" | sed -n 1p)
POSE_OBJET=$(echo "$POSES" | sed -n 2p)
ATTENDU=$(echo "$POSES" | sed -n 3p)

# Objet raccroché sans tomber : le joint fixe est créé à la position relative du moment, et un objet replacé en
# l'air tombe entre deux commandes gz. D'où : crochet ouvert (un modèle tenu par le joint ne se déplace pas
# seul), Gazebo en pause, drone et objet replacés, raccrochage demandé, reprise : le joint est créé au premier
# pas de calcul, avant toute chute. Position de l'objet vérifiée ensuite, deux essais.
SERVICE='gz service --reptype gz.msgs.Boolean --timeout 2000'
for essai in 1 2; do
    docker compose exec -T gz-server bash -lc "
        gz topic -t /sim/crochet/detach -m gz.msgs.Empty -p '' && sleep 0.5 &&
        $SERVICE -s /world/voliere/control --reqtype gz.msgs.WorldControl --req 'pause: true' && sleep 0.3 &&
        $SERVICE -s /world/voliere/set_pose --reqtype gz.msgs.Pose --req '$POSE' &&
        $SERVICE -s /world/voliere/set_pose --reqtype gz.msgs.Pose --req '$POSE_OBJET' && sleep 0.5 &&
        gz topic -t /sim/crochet/attach -m gz.msgs.Empty -p '' && sleep 0.5 &&
        $SERVICE -s /world/voliere/control --reqtype gz.msgs.WorldControl --req 'pause: false'" > /dev/null
    sleep 1
    # Objet resté à sa place (à 1 cm près) une fois la simu repartie : il est bien tenu par le crochet
    POSITION=$(docker compose exec -T gz-server bash -lc "gz topic -e -t /model/objet/pose -n 1" \
        | sed -n '/^position {/,/^}/p' | awk '/x:/{x=$2} /y:/{y=$2} /z:/{z=$2} END{print x+0, y+0, z+0}')
    if "${PYTHON:-python3}" -c "import math, sys; a = [float(v) for v in sys.argv[1].split()]; \
            b = [float(v) for v in sys.argv[2].split()]; sys.exit(math.dist(a, b) > 0.01)" "$ATTENDU" "$POSITION"; then
        docker compose restart sitl
        echo "Drone au départ, objet raccroché ; le SITL redémarre (prêt à armer dans ~30 s)."
        exit 0
    fi
    echo "Objet en ($POSITION) au lieu de ($ATTENDU) après le raccrochage (essai $essai)" >&2
done
echo "ERREUR : objet du largage pas raccroché sous le drone" >&2
exit 1
