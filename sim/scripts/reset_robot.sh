#!/bin/bash
# Remet le robot PULL-E simulé à zéro sans relancer la simu : service robot arrêté, vitesse nulle envoyée à
# Gazebo (le plugin VelocityControl garde la dernière consigne), modèle replacé à sa pose de départ, puis
# service robot relancé (alignements oubliés, robot à l'arrêt).
# Depuis la racine : ./sim/scripts/reset_robot.sh (ou ./scripts/reset_robot.sh depuis sim/)
set -e
cd "$(dirname "$0")/.."   # dossier du compose.yml
# Pose de départ lue dans le monde (modèle robot de worlds/voliere.sdf), sans copie ici
POSE=$("${PYTHON:-python3}" - worlds/voliere.sdf <<'EOF'
import sys
import xml.etree.ElementTree as ET
for modele in ET.parse(sys.argv[1]).getroot().find('world').findall('model'):
    if modele.get('name') == 'robot':
        x, y, z = (float(v) for v in modele.findtext('pose').split()[:3])
        print(f'name: "robot", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1}}')
        break
else:
    sys.exit('pas de robot dans ' + sys.argv[1])
EOF
)

docker compose stop robot > /dev/null 2>&1
docker compose exec -T gz-server bash -lc "gz topic -t /model/robot/cmd_vel -m gz.msgs.Twist -p '' \
    && gz service -s /world/voliere/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 --req '$POSE'" > /dev/null
docker compose start robot > /dev/null 2>&1
echo "Robot au départ, à l'arrêt, alignements oubliés."
