"""Test du largage simulé : objet accroché sous le drone, lâché par set_hook comme depuis le dashboard.

Au départ, le drone est posé sur l'ArUco 0, l'objet accroché sous le châssis, 5 cm en arrière du centre
(joint détachable du modèle du drone, remis par sim/scripts/reset_drone.sh). Étapes :
- objet à sa place sous le crochet au départ ;
- set_hook hook_close au sol : rien ne bouge (un crochet fermé ne lâche pas) ;
- décollage (radio simulée en GUIDED) : l'objet monte avec le drone ;
- stationnaire au-dessus de l'ArUco 0, set_hook hook_open : l'objet tombe ;
- premier contact de l'objet avec le sol sur l'ArUco 0 (règlement 2027 : un dépôt ne compte que si le
  premier contact est la cible), d'après la vérité Gazebo /sim/objet/pose (200 Hz) ;
- le drone, 50 g plus léger, garde sa hauteur ; atterrissage.

Lancement : python3 tests/run.py largage, qui prépare la simu. À la main : simu lancée avec le code du drone
(docker compose --profile drone up -d), drone et objet au départ (sim/scripts/reset_drone.sh), puis
docker compose exec companion bash -lc 'python3 tests/simu/largage.py'
Code de sortie 0 si tout est OK, 1 sinon.
"""
import math
import sys
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from commun import SDF, TAKEOFF_ALT, ClientMqtt, Etapes, Radio, attendre, position_sdf

ALT_TOLERANCE = 0.2      # m
CIBLE = 'aruco_0'        # visuel du monde sous le drone au départ : zone de dépôt du test
CIBLE_XY = position_sdf(CIBLE)[:2]
CIBLE_COTE = 0.24        # m, côté du visuel de l'ArUco dans le monde (texture avec sa marge blanche)
RAYON_OBJET = 0.031      # m (anneau Ø62 mm du règlement)
EPAISSEUR_OBJET = 0.02   # m (modèle objet de sim/worlds/voliere.sdf)
CONTACT = 0.005          # m : point le plus bas de l'objet à moins de CONTACT du sol = contact
SOUS_CROCHET = 0.02      # m, écart objet / place attendue sous le crochet toléré tant qu'il est accroché
STABLE = 3.0             # s de hauteur tenue après le largage


def decalage_objet(sdf=SDF):
    """Position de l'objet accroché dans le repère du drone (avant, gauche, haut), d'après les poses de départ du
    drone et de l'objet dans le monde (drone non tourné dans le monde)."""
    monde = ET.parse(sdf).getroot().find('world')
    drone = next(i for i in monde.findall('include') if i.findtext('name') == 'drone')
    objet = next(m for m in monde.findall('model') if m.get('name') == 'objet')
    d = [float(v) for v in drone.findtext('pose').split()[:3]]
    o = [float(v) for v in objet.findtext('pose').split()[:3]]
    return tuple(b - a for a, b in zip(d, o))


DECALAGE = decalage_objet()


def point_bas(pose):
    """Hauteur du point le plus bas du disque (cylindre d'axe z incliné par l'orientation de la pose)."""
    q = pose.orientation
    cos_inclinaison = min(1.0, abs(1 - 2 * (q.x * q.x + q.y * q.y)))   # composante z de l'axe du cylindre
    sin_inclinaison = math.sqrt(max(0.0, 1 - cos_inclinaison ** 2))
    return pose.position.z - RAYON_OBJET * sin_inclinaison - EPAISSEUR_OBJET / 2 * cos_inclinaison


class LargageTest(Node):
    def __init__(self):
        super().__init__('largage_test')
        self.state = State()
        self.height = None
        self.drone = None
        self.objet = None
        self.contact = None      # pose de l'objet au premier contact avec le sol après le largage
        self.suivre_chute = False
        self.create_subscription(State, '/mavros/state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(Range, '/mavros/rangefinder/rangefinder',
                                 lambda m: setattr(self, 'height', m.range), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/sim/drone/pose',
                                 lambda m: setattr(self, 'drone', m.pose), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/sim/objet/pose', self._on_objet, qos_profile_sensor_data)
        self.mqtt = ClientMqtt('largage_test')

    def _on_objet(self, msg):
        self.objet = msg.pose
        if self.suivre_chute and self.contact is None and point_bas(msg.pose) < CONTACT:
            self.contact = msg.pose

    def wait_for(self, condition, timeout):
        return attendre(condition, timeout, spin=lambda: rclpy.spin_once(self, timeout_sec=0.05))

    def ecart_crochet(self):
        """Distance (m) entre l'objet et sa place sous le crochet (DECALAGE dans le repère du drone, tourné du cap du
        drone ; inclinaison du drone négligée), None sans les deux poses."""
        if self.objet is None or self.drone is None:
            return None
        d, q = self.drone.position, self.drone.orientation
        cap = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ax, ay, az = DECALAGE
        place = (d.x + ax * math.cos(cap) - ay * math.sin(cap), d.y + ax * math.sin(cap) + ay * math.cos(cap), d.z + az)
        o = self.objet.position
        return math.dist((o.x, o.y, o.z), place)

    def sous_le_crochet(self):
        ecart = self.ecart_crochet()
        return ecart is not None and ecart < SOUS_CROCHET

    def at_alt(self):
        return self.height is not None and abs(self.height - TAKEOFF_ALT) < ALT_TOLERANCE

    def set_hook(self, ouvert):
        self.mqtt.commande('set_hook', state='hook_open' if ouvert else 'hook_close')


def main():
    rclpy.init()
    node = LargageTest()
    radio = Radio()
    step = Etapes('TEST DU LARGAGE')
    try:
        if not step('télémétrie MQTT, MAVROS et poses Gazebo du drone et de l\'objet reçues',
                    node.wait_for(lambda: node.mqtt.telemetry is not None and node.state.connected
                                  and node.drone is not None and node.objet is not None, 60)):
            return 1
        if not step(f'objet au départ à sa place sous le crochet (écart {node.ecart_crochet():.3f} m)',
                    node.sous_le_crochet()):
            return 1

        # Crochet fermé : l'objet reste accroché (servo commandé, rien ne tombe)
        node.set_hook(False)
        node.wait_for(lambda: False, 1.0)

        node.mqtt.set_mode('takeoff')
        node.wait_for(lambda: node.mqtt.mission == 'takeoff:ATTENTE_GUIDED', 10)
        radio.guided()
        if not step(f'décollage à {TAKEOFF_ALT} m avec l\'objet',
                    node.wait_for(lambda: node.state.armed and node.at_alt(), 150)):
            return 1
        node.wait_for(lambda: False, 3.0)   # le drone dépasse un peu la cible avant de se stabiliser
        node.mqtt.set_mode('attente')
        node.wait_for(lambda: False, 3.0)
        hauteur_objet = node.objet.position.z
        if not step(f'objet monté avec le drone (objet à {hauteur_objet:.2f} m, '
                    f'{node.ecart_crochet():.3f} m de sa place sous le crochet)',
                    hauteur_objet > TAKEOFF_ALT / 2 and node.sous_le_crochet()):
            return 1

        d = node.drone.position
        print(f'    drone en ({d.x:.2f}, {d.y:.2f}), cible {CIBLE} en ({CIBLE_XY[0]:.2f}, {CIBLE_XY[1]:.2f})', flush=True)
        node.suivre_chute = True
        node.set_hook(True)
        if not step('crochet ouvert : l\'objet touche le sol',
                    node.wait_for(lambda: node.contact is not None, 5.0)):
            return 1
        c = node.contact.position
        dx, dy = c.x - CIBLE_XY[0], c.y - CIBLE_XY[1]
        print(f'    premier contact en ({c.x:.3f}, {c.y:.3f}), à ({dx:+.3f}, {dy:+.3f}) m du centre de la cible',
              flush=True)
        step(f'premier contact sur la cible ({CIBLE}, {CIBLE_COTE * 100:.0f} cm de côté)',
             abs(dx) < CIBLE_COTE / 2 and abs(dy) < CIBLE_COTE / 2)
        step(f'hauteur tenue {STABLE:.0f} s après le largage',
             not node.wait_for(lambda: not (node.state.armed and node.at_alt()), STABLE))

        node.mqtt.set_mode('land')
        step('atterrissage et désarmement', node.wait_for(lambda: not node.state.armed, 60))
        node.mqtt.set_mode('attente')
    finally:
        node.mqtt.atterrir_si_arme()
        radio.fermer()
        node.mqtt.fermer()
        node.destroy_node()
        rclpy.shutdown()
    return step.fin()


if __name__ == '__main__':
    sys.exit(main())
