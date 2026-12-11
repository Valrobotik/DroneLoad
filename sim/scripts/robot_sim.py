"""Robot sol PULL-E simulé (règlement 2027, §7.4.1 et annexe 5) : se déplace dans Gazebo et répond sur son UART.

Lancé par le service robot de sim/compose.yml (par chemin, sans colcon build). Le robot réel est fourni par
l'organisation ; l'équipe y branche un ESP32 sur l'UART (en simu : robot/esp32_sim.py, service esp32).

UART : en simu, un port TCP local (PORT, 5610) tient lieu de liaison série 57600 8N1. Côté ESP32 simulé,
pyserial l'ouvre comme un vrai port : serial.serial_for_url('socket://127.0.0.1:5610', baudrate=57600).
Un seul client à la fois (un seul câble) : une autre connexion est refusée tant que le
premier client est branché ; pour piloter le robot à la main (sim/scripts/robot_console.py) ou par un test,
arrêter d'abord le faux ESP32 (docker compose stop esp32). Le débit (10 octets/s au plus)
est très en dessous de 57600 bauds : aucun délai de transmission n'est simulé.

Protocole (annexe 5) :
- reçus : 'D' (0x44) aller à droite, 'G' (0x47) aller à gauche, 'A' (0x41) arrêt ; tout autre octet est
  ignoré et journalisé (sauf retours à la ligne) ;
- envoyés, seulement à l'arrêt, un octet toutes les 100 ms (§7.4.1 ; l'annexe 5 dit « 3 fois après un
  STOP », ce comportement le couvre) :
  - 'N' (0x4E) : pas aligné ;
  - 'F' (0x46 ; le règlement écrit 0x56, qui est 'V' : coquille) : aligné sur le premier ArUco validé ;
  - 'S' (0x53) : second ArUco validé, envoyé 3 fois (hypothèse), puis :
  - le chiffre de la zone de livraison ('1' à '4', paramètre zone) en boucle, une fois les deux validés.
  Un ArUco d'alignement (2 ou 3, au sol de l'autre côté du cache visuel) est validé quand le robot s'arrête
  à moins de `tolerance` (en y) de lui ; ordre libre.
- Hypothèse : droite = -y (droite vue du poste de pilotage, et du robot tourné vers les ArUco 2 et 3).
- Le robot démarre à l'arrêt ; il s'arrête seul en butée (longueur du cache visuel).

Gazebo : consigne de vitesse sur /sim/robot/cmd_vel (plugin VelocityControl du modèle robot), vérité terrain
sur /sim/robot/pose (sim/bridge.yaml). Cotes (ArUco 2 et 3, cache, départ) lues dans sim/worlds/voliere.sdf.

Remise à zéro (alignements oubliés, robot au départ) : sim/scripts/reset_robot.sh.
Paramètres : ros2 param set /robot_sim vitesse 0.2 (m/s), tolerance 0.03 (m), zone 3.
"""
import math
import socket
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

MONDE = Path(__file__).resolve().parent.parent / 'worlds' / 'voliere.sdf'
PORT = 5610
PERIODE_ETAT = 0.1          # s, un octet d'état toutes les 100 ms à l'arrêt
PERIODE_COMMANDE = 0.05     # s, consigne de vitesse envoyée à Gazebo (20 Hz)
NB_S = 3                    # 'S' envoyés avant le chiffre de la zone
GAIN_RAPPEL = 2.0           # 1/s, garde le robot sur sa ligne (x) et son cap (lacet nul)
VITESSE_ARRET = 0.01        # m/s, en dessous le robot est considéré comme arrêté (butée)


def lire_monde(chemin=MONDE):
    """y des ArUco 2 et 3, butées en y (cache visuel moins la demi-largeur du robot), x de départ du robot."""
    monde = ET.parse(chemin).getroot().find('world')
    modeles = {m.get('name'): m for m in monde.findall('model')}

    def pose(element):
        return [float(v) for v in element.findtext('pose').split()]

    arucos = {}
    for visuel in modeles['marquages_sol'].iter('visual'):
        nom = visuel.get('name')
        if nom in ('aruco_2', 'aruco_3'):
            arucos[int(nom[-1])] = pose(visuel)[1]
    cache = next(modeles['cache_visuel'].iter('visual'))
    y_cache = pose(cache)[1]
    long_cache = float(cache.find('geometry/box/size').text.split()[1])
    robot = modeles['robot']
    corps = next(v for v in robot.iter('visual') if v.get('name') == 'corps')
    demi_largeur = float(corps.find('geometry/box/size').text.split()[1]) / 2
    butees = (y_cache - long_cache / 2 + demi_largeur, y_cache + long_cache / 2 - demi_largeur)
    if len(arucos) != 2:
        raise SystemExit(f'ArUco 2 et 3 introuvables dans {chemin}')
    return arucos, butees, pose(robot)[0]


class RobotSim(Node):
    def __init__(self):
        super().__init__('robot_sim', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.declare_parameter('vitesse', 0.10)
        self.declare_parameter('tolerance', 0.03)
        self.declare_parameter('zone', 1)
        self.add_on_set_parameters_callback(self._on_params)
        self.vitesse = 0.10
        self.tolerance = 0.03
        self.zone = 1

        self.arucos, self.butees, self.x_ligne = lire_monde()
        self.verite = None
        self.commande = 'A'          # dernière commande : 'D', 'G' ou 'A' (démarre à l'arrêt)
        self.valides = []            # ArUco validés, dans l'ordre
        self.s_restants = 0
        self.dernier_octet = None

        self.serveur = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.serveur.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.serveur.bind(('127.0.0.1', PORT))
        self.serveur.listen(1)
        self.serveur.setblocking(False)
        self.client = None

        self.pub_vitesse = self.create_publisher(Twist, '/sim/robot/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/sim/robot/pose', self._on_verite, qos_profile_sensor_data)
        self.create_timer(0.01, self._uart)
        self.create_timer(PERIODE_COMMANDE, self._piloter)
        self.create_timer(PERIODE_ETAT, self._envoyer_etat)
        self.pub_vitesse.publish(Twist())   # Gazebo garde la dernière consigne : arrêt au démarrage
        self.get_logger().info(
            f'Robot PULL-E simulé : UART sur TCP 127.0.0.1:{PORT}, ArUco 2 en y={self.arucos[2]:.2f}, '
            f'ArUco 3 en y={self.arucos[3]:.2f}, butées {self.butees[0]:.2f} / {self.butees[1]:.2f}, '
            f'zone {self.zone}')

    def _on_params(self, params):
        for p in params:
            if p.name == 'vitesse':
                self.vitesse = float(p.value)
            elif p.name == 'tolerance':
                self.tolerance = float(p.value)
            elif p.name == 'zone':
                if not 1 <= int(p.value) <= 9:
                    return SetParametersResult(successful=False, reason='zone : un chiffre de 1 à 9')
                self.zone = int(p.value)
            self.get_logger().info(f'{p.name} = {p.value}')
        return SetParametersResult(successful=True)

    def _on_verite(self, msg):
        self.verite = msg.pose

    # --- UART ---------------------------------------------------------------------------------------------

    def _uart(self):
        try:
            nouveau, adresse = self.serveur.accept()
        except BlockingIOError:
            nouveau = None
        if nouveau is not None and self.client is not None:
            nouveau.close()
            self.get_logger().warn(f'UART : connexion de {adresse[0]}:{adresse[1]} refusée, déjà un client '
                                   '(arrêter le faux ESP32 : docker compose stop esp32)')
        elif nouveau is not None:
            nouveau.setblocking(False)
            self.client = nouveau
            self.get_logger().info(f'UART : client connecté ({adresse[0]}:{adresse[1]})')
        if self.client is None:
            return
        try:
            donnees = self.client.recv(64)
        except BlockingIOError:
            return
        except OSError:
            donnees = b''
        if not donnees:
            self.get_logger().warn('UART : client déconnecté')
            self.client.close()
            self.client = None
            return
        for octet in donnees:
            self._recevoir(chr(octet))

    def _recevoir(self, c):
        if c in 'DGA':
            if c != self.commande:
                self.get_logger().info({'D': 'commande D : droite', 'G': 'commande G : gauche',
                                        'A': 'commande A : arrêt'}[c])
            self.commande = c
            self.dernier_octet = None
        elif c not in '\r\n':
            self.get_logger().warn(f'UART : octet inconnu {c!r} ignoré')

    def _ecrire(self, c):
        if c != self.dernier_octet:
            self.get_logger().info(f'envoie {c!r}')
            self.dernier_octet = c
        if self.client is None:
            return
        try:
            self.client.sendall(c.encode('ascii'))
        except OSError:
            self.get_logger().warn('UART : envoi impossible, client déconnecté')
            self.client.close()
            self.client = None

    # --- Déplacement et état ------------------------------------------------------------------------------

    def _piloter(self):
        cmd = Twist()
        if self.verite is not None:
            p, q = self.verite.position, self.verite.orientation
            lacet = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if self.commande == 'D' and p.y <= self.butees[0]:
                self._butee()
            elif self.commande == 'G' and p.y >= self.butees[1]:
                self._butee()
            vy = {'D': -self.vitesse, 'G': self.vitesse}.get(self.commande, 0.0)
            # Consigne dans le repère du robot (VelocityControl) : lacet nul attendu, petit rappel sinon
            vx = -GAIN_RAPPEL * (p.x - self.x_ligne)
            cmd.linear.x = vx * math.cos(lacet) + vy * math.sin(lacet)
            cmd.linear.y = -vx * math.sin(lacet) + vy * math.cos(lacet)
            cmd.angular.z = -GAIN_RAPPEL * lacet
        self.pub_vitesse.publish(cmd)

    def _butee(self):
        self.get_logger().info('butée : arrêt')
        self.commande = 'A'

    def _aligne(self):
        """ArUco (2 ou 3) devant lequel est le robot, ou None."""
        if self.verite is None:
            return None
        y = self.verite.position.y
        for ident, y_aruco in self.arucos.items():
            if abs(y - y_aruco) <= self.tolerance:
                return ident
        return None

    def _envoyer_etat(self):
        if self.commande != 'A' or self.verite is None:
            return
        ident = self._aligne()
        if ident is not None and ident not in self.valides and len(self.valides) < 2:
            self.valides.append(ident)
            if len(self.valides) == 1:
                self.get_logger().info(f'ArUco {ident} validé : premier alignement (LED bleue)')
            else:
                self.get_logger().info(f'ArUco {ident} validé : second alignement (LED bleue), '
                                       f'zone {self.zone}')
                self.s_restants = NB_S
        if self.s_restants > 0:
            self.s_restants -= 1
            self._ecrire('S')
        elif len(self.valides) == 2:
            self._ecrire(str(self.zone))
        elif ident is not None:
            self._ecrire('F')
        else:
            self._ecrire('N')


def main():
    rclpy.init()
    node = RobotSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_vitesse.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
