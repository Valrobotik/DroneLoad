"""Test de la hauteur de vol et du choix du capteur (lidar ou baromètre) dans le code du drone.

Piloté par MQTT comme le dashboard, comparé à la vraie hauteur (Gazebo, /sim/drone/pose) :
1. set_source baro désarmé : actif avant le décollage, vol normal, refusé en vol ; retour au lidar ;
2. 1,5 m puis 0,7 m sur place : écart de 15 cm au plus ; puis la même chose en se déplaçant ;
3. RC9 en haut pendant une mission : jeu 3 (baro), plus aucun changement envoyé ; RC9 en bas : lidar ;
4. avec l'UWB, pilote en FlowHold, lidar muet pour la Pi : aucun changement envoyé ;
5. lidar coupé. Avec l'UWB : passage au baromètre, hauteur tenue à 10 cm pendant 12 s. Sans : la Pixhawk atterrit.

Lancement : python3 tests/run.py hauteur hauteur_uwb. Code de sortie 0 si tout est OK, 1 sinon.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, StatusText
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String

from commun import SOL_VERITE, TAKEOFF_ALT, ClientMqtt, Etapes, Pixhawk, Radio, attendre, entier, verifier_uwb, xy

ECART_MAX = 0.15        # m : vraie hauteur en fin de montée ou de descente
ECART_PANNE = 0.10      # m : lidar coupé, avec l'UWB
PANNE_TIME = 12.0       # s
CHANGEMENT = 'Hauteur de l\'EKF :'   # log de main_node à chaque changement de jeu réussi


class HauteurTest(Node):
    def __init__(self):
        super().__init__('hauteur_test')
        self.state, self.mission, self.verite, self.ekf = State(), '', None, None
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, '/mavros/state', lambda m: setattr(self, 'state', m), 10)
        self.create_subscription(String, '/mission/state', lambda m: setattr(self, 'mission', m.data), latched)
        self.create_subscription(PoseStamped, '/sim/drone/pose', lambda m: setattr(self, 'verite', m.pose),
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: setattr(self, 'ekf', m.pose),
                                 qos_profile_sensor_data)
        self.create_subscription(StatusText, '/mavros/statustext/recv',
                                 lambda m: print(f'    Pixhawk : {m.text}', flush=True), qos_profile_sensor_data)
        self.fcu_params = self.create_client(GetParameters, '/mavros/param/get_parameters')
        self.radio, self.pixhawk = Radio(), Pixhawk(self)
        self.mqtt = ClientMqtt('hauteur_test')

    def wait_for(self, condition, timeout):
        return attendre(condition, timeout, spin=lambda: rclpy.spin_once(self, timeout_sec=0.05))

    def pause(self, duree):
        self.wait_for(lambda: False, duree)

    def avec_uwb(self):
        if not self.fcu_params.wait_for_service(timeout_sec=5.0):
            return None
        f = self.fcu_params.call_async(GetParameters.Request(names=['EK3_SRC1_POSXY']))
        self.wait_for(f.done, 5.0)
        posxy = entier(f.result()) if f.done() else None
        return None if posxy is None else posxy == 6

    @property
    def hauteur(self):
        return self.verite.position.z - SOL_VERITE

    @property
    def source(self):
        return (self.mqtt.telemetry or {}).get('source_hauteur')

    def decoller(self):
        self.mqtt.set_mode('takeoff')
        self.radio.guided()
        ok = self.wait_for(lambda: self.mission == 'takeoff:STATIONNAIRE', 150)
        self.pause(3.0)
        return ok

    def atterrir(self):
        self.mqtt.set_mode('land')
        ok = self.wait_for(lambda: not self.state.armed, 60)
        self.mqtt.set_mode('attente')
        return ok

    def aller(self, x, y, z=None):
        self.mqtt.set_point(x, y, z)
        self.pause(0.5)   # point reçu avant le mode
        self.mqtt.set_mode('deplacement')
        self.pause(0.5)
        return self.wait_for(lambda: self.mission == 'deplacement:ARRIVE', 40)

    def muet(self, duree):
        """Lidar muet pour la Pi pendant duree (main_node redemande le flux : recoupé sans cesse)."""
        fin = time.monotonic() + duree
        while time.monotonic() < fin:
            self.pixhawk.lidar_flux(0)
            self.pause(0.1)


def main():
    rclpy.init()
    node = HauteurTest()
    step = Etapes('TEST HAUTEUR')
    mqtt = node.mqtt
    try:
        if not step('télémétrie, MAVROS et vérité terrain', node.wait_for(
                lambda: mqtt.telemetry is not None and node.state.connected and node.verite is not None, 60)):
            return 1
        uwb, fin = None, time.monotonic() + 30
        while uwb is None and time.monotonic() < fin:
            uwb = node.avec_uwb()
            node.pause(0.5)
        if not step('paramètres de l\'autopilote lus', uwb is not None) or not verifier_uwb(step, uwb):
            return 1
        node.radio.envoyer('stabilize')
        if not step('capteur au démarrage : lidar', node.wait_for(lambda: node.source == 'lidar', 20)):
            return 1

        # 1. Baromètre par défaut
        mqtt.commande('set_source', source='baro')
        if not step('set_source baro désarmé : actif avant le décollage', node.wait_for(lambda: node.source == 'baro', 10)):
            return 1
        if not step('décollage au baromètre', node.decoller()):
            return 1
        print(f'    vraie hauteur {node.hauteur:.2f} m', flush=True)
        step('baromètre toujours utilisé en vol, hauteur entre 0,75 et 1,25 m',
             node.source == 'baro' and abs(node.hauteur - 1.0) < 0.25)
        mqtt.commande('set_source', source='lidar')
        node.pause(3.0)
        step('set_source refusé en vol', node.source == 'baro' and mqtt.log_recu('Refusé : set_source'))
        if not step('atterrissage', node.atterrir()):
            return 1
        node.wait_for(lambda: not mqtt.armed, 5)   # télémétrie à 1 Hz : mqtt_server aussi sait le drone désarmé
        node.pause(1.0)
        mqtt.commande('set_source', source='lidar')
        if not step('retour au lidar, désarmé', node.wait_for(lambda: node.source == 'lidar', 10)):
            return 1

        # 2. Hauteurs données
        if not step('décollage au lidar', node.decoller()):
            return 1
        print(f'    vraie hauteur {node.hauteur:.2f} m', flush=True)
        step(f'vraie hauteur à {ECART_MAX} m de {TAKEOFF_ALT} m après le décollage',
             abs(node.hauteur - TAKEOFF_ALT) < ECART_MAX)
        x0, y0 = xy(node.ekf)
        for nom, dy, z in (('sur place', 0.0, 1.5), ('sur place', 0.0, 0.7), ('en se déplaçant', 1.0, 1.5),
                           ('en se déplaçant', 0.0, 0.7), ('en se déplaçant', 0.0, 1.0)):
            ok = node.aller(x0, y0 + dy, z)
            step(f'{z} m {nom} : ARRIVE', ok)
            node.pause(2.0)
            print(f'    vraie hauteur {node.hauteur:.2f} m', flush=True)
            step(f'vraie hauteur à {ECART_MAX} m de {z} m', abs(node.hauteur - z) < ECART_MAX)

        # 3. RC9 en haut pendant une mission
        node.mqtt.set_point(x0, y0 + 1.0)
        node.pause(0.3)
        node.radio.set_rc9(2000)
        step('RC9 en haut : baromètre (jeu 3)', node.wait_for(lambda: node.source == 'baro', 5))
        n = len(mqtt.logs)
        mqtt.set_mode('attente')   # une demande de mode redemande le lidar de drone.yaml, sauf si le pilote a la main
        node.pause(5.0)
        step('RC9 en haut : aucun changement envoyé', not mqtt.log_recu(CHANGEMENT, n) and node.source == 'baro')
        step('toujours en vol', node.state.armed and node.hauteur > 0.5)
        node.radio.set_rc9(1000)
        step('RC9 en bas : lidar', node.wait_for(lambda: node.source == 'lidar', 5))
        node.pause(4.0)

        # 4. Pilote hors GUIDED
        if uwb:
            node.radio.envoyer('flowhold', gaz=1500)
            step('pilote en FlowHold', node.wait_for(lambda: node.state.mode not in ('GUIDED', ''), 3))
            n = len(mqtt.logs)
            node.muet(3.0)
            step('hors GUIDED, lidar muet : aucun changement envoyé',
                 not mqtt.log_recu(CHANGEMENT, n) and not mqtt.log_recu('Lidar muet en vol', n))
            node.pixhawk.lidar_flux(20)
            node.pause(2.0)
            node.radio.guided()
            step('retour en GUIDED', node.wait_for(lambda: node.state.mode == 'GUIDED', 5))
            mqtt.set_mode('attente')
            node.pause(4.0)

        # 5. Lidar coupé (pour la Pixhawk : RNGFND1_MIN ; pour la Pi : flux 173)
        depart = node.hauteur
        step('lidar coupé', node.pixhawk.param('RNGFND1_MIN', 7.0))
        n = len(mqtt.logs)
        if uwb:
            node.muet(1.5)
            step('lidar muet : passage au baromètre', mqtt.log_recu('Lidar muet en vol', n)
                 and node.wait_for(lambda: node.source == 'baro', 3))
            ecart, fin = 0.0, time.monotonic() + PANNE_TIME
            while time.monotonic() < fin:
                node.pause(0.1)
                ecart = max(ecart, abs(node.hauteur - depart))
            print(f'    écart maximal {ecart:.2f} m', flush=True)
            step(f'hauteur tenue à {ECART_PANNE} m pendant {PANNE_TIME:.0f} s', node.state.armed and ecart < ECART_PANNE)
            step('lidar rétabli', node.pixhawk.param('RNGFND1_MIN', 0.01))
            node.pixhawk.lidar_flux(20)
            node.pause(4.0)
            step('pas de retour automatique au lidar', node.source == 'baro')
            mqtt.set_mode('attente')
            step('nouvelle demande de mode : retour au lidar', node.wait_for(lambda: node.source == 'lidar', 6))
            step('atterrissage', node.atterrir())
        else:
            node.muet(1.5)
            step('sans UWB : pas de passage au baromètre', not mqtt.log_recu('Lidar muet en vol', n))
            step('la Pixhawk atterrit seule', node.wait_for(lambda: not node.state.armed, 60))
    finally:
        node.pixhawk.param('RNGFND1_MIN', 0.01)
        node.pixhawk.lidar_flux(20)
        node.radio.set_rc9(1000)
        mqtt.atterrir_si_arme()
        mqtt.set_mode('attente')
        mqtt.commande('set_source', source='lidar')
        time.sleep(0.5)
        node.radio.fermer()
        mqtt.fermer()
        node.destroy_node()
        rclpy.shutdown()
    return step.fin()


if __name__ == '__main__':
    sys.exit(main())
