"""Test de l'outil Hauteur et du choix du capteur, appelés comme le fera la mission de la fenêtre.

Aucune mission ne s'en sert encore : le test fait tourner lui-même MavrosDrone, Decollage et Hauteur à 20 Hz
(sans le service drone, qui piloterait aussi ; avec l'UWB, il lance position_ext). Vraie hauteur : Gazebo.
1. correction de +20 cm avec des mesures bruitées : la vraie hauteur monte de 20 cm (± 8 cm) ;
2. passage de la fenêtre au baromètre : hauteur tenue à 5 cm pendant 6 s, puis retour au lidar ;
3. baromètre en panne sur le jeu 2 : hauteur jugée non fiable.

Lancement : python3 tests/run.py hauteur_outil hauteur_outil_uwb. Code de sortie 0 si tout est OK, 1 sinon.
"""
import random
import subprocess
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from commun import DRONE_YAML, SOL_VERITE, UWB_ATTENDU, Etapes, Pixhawk, Radio, attendre, param_drone
from droneload_vol.mavros import MavrosDrone
from droneload_vol.missions import Decollage
from droneload_vol.outils import Hauteur

CORRECTION = 0.20       # m
BRUIT = 0.05            # m, écart-type des mesures simulées
ECART_CORRECTION = 0.08   # m
ECART_FENETRE = 0.05    # m
FENETRE_TIME = 6.0      # s
BAROS = ('SIM_BARO_DISABLE', 'SIM_BAR2_DISABLE', 'SIM_BAR3_DISABLE')


class OutilTest(Node):
    def __init__(self):
        super().__init__('main_node', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.verite = None
        self.create_subscription(PoseStamped, '/sim/drone/pose', lambda m: setattr(self, 'verite', m.pose),
                                 qos_profile_sensor_data)
        self.drone = MavrosDrone(self, tuple(param_drone('main_node', 'ekf_origin')))
        self.decollage = Decollage(self.get_logger(), param_drone('main_node', 'takeoff_altitude'))
        self.hauteur = Hauteur(self.get_logger())
        self.action = None      # appelée à 20 Hz
        self.create_timer(0.05, lambda: self.action and self.action())

    def wait_for(self, condition, timeout):
        return attendre(condition, timeout, spin=lambda: rclpy.spin_once(self, timeout_sec=0.02))

    def pause(self, duree):
        self.wait_for(lambda: False, duree)

    @property
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    @property
    def vraie(self):
        return self.verite.position.z - SOL_VERITE

    def tenir(self):
        """Consigne de vitesse : sur place, hauteur réglée par l'outil."""
        self.drone.send_velocity_local(0, 0, self.hauteur.vz(self.drone, self.now))

    def moyenne(self, duree=2.0):
        zs = []
        self.wait_for(lambda: zs.append(self.vraie), duree)
        return sum(zs) / len(zs)


def main():
    rclpy.init()
    node = OutilTest()
    drone, hauteur = node.drone, node.hauteur
    step = Etapes('TEST OUTIL HAUTEUR')
    radio, pixhawk = Radio(), Pixhawk(node)
    position_ext = None
    try:
        if UWB_ATTENDU:
            position_ext = subprocess.Popen(
                ['bash', '-c', '. drone/install/setup.bash && exec ros2 run droneload_hardware position_ext '
                 f'--ros-args --params-file {DRONE_YAML} -p use_sim_time:=true'])
        if not step('MAVROS et vérité terrain', node.wait_for(lambda: drone.connected and node.verite is not None, 60)):
            return 1
        radio.envoyer('stabilize')
        if not step('capteur connu : lidar', node.wait_for(lambda: drone.source_hauteur == 'lidar', 40)):
            return 1
        node.action = lambda: node.decollage.run(drone, node.now)
        radio.guided()
        if not step('décollage', node.wait_for(lambda: node.decollage.state == 'STATIONNAIRE', 120)):
            return 1
        hauteur.set_cible(1.0)
        node.action = node.tenir
        step('hauteur de 1 m atteinte', node.wait_for(lambda: hauteur.state == 'ATTEINTE', 15))
        node.pause(3.0)

        # 1. Correction : mesures à 20 Hz d'un point 20 cm plus haut que le drone au départ
        z0 = node.moyenne()
        point = drone.get_hauteur() + CORRECTION
        random.seed(1)

        def corriger():
            z = drone.hauteur_image(node.now)
            if z is not None:
                hauteur.corriger(point - z + random.gauss(0, BRUIT), z, node.now)
            node.tenir()
        node.action = corriger
        node.pause(8.0)
        age = hauteur.age_correction(node.now)
        hauteur.figer()
        node.action = node.tenir
        node.pause(3.0)
        z1 = node.moyenne()
        print(f'    vraie hauteur {z0:.2f} -> {z1:.2f} m', flush=True)
        step('corrections prises en compte', age is not None and age < 0.5)
        step(f'montée de {CORRECTION} m (± {ECART_CORRECTION})', abs(z1 - z0 - CORRECTION) < ECART_CORRECTION)

        # 2. Fenêtre : baromètre le temps du passage
        step('baromètre demandé', drone.set_source_hauteur('baro'))
        if not step('baromètre actif', node.wait_for(lambda: drone.source_hauteur == 'baro' and not drone._envoi, 5)):
            return 1
        hauteur.figer(False)
        hauteur.set_cible(drone.get_hauteur())   # nouvelle référence : la hauteur de l'EKF a pu sauter
        zref, ecart, non_fiable = node.vraie, [0.0], [0]

        def mesurer():
            ecart[0] = max(ecart[0], abs(node.vraie - zref))
            non_fiable[0] += drone.get_hauteur() is None
        node.wait_for(mesurer, FENETRE_TIME)
        print(f'    écart maximal au baromètre {ecart[0]:.3f} m', flush=True)
        step(f'hauteur tenue à {ECART_FENETRE} m pendant {FENETRE_TIME:.0f} s', ecart[0] < ECART_FENETRE)
        step('hauteur jugée fiable tout du long', non_fiable[0] == 0)
        step('lidar redemandé', drone.set_source_hauteur('lidar'))
        step('retour au lidar', node.wait_for(lambda: drone.source_hauteur == 'lidar', 5))
        node.pause(3.0)

        # 3. Baromètre en panne sur le jeu 2
        drone.set_source_hauteur('baro')
        step('baromètre actif de nouveau', node.wait_for(lambda: drone.source_hauteur == 'baro', 5))
        node.pause(1.0)
        step('hauteur fiable avant la panne', drone.get_hauteur() is not None)
        print('    baromètres coupés : ' + ', '.join(f'{p} {pixhawk.param(p, 1)}' for p in BAROS), flush=True)
        step('baromètre en panne : hauteur non fiable', node.wait_for(lambda: drone.get_hauteur() is None, 8))
        step('outil en HAUTEUR_INCONNUE ou ECHEC', node.wait_for(
            lambda: hauteur.state in ('HAUTEUR_INCONNUE', 'ECHEC'), 2))
        for p in BAROS:
            pixhawk.param(p, 0)
        node.pause(3.0)
    finally:
        for p in BAROS:
            pixhawk.param(p, 0)
        if drone.armed:
            node.action = None
            drone.land()
            step('atterrissage', node.wait_for(lambda: not drone.armed, 60))
        if position_ext:
            position_ext.terminate()
        radio.fermer()
        node.destroy_node()
        rclpy.shutdown()
    return step.fin()


if __name__ == '__main__':
    sys.exit(main())
