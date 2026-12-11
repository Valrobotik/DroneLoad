"""Test de l'outil Trajet, appelé comme le feront les missions (aller_a, decaler, vitesse, orientation).

Le test fait tourner lui-même MavrosDrone, Decollage, Trajet et Hauteur à 20 Hz (sans le service drone, qui
piloterait aussi ; avec l'UWB, il lance position_ext). Vrai mouvement : Gazebo (/sim/drone/pose), comparé en déplacements relatifs (sans UWB,
l'EKF dérive avec le flux optique). Les couches 1 et 3 de l'évitement (Obstacles) ne sont pas testées ici :
aucun capteur d'obstacles en simu (tests/unitaires/test_obstacles.py).
1. aller_a avec orientation vers un point 1,5 m à gauche : le drone tourne d'abord (cap +90° à 10°), arrive ;
2. decaler de 1 m vers l'avant (repère du drone) : vrai déplacement de 1 m dans l'axe du drone ;
3. vitesse de 0,3 m/s vers l'avant pendant 3 s : ~0,9 m parcourus, puis arrêt seul.

Lancement : python3 tests/run.py trajet trajet_uwb. Code de sortie 0 si tout est OK, 1 sinon.
"""
import math
import subprocess
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from commun import DRONE_YAML, UWB_ATTENDU, Etapes, Radio, attendre, param_drone, verifier_uwb
from droneload_vol.mavros import MavrosDrone
from droneload_vol.missions import Decollage
from droneload_vol.outils import Hauteur, Trajet
from droneload_vol.reperes import cap_quaternion

ECART_CAP = math.radians(10)
ECART_DISTANCE = 0.25   # m entre le déplacement voulu et le vrai (flux optique seul)
ECART_AXE = math.radians(15)


def ecart_angle(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class TrajetTest(Node):
    def __init__(self):
        super().__init__('main_node', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.verite = None
        self.create_subscription(PoseStamped, '/sim/drone/pose', lambda m: setattr(self, 'verite', m.pose),
                                 qos_profile_sensor_data)
        log = self.get_logger()
        self.drone = MavrosDrone(self, tuple(param_drone('main_node', 'ekf_origin')))
        self.decollage = Decollage(log, param_drone('main_node', 'takeoff_altitude'))
        self.hauteur = Hauteur(log)
        self.trajet = Trajet(log, vitesse_max=0.5, precision=0.1)
        self.action = None      # appelée à 20 Hz
        self.create_timer(0.05, lambda: self.action and self.action())

    def wait_for(self, condition, timeout):
        return attendre(condition, timeout, spin=lambda: rclpy.spin_once(self, timeout_sec=0.02))

    def pause(self, duree):
        self.wait_for(lambda: False, duree)

    @property
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def vrai(self):
        """(x, y, cap) vrais (Gazebo)."""
        p, o = self.verite.position, self.verite.orientation
        return p.x, p.y, cap_quaternion((o.x, o.y, o.z, o.w))

    def suivre(self):
        """Comme une mission : un seul envoi par tick."""
        vx, vy, yaw_rate = self.trajet.commande(self.drone, self.now)
        self.drone.send_velocity_local(vx, vy, self.hauteur.vz(self.drone, self.now), yaw_rate)

    def vitesse_vraie(self, duree=1.0):
        x0, y0, _ = self.vrai()
        self.pause(duree)
        x1, y1, _ = self.vrai()
        return math.hypot(x1 - x0, y1 - y0) / duree


def main():
    rclpy.init()
    node = TrajetTest()
    drone, trajet, hauteur = node.drone, node.trajet, node.hauteur
    step = Etapes('TEST OUTIL TRAJET')
    radio = Radio()
    position_ext = None
    try:
        if UWB_ATTENDU:
            position_ext = subprocess.Popen(
                ['bash', '-c', '. drone/install/setup.bash && exec ros2 run droneload_hardware position_ext '
                 f'--ros-args --params-file {DRONE_YAML} -p use_sim_time:=true'])
        if not step('MAVROS et vérité terrain', node.wait_for(lambda: drone.connected and node.verite is not None, 60)):
            return 1
        if not step('source de l\'EKF lue', node.wait_for(lambda: drone.source_ekf is not None, 30)):
            return 1
        if not verifier_uwb(step, drone.source_ekf == 'uwb'):
            return 1
        radio.envoyer('stabilize')
        node.action = lambda: node.decollage.run(drone, node.now)
        radio.guided()
        if not step('décollage', node.wait_for(lambda: node.decollage.state == 'STATIONNAIRE', 120)):
            return 1
        hauteur.set_cible(1.0)
        node.action = node.suivre
        step('hauteur de 1 m atteinte', node.wait_for(lambda: hauteur.state == 'ATTEINTE', 15))
        node.pause(3.0)

        # 1. aller_a avec orientation : 1,5 m vers la gauche du drone
        cap0 = drone.get_cap()
        x0, y0, vcap0 = node.vrai()
        px, py = drone.get_position()
        trajet.orienter = True
        trajet.aller_a(px - 1.5 * math.sin(cap0), py + 1.5 * math.cos(cap0))
        node.pause(1.0)
        _, _, vcap = node.vrai()
        step('rotation d\'abord, vers la gauche', ecart_angle(vcap, vcap0) > math.radians(10))
        if not step('arrivé (aller_a)', node.wait_for(lambda: trajet.state == 'ARRIVE', 30)):
            return 1
        node.pause(2.0)
        x1, y1, vcap1 = node.vrai()
        tourne = ecart_angle(vcap1, vcap0)
        dep = math.hypot(x1 - x0, y1 - y0)
        print(f'    cap tourné de {math.degrees(tourne):.0f}°, vrai déplacement {dep:.2f} m', flush=True)
        step('cap +90° (à 10°)', abs(tourne - math.pi / 2) < ECART_CAP)
        step('vrai déplacement de 1,5 m', abs(dep - 1.5) < ECART_DISTANCE)
        step('déplacement vers la gauche du départ',
             abs(ecart_angle(math.atan2(y1 - y0, x1 - x0), vcap0 + math.pi / 2)) < ECART_AXE)

        # 2. decaler de 1 m vers l'avant du drone, cap libre
        trajet.orienter = False
        step('decaler accepté', trajet.decaler(drone, 1.0, 0.0))
        if not step('arrivé (decaler)', node.wait_for(lambda: trajet.state == 'ARRIVE', 20)):
            return 1
        node.pause(2.0)
        x2, y2, vcap2 = node.vrai()
        dep = math.hypot(x2 - x1, y2 - y1)
        axe = ecart_angle(math.atan2(y2 - y1, x2 - x1), vcap2)
        print(f'    vrai déplacement {dep:.2f} m, à {math.degrees(axe):.0f}° de l\'axe du drone', flush=True)
        step('vrai déplacement de 1 m', abs(dep - 1.0) < ECART_DISTANCE)
        step('dans l\'axe du drone', abs(axe) < ECART_AXE)
        step('cap inchangé', abs(ecart_angle(vcap2, vcap1)) < ECART_CAP)

        # 3. vitesse de 0,3 m/s vers l'avant pendant 3 s
        trajet.vitesse(0.3, 0.0, duree=3.0)
        if not step('fin de la consigne de vitesse', node.wait_for(lambda: trajet.state == 'ARRIVE', 6)):
            return 1
        node.pause(2.0)
        x3, y3, _ = node.vrai()
        dep = math.hypot(x3 - x2, y3 - y2)
        print(f'    vrai déplacement {dep:.2f} m', flush=True)
        step('environ 0,9 m parcourus', abs(dep - 0.9) < ECART_DISTANCE)
        v = node.vitesse_vraie()
        print(f'    vitesse après l\'arrêt {v:.2f} m/s', flush=True)
        step('arrêté seul', v < 0.1)
    finally:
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
