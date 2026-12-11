"""Test du robot sol PULL-E simulé (sim/scripts/robot_sim.py), sans le drone : on pilote le robot par son UART
(port TCP 5610) comme le fera l'ESP32, et on vérifie sa pose dans Gazebo (/sim/robot/pose, vérité terrain).

Cas vérifiés (règlement 2027, §7.4.1 et annexe 5) :
1. au départ, à l'arrêt : 'N' toutes les 100 ms ;
2. 'D' : le robot va vers -y (loin des ArUco) à la vitesse réglée, sans rien envoyer en mouvement ;
   'A' : il s'arrête ;
3. arrêt à 6 cm de l'ArUco 3 (tolérance 3 cm) : 'N' ;
4. arrêt devant l'ArUco 3 : 'F' (premier alignement, l'ArUco 3 avant le 2 : ordre libre) ;
5. arrêt devant l'ArUco 2 : 'S' trois fois, puis le chiffre de la zone en boucle ;
6. 'D' prolongé : arrêt seul en butée, le chiffre continue ;
7. paramètre zone changé : le nouveau chiffre.

Prérequis : simu lancée, faux ESP32 arrêté (le robot n'accepte qu'un client) et robot remis à zéro
(sim/scripts/reset_robot.sh) : python3 tests/run.py robot le fait. À la main, depuis sim/ :
    docker compose stop esp32 && ./scripts/reset_robot.sh
    docker compose exec companion bash -lc 'python3 tests/simu/robot.py'
Le robot vit en temps simulé (/clock) : débit et vitesse sont mesurés en temps simulé, la simu pouvant
tourner moins vite que le temps réel.
Code de sortie 0 si tout est OK, 1 sinon.
"""
import socket
import sys
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from commun import Etapes, attendre, ros2

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'sim' / 'scripts'))
from robot_sim import NB_S, PORT, lire_monde   # noqa: E402  cotes lues dans le monde, comme le robot

VITESSE = 0.10       # m/s, vitesse par défaut de robot_sim
TOLERANCE = 0.03     # m, tolérance d'alignement par défaut de robot_sim
ZONE = 1             # zone par défaut de robot_sim


class Uart:
    """Client de l'UART du robot ; garde les octets reçus avec leur heure d'arrivée."""

    def __init__(self):
        self.recus = []   # (heure, caractère)
        deadline = time.monotonic() + 30
        while True:
            try:
                self.sock = socket.create_connection(('127.0.0.1', PORT), timeout=2)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.5)
        self.ouvert = True
        threading.Thread(target=self._lire, daemon=True).start()

    def _lire(self):
        while self.ouvert:
            try:
                donnees = self.sock.recv(64)
            except socket.timeout:
                continue
            except OSError:
                break
            if not donnees:
                self.ouvert = False   # le robot a refusé ou fermé la connexion (déjà un client ?)
                break
            maintenant = time.monotonic()
            self.recus.extend((maintenant, chr(o)) for o in donnees)

    def envoyer(self, c):
        self.sock.sendall(c.encode('ascii'))

    def depuis(self, t):
        return ''.join(c for h, c in self.recus if h >= t)

    def fermer(self):
        self.ouvert = False
        self.sock.close()


class Robot(Node):
    def __init__(self):
        super().__init__('test_robot', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose = None
        self.stamp = None   # heure (temps simulé, s) de la dernière pose
        self.create_subscription(PoseStamped, '/sim/robot/pose', self._on_pose, qos_profile_sensor_data)

    def _on_pose(self, msg):
        self.pose = msg.pose.position
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def spin(self, duree=0.02):
        rclpy.spin_once(self, timeout_sec=duree)

    def y(self):
        return self.pose.y

    def temps(self):
        """Temps simulé (s)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def pendant(self, duree):
        fin = time.monotonic() + duree
        while time.monotonic() < fin:
            self.spin()


def aller_a(robot, uart, y_cible, timeout=60):
    """Déplace le robot jusqu'à y_cible puis l'arrête ('A'). Renvoie (arrêté à moins de 1 cm, heure de l'envoi
    du 'A' (time.monotonic), pour lire les octets reçus depuis l'arrêt)."""
    sens = 'G' if y_cible > robot.y() else 'D'
    uart.envoyer(sens)
    avance = VITESSE * 0.04   # anticipe la latence (pose à 50 Hz, commande à 20 Hz)
    arrive = attendre(lambda: (robot.y() >= y_cible - avance) if sens == 'G' else (robot.y() <= y_cible + avance),
                      timeout, spin=robot.spin)
    t_arret = time.monotonic()
    uart.envoyer('A')
    robot.pendant(0.5)
    return arrive and abs(robot.y() - y_cible) < 0.01, t_arret


def principal(etapes, robot, uart):
    arucos, butees, _ = lire_monde()
    etapes('pose du robot reçue (/sim/robot/pose)', attendre(lambda: robot.pose is not None, 20, spin=robot.spin))
    if robot.pose is None:
        return

    attendre(lambda: robot.temps() > 0, 10, spin=robot.spin)

    # 1. À l'arrêt au départ
    robot.pendant(1.0)   # robot tout juste relancé par reset_robot.sh
    t, ts = time.monotonic(), robot.temps()
    robot.pendant(3.0)
    recus, duree = uart.depuis(t), robot.temps() - ts
    print(f'OBSERVATION : temps simulé / temps réel = {duree / (time.monotonic() - t):.2f}', flush=True)
    etapes(f'à l\'arrêt : un octet toutes les 100 ms ({len(recus)} en {duree:.1f} s simulées, '
           f'{10 * duree:.0f} attendus)', abs(len(recus) - 10 * duree) <= 3)
    etapes(f'au départ, pas aligné : que des N ({set(recus)})', recus and set(recus) == {'N'})

    # 2. Déplacement vers la droite (loin des ArUco 2 et 3), puis arrêt
    uart.envoyer('D')
    robot.pendant(0.5)
    t, ts, y0 = time.monotonic(), robot.stamp, robot.y()
    robot.pendant(2.0)
    vitesse = (robot.y() - y0) / (robot.stamp - ts)
    etapes(f'D : vers -y à {vitesse:.3f} m/s ({-VITESSE} attendus)', abs(vitesse + VITESSE) < 0.01)
    etapes(f'rien envoyé en mouvement ({uart.depuis(t)!r})', uart.depuis(t) == '')
    uart.envoyer('A')
    robot.pendant(0.3)
    y_arret = robot.y()
    t = time.monotonic()
    robot.pendant(1.0)
    etapes(f'A : arrêté (bougé de {abs(robot.y() - y_arret) * 100:.1f} cm en 1 s)', abs(robot.y() - y_arret) < 0.005)
    etapes('A : envoie de nouveau', len(uart.depuis(t)) >= 8)

    # 3. Presque aligné
    y = arucos[3] - 2 * TOLERANCE
    ok, t = aller_a(robot, uart, y)
    etapes(f'arrêt à {2 * TOLERANCE * 100:.0f} cm de l\'ArUco 3', ok)
    robot.pendant(1.0)
    etapes(f'hors tolérance : N ({set(uart.depuis(t))})', set(uart.depuis(t)) == {'N'})

    # 4. Premier alignement, sur l'ArUco 3
    ok, t = aller_a(robot, uart, arucos[3])
    etapes('arrêt devant l\'ArUco 3', ok)
    robot.pendant(1.0)
    etapes(f'premier alignement (ArUco 3 avant le 2) : F ({set(uart.depuis(t))})', set(uart.depuis(t)) == {'F'})

    # 5. Second alignement, sur l'ArUco 2
    ok, t = aller_a(robot, uart, arucos[2])
    etapes('arrêt devant l\'ArUco 2', ok)
    robot.pendant(1.5)
    recus = uart.depuis(t)
    attendu = 'S' * NB_S + str(ZONE)
    etapes(f'second alignement : {NB_S} S puis la zone ({recus[:8]!r}..., {attendu!r}... attendu)',
           recus.startswith(attendu) and set(recus[NB_S:]) == {str(ZONE)})

    # 6. Butée
    uart.envoyer('D')
    arrive = attendre(lambda: robot.y() <= butees[0] + 0.01, 60, spin=robot.spin)
    robot.pendant(1.0)
    y_butee = robot.y()
    t = time.monotonic()
    robot.pendant(1.0)
    etapes(f'D prolongé : arrêt seul en butée (y = {y_butee:.3f}, butée {butees[0]:.3f})',
           arrive and abs(robot.y() - y_butee) < 0.005 and abs(y_butee - butees[0]) < 0.02)
    etapes(f'en butée, alignements faits : la zone ({set(uart.depuis(t))})', set(uart.depuis(t)) == {str(ZONE)})

    # 7. Zone changée par paramètre
    etapes('paramètre zone à 3', ros2('param', 'set', '/robot_sim', 'zone', '3'))
    robot.pendant(0.5)
    t = time.monotonic()
    robot.pendant(1.0)
    etapes(f'nouvelle zone : 3 ({set(uart.depuis(t))})', set(uart.depuis(t)) == {'3'})
    etapes('connexion UART restée ouverte', uart.ouvert)


def main():
    etapes = Etapes('Test robot sol')
    rclpy.init()
    robot = Robot()
    try:
        uart = Uart()
    except OSError as e:
        etapes(f'connexion à l\'UART du robot (port {PORT}) : {e}', False)
        return etapes.fin()
    try:
        time.sleep(0.5)
        if not etapes('UART acceptée (pas d\'autre client, faux ESP32 arrêté)', uart.ouvert):
            return etapes.fin()
        principal(etapes, robot, uart)
    finally:
        try:
            uart.envoyer('A')
        except OSError:
            pass
        uart.fermer()
        robot.destroy_node()
        rclpy.try_shutdown()
    return etapes.fin()


if __name__ == '__main__':
    sys.exit(main())
