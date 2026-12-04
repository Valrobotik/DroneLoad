"""Nœud principal du drone : lit le mode demandé (depuis le dashboard, via mqtt_server) et fait
avancer la mission correspondante d'un pas à chaque tick (20 Hz).

Modes : attente, takeoff, land, epreuve1, epreuve2, manuel (croix de la station sol), find_window et
cross_window. À chaque demande de mode, même identique au mode en cours, la mission est réinitialisée :
une 2e demande de décollage ou d'atterrissage repart du début. Les modes qui ne pilotent pas le drone
(attente, epreuve1, find_window et cross_window tant qu'ils ne sont pas écrits) le tiennent en stationnaire.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection2DArray

from .mavros import MavrosDrone
from .missions import Atterrissage, Decollage, Epreuve1, run_epreuve2

MODES = ('attente', 'takeoff', 'land', 'epreuve1', 'epreuve2', 'manuel', 'find_window', 'cross_window')
# Missions de fenêtre pas encore écrites : le mode est accepté, le drone reste en stationnaire
MODES_A_FAIRE = ('find_window', 'cross_window')
DETECTIONS_MAX_AGE = 0.5   # s : au-delà, les détections sont considérées comme perdues
# Mode manuel (croix de la station sol) : vitesse plafonnée, arrêt si les commandes cessent
# (bouton relâché, liaison perdue)
MANUEL_VITESSE_MAX = 0.5   # m/s
MANUEL_LACET_MAX = 0.6     # rad/s (environ 35°/s)
MANUEL_DELAI = 0.5         # s sans /mission/velocity : stationnaire

# Dernière valeur conservée pour un nœud qui (re)démarre après la commande
LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class MainNode(Node):
    def __init__(self):
        super().__init__('main_node')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('takeoff_altitude', 1.0)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('ekf_origin', [45.7838, 4.8722, 170.0])

        log = self.get_logger()
        self.drone = MavrosDrone(self, tuple(self.get_parameter('ekf_origin').value))
        self.decollage = Decollage(log, self.get_parameter('takeoff_altitude').value)
        self.atterrissage = Atterrissage(log)
        self.epreuve1 = Epreuve1(log)
        self.image_width = self.get_parameter('image_width').value

        self.mode = 'attente'
        self.target_class = None
        self.detections = []
        self.detections_time = 0.0
        self.published_state = None
        self.manuel_vitesse = (0.0, 0.0, 0.0)   # dernière consigne de la croix (vx, vy m/s ; lacet rad/s)
        self.manuel_time = 0.0

        self.create_subscription(String, '/mission/mode', self._on_mode, LATCHED)
        self.create_subscription(String, '/mission/target_class', self._on_target_class, LATCHED)
        self.create_subscription(Detection2DArray, '/detections', self._on_detections,
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, '/mission/velocity', self._on_velocity, 10)
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.hook_pub = self.create_publisher(Bool, '/hook/cmd', 10)

        self.create_timer(1.0 / self.get_parameter('rate').value, self._tick)
        log.info('Nœud principal prêt, mode attente')

    def _on_mode(self, msg):
        if msg.data not in MODES:
            self.get_logger().warning(f'Mode inconnu ignoré : {msg.data}')
            return
        # Une demande du mode en cours le relance aussi (ex. nouveau décollage après un ECHEC)
        relance = msg.data == self.mode
        self.mode = msg.data
        for mission in (self.decollage, self.atterrissage, self.epreuve1):
            mission.reset()
        self.manuel_time = 0.0   # une consigne d'avant le changement de mode ne s'applique jamais
        # Arrête tout de suite la consigne de vitesse du mode précédent (ArduPilot la garde sinon
        # jusqu'à GUID_TIMEOUT). Pas en takeoff : une consigne de vitesse interrompt la montée GUIDED
        if self.mode != 'takeoff':
            self._hover()
        self.get_logger().info(f'Mode : {self.mode}' + (' (relancé)' if relance else ''))

    def _on_velocity(self, msg):
        if self.mode != 'manuel':
            return
        clamp = lambda v, limite: max(-limite, min(limite, v))
        self.manuel_vitesse = (clamp(msg.linear.x, MANUEL_VITESSE_MAX), clamp(msg.linear.y, MANUEL_VITESSE_MAX),
                               clamp(msg.angular.z, MANUEL_LACET_MAX))
        self.manuel_time = self.get_clock().now().nanoseconds / 1e9

    def _on_target_class(self, msg):
        self.target_class = msg.data
        self.epreuve1.reset()

    def _on_detections(self, msg):
        self.detections_time = self.get_clock().now().nanoseconds / 1e9
        self.detections = []
        for det in msg.detections:
            if not det.results:
                continue
            hyp = det.results[0].hypothesis
            cx, cy = det.bbox.center.position.x, det.bbox.center.position.y
            w, h = det.bbox.size_x, det.bbox.size_y
            self.detections.append({'class': hyp.class_id, 'conf': hyp.score,
                                    'box': (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)})
        if self.mode == 'epreuve1' and self.target_class:
            self.epreuve1.add_frame({d['class'] for d in self.detections}, self.target_class)

    def _hover(self):
        """Vol stationnaire, seulement si le drone vole sous notre contrôle."""
        if self.drone.armed and self.drone.mode == 'GUIDED':
            self.drone.send_velocity_body(0, 0, 0, 0)

    def _manuel(self, now):
        """Un tick du mode manuel : la consigne de la croix si elle est récente, sinon stationnaire."""
        if not (self.drone.armed and self.drone.mode == 'GUIDED'):
            return 'SANS_GUIDED'   # pilote aux commandes ou drone posé : rien n'est envoyé
        vx, vy, yaw_rate = self.manuel_vitesse
        if now - self.manuel_time > MANUEL_DELAI or (vx, vy, yaw_rate) == (0.0, 0.0, 0.0):
            self._hover()
            return 'ARRET'
        self.drone.send_velocity_body(vx, vy, 0, yaw_rate)
        return 'DEPLACEMENT'

    def _tick(self):
        # Une erreur dans une mission ne doit pas tuer le nœud : le drone reste en stationnaire
        try:
            self._step()
        except Exception as e:
            self.get_logger().error(f'Erreur dans la mission {self.mode} : {e!r}, stationnaire',
                                    throttle_duration_sec=1.0)
            self._hover()

    def _step(self):
        now = self.get_clock().now().nanoseconds / 1e9
        drone = self.drone

        if self.mode == 'takeoff':
            self.decollage.run(drone, now)
            state = self.decollage.state
        elif self.mode == 'land':
            self.atterrissage.run(drone, now)
            state = self.atterrissage.state
        elif self.mode == 'epreuve1':
            self._hover()
            if self.target_class and self.epreuve1.run(now):
                self.get_logger().info(f'Cible trouvée : {self.target_class}, ouverture du crochet')
                self.hook_pub.publish(Bool(data=True))
            state = self.epreuve1.state if self.target_class else 'SANS_CIBLE'
        elif self.mode == 'epreuve2':
            fresh = now - self.detections_time < DETECTIONS_MAX_AGE
            run_epreuve2(drone, self.detections if fresh else [], self.image_width)
            state = 'SUIVI'
        elif self.mode == 'manuel':
            state = self._manuel(now)
        elif self.mode in MODES_A_FAIRE:
            self._hover()
            state = 'NON_IMPLEMENTE'
        else:
            self._hover()
            state = 'ATTENTE'

        full_state = f'{self.mode}:{state}'
        if full_state != self.published_state:
            self.published_state = full_state
            self.state_pub.publish(String(data=full_state))


def main():
    rclpy.init()
    node = MainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
