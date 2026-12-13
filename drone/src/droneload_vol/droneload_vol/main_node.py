"""Nœud principal du drone : lit le mode demandé (depuis le dashboard, via mqtt_server) et fait
avancer la mission correspondante d'un pas à chaque tick (20 Hz).

Modes : attente, takeoff, land, epreuve1, epreuve2, deplacement, releve, centrer_aruco, largage. À chaque
demande de mode, même identique au mode en cours, la mission est réinitialisée : une 2e demande de décollage
ou d'atterrissage repart du début. Les modes qui ne pilotent pas le drone (attente, epreuve1) le tiennent en
stationnaire. /hook/cmd n'est publié que par main_node : epreuve1, ou une mission qui met ouvrir_crochet à vrai
(largage).

Missions : table self.missions (mode -> objet). Une mission standard a reset(), state et run(drone, now) ;
pour en ajouter une : l'écrire dans missions/, puis une ligne dans self.missions (rien d'autre à brancher).

Carte : self.carte (carte_client.py) donne aux missions la carte (get, liste), l'ajout de points
(ajouter) et ce que voit la caméra sol dans le repère map (arucos_vus, images_vues, enregistrer_vus).
Mission releve : enregistre tout ce qui est vu, en stationnaire ou vers un point envoyé pendant le relevé.

Obstacles : /obstacles/scan (sensor_msgs/LaserScan, repère du drone) -> self.obstacles (outils/obstacles.py),
utilisé par Trajet si le paramètre obstacles est vrai (faux par défaut : aucun capteur ne le publie encore).

/position/fiable (std_msgs/Bool, chaque tick) : même critère que la pause des missions, lu par le nœud carte.

Perte de position : une mission qui en a besoin (besoin_position = True, ex. deplacement) n'est pas
appelée tant que drone.get_position() est None ; le drone reste en stationnaire (au flux optique) et l'état est
<mode>:POSITION_PERDUE. Position revenue avant delai_position : la mission reprend où elle était. Au-delà :
<mode>:ABANDON, stationnaire jusqu'à une nouvelle demande de mode ou la reprise en main par le pilote.
"""
import math

import rclpy
from geometry_msgs.msg import Point
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from vision_msgs.msg import Detection2DArray

from .carte_client import CarteClient, declarer_parametres
from .mavros import MavrosDrone
from .missions import (Atterrissage, CentrerAruco, Decollage, Deplacement, Epreuve1, Largage, Releve,
                       run_epreuve2)
from .outils import Centrer, Hauteur, Obstacles, Trajet

MODES_SANS_MISSION = ('attente', 'epreuve2')   # modes traités directement par _step
# Modes que la reprise en main par le pilote n'arrête pas : takeoff passe lui-même en GUIDED, land en LAND
MODES_SANS_REPRISE = ('attente', 'takeoff', 'land')
DETECTIONS_MAX_AGE = 0.5   # s : au-delà, les détections sont considérées comme perdues

# Dernière valeur conservée pour un nœud qui (re)démarre après la commande
LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class MainNode(Node):
    def __init__(self):
        super().__init__('main_node')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('takeoff_altitude', 1.0)
        self.declare_parameter('hauteur_largage', 0.75)   # m au-dessus du départ (EKF), mission largage
        self.declare_parameter('image_width', 640)
        self.declare_parameter('ekf_origin', [45.7838, 4.8722, 170.0])
        self.declare_parameter('delai_source', 1.0)     # s : position UWB plus vieille = position non fiable
        self.declare_parameter('delai_recalage', 3.0)   # s après le retour de l'UWB avant de juger la position fiable
        self.declare_parameter('delai_position', 30.0)  # s de perte de position avant d'abandonner la mission
        self.declare_parameter('vitesse_max', 0.5)      # m/s, missions deplacement, centrer_aruco et releve (modifiable en vol)
        self.declare_parameter('precision', 0.1)        # m, missions deplacement et releve
        self.declare_parameter('crochet_position', [0.0, 0.0])   # m, repère du drone (avant, gauche) : point centré par l'outil Centrer
        self.declare_parameter('vitesse_detection', 0.5)   # m/s, plafond des missions qui détectent en avançant (releve)

        self.declare_parameter('source_hauteur', 'lidar')   # capteur de hauteur de l'EKF au démarrage : lidar ou baro
        self.declare_parameter('hauteur_min', 0.5)      # m au-dessus du départ
        self.declare_parameter('hauteur_max', 2.0)      # m au-dessus du départ
        self.declare_parameter('retard_camera_avant', 0.0)   # s entre la prise de l'image et sa réception
        self.declare_parameter('obstacles', False)      # évitement des obstacles (/obstacles/scan) ; pas encore de capteur
      
        log = self.get_logger()
        source = self.get_parameter('source_hauteur').value
        if source not in ('lidar', 'baro'):
            log.error(f'source_hauteur inconnue : {source}, lidar utilisé')
            source = 'lidar'
        bornes = (self.get_parameter('hauteur_min').value, self.get_parameter('hauteur_max').value)
        self.drone = MavrosDrone(self, tuple(self.get_parameter('ekf_origin').value),
                                 self.get_parameter('delai_source').value,
                                 self.get_parameter('delai_recalage').value, source,
                                 self.get_parameter('retard_camera_avant').value)
        self.delai_position = self.get_parameter('delai_position').value
        self.perte_position = None   # heure du début de la perte de position (mission en pause)
        self.abandon = False
        declarer_parametres(self)
        self.carte = CarteClient(self, self.drone)
        # Évitement des obstacles (couches 1 et 3), partagé par les missions qui se déplacent
        self.obstacles = Obstacles(log, self.get_parameter('obstacles').value, self.carte)
        if self.obstacles.actif:
            log.info('Évitement des obstacles actif (/obstacles/scan)')
        self.deplacement = Deplacement(log, self.get_parameter('vitesse_max').value,
                                       self.get_parameter('precision').value, Hauteur(log, *bornes),
                                       self.obstacles)
        self.releve = Releve(log, self.carte, self.get_parameter('vitesse_max').value,
                             self.get_parameter('precision').value,
                             self.get_parameter('vitesse_detection').value, Hauteur(log, *bornes),
                             self.obstacles)
        self.centrer_aruco = CentrerAruco(log, self.carte, tuple(self.get_parameter('crochet_position').value),
                               self.get_parameter('vitesse_max').value, Hauteur(log, *bornes), self.obstacles)
        self.decollage = Decollage(log, self.get_parameter('takeoff_altitude').value)
        self.atterrissage = Atterrissage(log)
        self.epreuve1 = Epreuve1(log)
        crochet_pos = tuple(self.get_parameter('crochet_position').value)
        v_max = self.get_parameter('vitesse_max').value
        prec = self.get_parameter('precision').value
        centrer_largage = Centrer(log, camera='sol', point_drone=crochet_pos)
        trajet_largage = Trajet(log, v_max, prec, obstacles=self.obstacles)
        self.largage = Largage(log, Hauteur(log, *bornes), carte=self.carte,
                       centrer=centrer_largage, trajet=trajet_largage,
                       hauteur_largage=self.get_parameter('hauteur_largage').value,
                       hauteur_remontee=self.get_parameter('takeoff_altitude').value)
        self.image_width = self.get_parameter('image_width').value
        # Mode -> mission. Une nouvelle mission s'ajoute ici : reset() à chaque demande de mode, pause et
        # abandon automatiques si besoin_position, run(drone, now) à chaque tick, state publié
        self.missions = {
            'takeoff': self.decollage,
            'land': self.atterrissage,
            'epreuve1': self.epreuve1,
            'largage': self.largage,
            'deplacement': self.deplacement,
            'releve': self.releve,
            'centrer_aruco': self.centrer_aruco,
        }
        self.modes = MODES_SANS_MISSION + tuple(self.missions)

        self.mode = 'attente'
        self.guided_vu = False       # autopilote vu en GUIDED depuis la dernière demande de mode
        self.target_class = None
        self.detections = []
        self.detections_time = 0.0
        self.published_state = None

        self.create_subscription(String, '/mission/mode', self._on_mode, LATCHED)
        self.create_subscription(String, '/mission/target_class', self._on_target_class, LATCHED)
        self.create_subscription(Point, '/mission/target_point', self._on_target_point, LATCHED)
        # Capteur de hauteur par défaut, jusqu'au redémarrage (désarmé seulement)
        self.create_subscription(String, '/hauteur/source_defaut', self._on_source_defaut, 10)
        self.create_subscription(Detection2DArray, '/detections', self._on_detections,
                                 qos_profile_sensor_data)
        # Balayage horizontal des obstacles (repère du drone : x avant, y gauche), futur capteur de profondeur
        self.create_subscription(LaserScan, '/obstacles/scan', self._on_scan, qos_profile_sensor_data)
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.hook_pub = self.create_publisher(Bool, '/hook/cmd', 10)
        # Position jugée fiable (get_position non None), à chaque tick : le nœud carte refuse tout point
        # enregistré sans (y compris par des nœuds hors de main_node, ex. caméra avant)
        self.fiable_pub = self.create_publisher(Bool, '/position/fiable', 10)

        # Hauteur jugée fiable (NaN sinon) et capteur utilisé par l'EKF (vide si inconnu) : télémétrie
        self.hauteur_pub = self.create_publisher(Float32, '/hauteur/ekf', 10)
        self.source_pub = self.create_publisher(String, '/hauteur/source', 10)

        self.add_on_set_parameters_callback(self._on_parametres)
        self.create_timer(1.0 / self.get_parameter('rate').value, self._tick)
        log.info('Nœud principal prêt, mode attente')

    def _on_mode(self, msg):
        if msg.data not in self.modes:
            self.get_logger().warning(f'Mode inconnu ignoré : {msg.data}')
            return
        # Une demande du mode en cours le relance aussi (ex. nouveau décollage après un ECHEC)
        relance = msg.data == self.mode
        self.mode = msg.data
        for mission in self.missions.values():
            mission.reset()
        self.drone.source_par_defaut(nouvelle_mission=True)
        self.perte_position = None
        self.abandon = False
        self.guided_vu = False
        # Arrête tout de suite la consigne de vitesse du mode précédent (ArduPilot la garde sinon
        # jusqu'à GUID_TIMEOUT). Pas en takeoff : une consigne de vitesse interrompt la montée GUIDED
        if self.mode != 'takeoff':
            self._hover()
        self.get_logger().info(f'Mode : {self.mode}' + (' (relancé)' if relance else ''))

    def _on_target_class(self, msg):
        self.target_class = msg.data
        self.epreuve1.reset()
        self.centrer_aruco.set_classe(msg.data)   # identifiant d'ArUco (mode centrer_aruco) ; ignoré s'il n'est pas numérique
        self.largage.classe_cible = msg.data

    def _on_target_point(self, msg):
        z = msg.z if msg.z > 0 else None   # 0 : hauteur actuelle gardée
        self.deplacement.set_point(msg.x, msg.y, z)
        self.get_logger().info(f'Point visé : ({msg.x:.2f}, {msg.y:.2f})' + (f' à {z:.2f} m' if z else ''))
        if self.mode == 'deplacement':
            self.deplacement.reset()
        elif self.mode == 'releve':   # point envoyé pendant le relevé seulement (Releve.reset l'oublie)
            self.releve.set_point(msg.x, msg.y, z)

    def _on_source_defaut(self, msg):
        if self.drone.set_source_defaut(msg.data):
            self.get_logger().info(f'Capteur de hauteur par défaut : {msg.data} (jusqu\'au redémarrage)')
        else:
            self.get_logger().warning(f'Capteur de hauteur refusé (drone armé ou nom inconnu) : {msg.data}')

    def _position_ok(self, now):
        """Pause ou abandon d'une mission qui a besoin de la position ; vrai si elle peut avancer."""
        if self.abandon:
            self._hover()
            return False
        if self.drone.get_position() is not None:
            if self.perte_position is not None:
                self.get_logger().info(f'Position revenue après {now - self.perte_position:.1f} s : reprise de la mission')
                self.perte_position = None
            return True
        self._hover()
        if self.perte_position is None:
            self.perte_position = now
            self.get_logger().warning(f'Position perdue : stationnaire, reprise automatique si elle revient '
                                      f'dans {self.delai_position:.0f} s')
        elif now - self.perte_position > self.delai_position:
            self.abandon = True
            self.get_logger().error(f'Position perdue depuis {self.delai_position:.0f} s : mission abandonnée, '
                                    'stationnaire, reprendre la main à la radio')
        return False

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

    def _on_scan(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        angles, distances = [], []
        for i, d in enumerate(msg.ranges):
            angles.append(msg.angle_min + i * msg.angle_increment)
            distances.append(d if msg.range_min <= d <= msg.range_max else math.inf)
        self.obstacles.mettre_a_jour(angles, distances, now)

    def _hover(self):
        """Vol stationnaire, seulement si le drone vole sous notre contrôle (armé en GUIDED)."""
        self.drone.hover()

    def _on_parametres(self, parametres):
        """vitesse_max modifiable en vol (ros2 param set /main_node vitesse_max 1.0) : missions deplacement, centrer_aruco, releve
        (plafonnée à vitesse_detection)."""
        for p in parametres:
            if p.name == 'vitesse_max':
                if not isinstance(p.value, (int, float)) or p.value <= 0:
                    return SetParametersResult(successful=False, reason='vitesse_max > 0 en m/s')
                self.deplacement.vitesse_max = float(p.value)
                self.releve.set_vitesse_max(float(p.value))
                self.centrer_aruco.trajet.vitesse_max = float(p.value)
                self.get_logger().info(f'Vitesse maximale des déplacements : {p.value:.2f} m/s'
                                       + (f' (relevé : {self.releve.vitesse_detection:.2f} m/s au plus)'
                                          if p.value > self.releve.vitesse_detection else ''))
        return SetParametersResult(successful=True)

    def _reprise_pilote(self):
        """Vrai si le pilote a repris la main à la radio (autopilote sorti de GUIDED, drone armé) pendant une
        mission : main_node passe en attente, et la mission ne repart pas seule au retour en GUIDED."""
        if self.drone.mode == 'GUIDED':
            self.guided_vu = True
            return False
        if not (self.guided_vu and self.drone.armed and self.mode not in MODES_SANS_REPRISE):
            return False
        self.get_logger().warning(f'Reprise en main par le pilote (mode {self.drone.mode}) : mission {self.mode} '
                                  'arrêtée, mode attente')
        self.mode = 'attente'
        self.guided_vu = False
        for mission in self.missions.values():
            mission.reset()
        self.drone.source_par_defaut(nouvelle_mission=False)
        return True

    def _tick(self):
        # Une erreur dans une mission ne doit pas tuer le nœud : le drone reste en stationnaire
        try:
            self.fiable_pub.publish(Bool(data=self.drone.get_position() is not None))
            hauteur = self.drone.get_hauteur()
            self.hauteur_pub.publish(Float32(data=float('nan') if hauteur is None else float(hauteur)))
            self.source_pub.publish(String(data=self.drone.source_hauteur or ''))
            self._step()
        except Exception as e:
            self.get_logger().error(f'Erreur dans la mission {self.mode} : {e!r}, stationnaire',
                                    throttle_duration_sec=1.0)
            self.drone.source_par_defaut(nouvelle_mission=False)
            self._hover()

    def _step(self):
        now = self.get_clock().now().nanoseconds / 1e9
        drone = self.drone

        self._reprise_pilote()
        mission = self.missions.get(self.mode)
        if mission is not None and getattr(mission, 'besoin_position', False) and not self._position_ok(now):
            # Mission en pause (stationnaire) ou abandonnée : pas appelée
            state = 'ABANDON' if self.abandon else 'POSITION_PERDUE'
        elif self.mode == 'epreuve1':
            self._hover()
            if self.target_class and self.epreuve1.run(now):
                self.get_logger().info(f'Cible trouvée : {self.target_class}, ouverture du crochet')
                self.hook_pub.publish(Bool(data=True))
            state = self.epreuve1.state if self.target_class else 'SANS_CIBLE'
        elif mission is not None:
            mission.run(drone, now)
            if getattr(mission, 'ouvrir_crochet', False):   # demande de la mission (largage) : seul main_node publie
                mission.ouvrir_crochet = False
                self.get_logger().info(f'Mission {self.mode} : ouverture du crochet')
                self.hook_pub.publish(Bool(data=True))
            state = mission.state
        elif self.mode == 'epreuve2':
            fresh = now - self.detections_time < DETECTIONS_MAX_AGE
            run_epreuve2(drone, self.detections if fresh else [], self.image_width)
            state = 'SUIVI'
        else:
            self._hover()
            state = 'ATTENTE'

        full_state = f'{self.mode}:{state}'
        if full_state != self.published_state:
            self.published_state = full_state
            if state in ('ECHEC', 'ABANDON'):   # mission arrêtée avant d'avoir rendu le capteur de hauteur
                drone.source_par_defaut(nouvelle_mission=False)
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
