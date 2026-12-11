"""Interface vers l'autopilote (ArduPilot) via MAVROS : remplace l'ancien DroneController pymavlink.

GUIDED ne s'obtient que par la radio (FLTMODE_GCSBLOCK de pixhawk.param) : la Pi n'y passe jamais
elle-même. Elle ne passe en LAND que depuis GUIDED (land()).

Aucune méthode ne bloque : les services MAVROS sont appelés en asynchrone et l'état du drone
(mode, armement, distance lidar) est mis à jour par les callbacks. Les missions appellent ces
méthodes à chaque tick et lisent le résultat aux ticks suivants.
"""
import math
import time
from collections import deque

from geographic_msgs.msg import GeoPointStamped
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from mavros_msgs.msg import GPSRAW, PositionTarget, RCIn, State, SysStatus
from mavros_msgs.srv import CommandBool, CommandLong, CommandTOL, MessageInterval, SetMode
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from .reperes import cap_quaternion

# Messages MAVLink demandés à l'autopilote (id, Hz) : ArduPilot ne les envoie pas tous par défaut
STREAMS = {
    173: 20.0,   # RANGEFINDER (lidar brut) -> /mavros/rangefinder/rangefinder
    1: 1.0,      # SYS_STATUS (batterie) -> /mavros/battery
    24: 1.0,     # GPS_RAW_INT (fix GPS ; jamais envoyé sans GPS configuré) -> /mavros/gpsstatus/gps1/raw
    32: 10.0,    # LOCAL_POSITION_NED (position EKF) -> /mavros/local_position/pose (get_position, carte, dashboard)
    65: 10.0,    # RC_CHANNELS (RC9 : jeu de sources choisi par le pilote) -> /mavros/rc/in
    31: 20.0,    # ATTITUDE_QUATERNION -> orientation de /mavros/local_position/pose et /mavros/imu/data
}
# Sans GPS_RAW_INT ce délai (s) après la demande des flux, l'autopilote n'a pas de GPS (config intérieure)
GPS_TIMEOUT = 3.0
# Sans mesure lidar depuis ce délai (s), les flux sont redemandés : un autopilote qui redémarre
# (SITL relancé, Pixhawk rebranchée) les oublie, parfois sans que MAVROS voie de déconnexion
STREAM_TIMEOUT = 1.0
# Âge maximal (s) d'une mesure lidar : au-delà, la hauteur est inconnue (None), jamais une valeur figée.
# Le lidar arrive à 20 Hz : 0,5 s = une dizaine de mesures manquées.
ALT_MAX_AGE = 0.5
# Plage valide du lidar (m), alignée sur RNGFND1_MIN / RNGFND1_MAX de config/ardupilot/pixhawk.param :
# hors plage (inf, nan, 0 quand le MTF-01 perd le sol), la hauteur est inconnue
LIDAR_MIN = 0.01
LIDAR_MAX = 8.0

# Position de l'EKF (/mavros/local_position/pose, 10 Hz) : au-delà de cet âge (s), position inconnue
POSE_MAX_AGE = 0.5
# GPS (ou Marvelmind branché à sa place sur GPS1) : position fiable avec un fix 3D reçu depuis moins de
# GPS_MAX_AGE s (GPS_RAW_INT demandé à 1 Hz)
GPS_FIX_MIN = 3
GPS_MAX_AGE = 3.0
# Source de position horizontale de l'EKF (EK3_SRC1_POSXY, jeu de sources 1) -> source surveillée
SOURCES_EKF = {6: 'uwb', 3: 'gps'}   # 6 ExternalNav (UWB, position_ext), 3 GPS ; autre (0) : flux seul

# Choix du capteur de hauteur de l'EKF (lidar ou baromètre), par jeux de sources (interieur.param, uwb.param) :
# jeu 1 = lidar, jeu 2 = baromètre, jeu 3 = baromètre sans UWB (secours du pilote, RC9 en haut)
MAV_CMD_SET_EKF_SOURCE_SET = 42007
PARAMS_SOURCES = ['EK3_SRC1_POSXY', 'EK3_SRC1_POSZ', 'EK3_SRC2_POSZ', 'EK3_SRC3_POSZ']
PARAM_LIDAR_SOL = 'RNGFND1_GNDCLR'     # m lus par le lidar drone posé
PARAM_DELAI = 2.0                      # s sans réponse : paramètres redemandés (MAVROS relancé entre-temps)
CAPTEURS = {1: 'baro', 2: 'lidar'}     # EK3_SRCn_POSZ -> capteur
JEUX = {'lidar': 1, 'baro': 2}         # capteur demandé par le code -> jeu
POSZ_ATTENDUS = {1: 2, 2: 1, 3: 1}     # jeu -> POSZ : autre configuration (extérieur), le code ne change rien
CANAL_RC9 = 8                          # indice de RC9 dans RCIn.channels
SOURCE_PERIODE = 1.0    # s entre deux demandes de changement de jeu, et attente maximale de la réponse
SOURCE_TOLERANCE = 0.5  # s pendant lesquelles la hauteur reste jugée fiable pendant un changement de jeu
RC_PREMIER_DELAI = 1.5  # s : à la première réception de la radio, la Pixhawk applique RC9 (vu en simu) ; on attend après
LIDAR_SAUT = 0.2        # m en LIDAR_SAUT_DUREE : objet sous le drone, retour au lidar refusé
LIDAR_SAUT_DUREE = 0.3  # s
LIDAR_STABLE = 1.0      # s de lidar valide et sans saut avant de revenir au lidar en vol
LIDAR_MUET = 0.5        # s sans mesure valide en vol : passage au baromètre (avec l'UWB seulement)
BARO_BIT = 8            # MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE (SYS_STATUS)
BARO_MAX_AGE = 3.0      # s : état du baromètre (SYS_STATUS à 1 Hz) plus vieux = inconnu
ZERO_POIDS = 0.1        # part de la nouvelle mesure dans le zéro de la hauteur, drone désarmé (10 Hz : ~1 s)
LIDAR_SOL = 0.10        # m : remplace RNGFND1_GNDCLR tant qu'il n'est pas lu, ou s'il est absurde
LIDAR_SOL_MAX = 0.5     # m : au-delà, absurde (en cm avant Copter 4.7)
HAUTEURS_DUREE = 1.0    # s de hauteurs gardées (hauteur_a)

# Masque de PositionTarget : seules les vitesses et la vitesse de lacet sont prises en compte
VELOCITY_ONLY = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
                 | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                 | PositionTarget.IGNORE_YAW)

# Numéros des modes d'ArduCopter (custom_mode de HEARTBEAT) -> noms de MAVROS
COPTER_MODES = {'0': 'STABILIZE', '2': 'ALT_HOLD', '4': 'GUIDED', '5': 'LOITER', '9': 'LAND',
                '16': 'POSHOLD', '22': 'FLOWHOLD'}


class MavrosDrone:
    def __init__(self, node, origin, delai_source=1.0, delai_recalage=3.0, source_hauteur='lidar',
                 retard_camera=0.0):
        """delai_source : âge maximal (s) de la position UWB envoyée à la Pixhawk (position_ext) pour que
        la position soit jugée fiable (get_position). delai_recalage : après le retour de la source, temps (s)
        laissé à l'EKF pour se recaler avant de juger la position de nouveau fiable.

        origin : (latitude, longitude, altitude) de l'origine EKF fictive. Sans GPS, ArduPilot
        en a besoin pour passer en GUIDED ; elle est envoyée tant que le drone n'est pas armé, et
        seulement si l'autopilote n'a aucun GPS configuré (GPS1_TYPE 0, config intérieure : pas de
        GPS_RAW_INT) : avec un GPS (config extérieure), même sans fix, l'origine vient
        du GPS et une origine fictive la fausserait."""
        self.node = node
        self.log = node.get_logger()
        self.origin = origin
        self.state = State()
        self.altitude = None          # distance lidar (m), None sans mesure valide
        self.gps = None               # GPS configuré sur l'autopilote ? None : pas encore su
        self._streams_requested = False
        self._range_time = 0.0          # time.monotonic() de la dernière mesure lidar
        self._streams_time = 0.0        # time.monotonic() de la dernière demande des flux
        self.delai_source = delai_source
        self.delai_recalage = delai_recalage
        self._source_perdue = False     # source absolue perdue pendant ce vol, pas encore recalée
        self._source_retour = None      # time.monotonic() du retour de la source (recalage en cours)
        self.connexions = 0             # (re)connexions de l'autopilote depuis le lancement (redémarrage possible)
        self._pose = None               # dernière /mavros/local_position/pose (PoseStamped)
        self._pose_time = 0.0
        self._uwb_time = 0.0            # dernière position UWB envoyée à la Pixhawk par position_ext
        self._gps_fix = 0
        self._gps_time = 0.0
        self.source = None              # source de position absolue figée à l'armement : uwb, gps, flux
        # Capteur de hauteur de l'EKF
        self.retard_camera = retard_camera
        self.source_defaut = source_hauteur   # drone.yaml, ou set_source_defaut (désarmé)
        self._source_voulue = source_hauteur
        self._lidar_bloque = False      # lidar perdu pendant cette mission : pas de retour avant la prochaine demande
        self._jeu = None                # jeu de sources actif dans la Pixhawk, None : inconnu
        self._envoi = None              # changement demandé : (jeu, time.monotonic()), None sans réponse attendue
        self._envoi_prochain = 0.0      # pas de demande avant cette heure
        self._tolerance = 0.0           # fin de la tolérance d'un changement de jeu
        self._tolerance_jeu = None      # jeu pour lequel cette tolérance a été accordée
        self._sources = None            # PARAMS_SOURCES lus par MAVROS, None tant qu'inconnus
        self._sources_ok = False        # jeux de la Pixhawk conformes à POSZ_ATTENDUS
        self._rc9 = None                # position de RC9 : 1 bas, 2 milieu, 3 haut ; None tant qu'inconnue
        self._lidar_time = 0.0          # dernière mesure lidar valide
        self._lidar_recent = deque()    # (heure, mesure) valides des LIDAR_SAUT_DUREE dernières secondes
        self._lidar_stable = None       # lidar valide et sans saut depuis cette heure
        self._baro_ok = False
        self._baro_time = 0.0
        self._zero = None               # hauteur EKF du sol au départ, suivie drone désarmé, figée armé
        self._hauteurs = deque()        # (heure du nœud en s, hauteur EKF)
        self._posxy = None              # EK3_SRC1_POSXY lu par MAVROS, None tant qu'inconnu
        self._params_demande = None     # heure de la demande de paramètres sans réponse, None sinon
        self.lidar_sol = LIDAR_SOL      # m lus par le lidar drone posé (RNGFND1_GNDCLR)

        node.create_subscription(State, '/mavros/state', self._on_state, 10)
        node.create_subscription(Range, '/mavros/rangefinder/rangefinder', self._on_range,
                                 qos_profile_sensor_data)
        node.create_subscription(GPSRAW, '/mavros/gpsstatus/gps1/raw', self._on_gps, qos_profile_sensor_data)
        node.create_subscription(PoseStamped, '/mavros/local_position/pose', self._on_pose, qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, '/mavros/vision_pose/pose_cov', self._on_uwb, 10)
        node.create_subscription(SysStatus, '/mavros/sys_status', self._on_sys_status, qos_profile_sensor_data)
        node.create_subscription(RCIn, '/mavros/rc/in', self._on_rc, qos_profile_sensor_data)
        self.setpoint_pub = node.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)
        self.origin_pub = node.create_publisher(GeoPointStamped, '/mavros/global_position/set_gp_origin', 10)

        self.set_mode_client = node.create_client(SetMode, '/mavros/set_mode')
        self.arming_client = node.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff_client = node.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.command_client = node.create_client(CommandLong, '/mavros/cmd/command')
        self.interval_client = node.create_client(MessageInterval, '/mavros/set_message_interval')
        self.param_client = node.create_client(GetParameters, '/mavros/param/get_parameters')

        node.create_timer(1.0, self._housekeeping)
        node.create_timer(0.1, self._gerer_source)

    # --- État ---
    @property
    def connected(self):
        return self.state.connected

    @property
    def armed(self):
        return self.state.armed

    @property
    def mode(self):
        """Mode de l'autopilote, avec le nom ArduCopter même quand MAVROS ne l'a pas : il écrit CMODE(<n>)
        tant qu'il ne connaît pas le type d'autopilote (~10 s après une (re)connexion) et toujours pour
        les modes qu'il ignore (FlowHold = CMODE(22)). Sans ce nom, GUIDED passerait pour un autre mode
        pendant ces 10 s (LAND refusé, décollage en attente)."""
        mode = self.state.mode
        if mode.startswith('CMODE(') and mode.endswith(')'):
            return COPTER_MODES.get(mode[6:-1], mode)
        return mode

    def get_current_alt_brute(self):
        """Distance lidar (m), ou None sans mesure valide récente (moins de ALT_MAX_AGE).

        None veut dire « hauteur inconnue » : la mission attend ou s'arrête, elle ne devine pas.
        """
        if self.altitude is None or time.monotonic() - self._range_time > ALT_MAX_AGE:
            self.log.warning('Hauteur lidar indisponible (pas de mesure valide récente)',
                             throttle_duration_sec=1.0)
            return None
        return self.altitude

    def get_hauteur(self):
        """Hauteur de l'EKF (m au-dessus du départ), ou None si elle n'est pas fiable : position EKF vieille,
        capteur utilisé par l'EKF (lidar ou baromètre) inconnu, muet ou en mauvais état.

        Ne voit pas : un objet sous le drone (lidar), un baromètre faux mais annoncé en bon état.
        """
        now = time.monotonic()
        if self._pose is None or self._zero is None or now - self._pose_time > POSE_MAX_AGE:
            return None
        if now >= self._tolerance:   # sinon : changement de jeu en cours ou tout juste fait
            if self._envoi is not None:
                return None
            capteur = self.source_hauteur
            if capteur == 'lidar':
                if now - self._lidar_time > ALT_MAX_AGE:
                    return None
            elif capteur == 'baro':
                if not self._baro_ok or now - self._baro_time > BARO_MAX_AGE:
                    return None
            else:
                return None
        return self._pose.pose.position.z - self._zero

    def hauteur_a(self, t):
        """Hauteur de l'EKF à l'instant t (s, horloge du nœud), None hors de la dernière seconde. Vidé à chaque
        changement de capteur : les deux hauteurs ne sont pas comparables."""
        avant = None
        for h, z in self._hauteurs:
            if h >= t:
                if avant is None:
                    return z if h == t else None
                if h - avant[0] > POSE_MAX_AGE:
                    return None
                return avant[1] + (z - avant[1]) * (t - avant[0]) / (h - avant[0])
            avant = (h, z)
        # t plus récent que la dernière hauteur (reçue à 10 Hz)
        return avant[1] if avant is not None and t - avant[0] <= POSE_MAX_AGE else None

    def hauteur_image(self, reception):
        """Hauteur de l'EKF quand l'image reçue à l'instant reception (s, horloge du nœud) a été prise."""
        return self.hauteur_a(reception - self.retard_camera)

    # --- Capteur de hauteur ---
    @property
    def source_hauteur(self):
        """Capteur de hauteur utilisé par l'EKF : 'lidar', 'baro', ou None s'il n'est pas connu."""
        if self._sources is None:
            return None
        # Jeux non gérés par le code (config extérieure) : seul RC9 les change
        jeu = self._jeu if self._sources_ok else (self._rc9 or 1)
        return CAPTEURS.get(self._sources.get(f'EK3_SRC{jeu}_POSZ')) if jeu else None

    @property
    def pilote_source(self):
        """Le pilote a choisi le jeu (RC9 pas en bas) : le code n'envoie plus aucun changement."""
        return self._rc9 in (2, 3)

    def set_source_hauteur(self, capteur):
        """Demande 'lidar' ou 'baro' (sans attente) ; actif quand source_hauteur vaut capteur. Faux si refusé :
        pilote sur RC9, jeux non gérés, ou lidar perdu pendant cette mission."""
        if capteur not in JEUX or self.pilote_source or not self._sources_ok:
            return False
        if capteur == 'lidar' and self._lidar_bloque:
            return False
        self._source_voulue = capteur
        return True

    def source_par_defaut(self, nouvelle_mission):
        """Capteur de drone.yaml redemandé. nouvelle_mission : demande de mode, seul cas où un lidar perdu en
        vol peut être repris."""
        if nouvelle_mission:
            self._lidar_bloque = False
        if not self._lidar_bloque:
            self._source_voulue = self.source_defaut

    def set_source_defaut(self, capteur):
        """Capteur par défaut jusqu'au redémarrage (drone désarmé seulement)."""
        if capteur not in JEUX or self.armed:
            return False
        self.source_defaut = capteur
        self.source_par_defaut(True)
        return True

    def confirmer_source(self):
        """Renvoie le capteur voulu juste avant d'armer : la première réception de la radio le remet au jeu 1."""
        if self.pilote_source:
            self.log.warning('RC9 pas en bas avant le décollage : jeu de sources laissé au pilote')
        elif self._sources_ok and self._envoi is None:
            self._jeu = None
            self._envoi_prochain = 0.0
            self._gerer_source()

    def get_pose(self, age_max=POSE_MAX_AGE):
        """((x, y, z), (qx, qy, qz, qw)) de l'EKF (repère map, ENU), ou None si plus vieille que age_max.
        Ne juge pas la fiabilité (voir get_position)."""
        if self._pose is None or time.monotonic() - self._pose_time > age_max:
            return None
        p, o = self._pose.pose.position, self._pose.pose.orientation
        return (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)

    def get_cap(self, age_max=POSE_MAX_AGE):
        """Cap de l'EKF en rad (ENU : 0 = axe x de la carte, positif vers la gauche), ou None si la pose est
        plus vieille que age_max."""
        pose = self.get_pose(age_max)
        return None if pose is None else cap_quaternion(pose[1])

    @property
    def source_ekf(self):
        """Source de position de l'EKF d'après EK3_SRC1_POSXY : uwb, gps, flux ; None tant que pas lu."""
        return None if self._posxy is None else SOURCES_EKF.get(self._posxy, 'flux')

    def get_position(self):
        """Position (x, y) de l'EKF en m (repère map de MAVROS, ENU), ou None si elle n'est pas fiable :
        position EKF absente depuis POSE_MAX_AGE, ou source absolue présente à l'armement (UWB, GPS)
        qui s'est tue, ou revenue depuis moins de delai_recalage (l'EKF se recale). Sans source absolue
        à l'armement (flux optique seul), la position est relative au départ et jugée fiable.

        None veut dire « position inconnue » : la mission attend ou s'arrête, elle ne devine pas.
        """
        now = time.monotonic()
        if self._pose is None or now - self._pose_time > POSE_MAX_AGE:
            return None
        if self.source is not None:
            if not self._source_ok(self.source, now):
                self._source_perdue, self._source_retour = True, None
                return None
            if self._source_perdue:
                if self._source_retour is None:
                    self._source_retour = now
                    self.log.info(f'Source de position ({self.source}) revenue : {self.delai_recalage:.0f} s '
                                  'de recalage de l\'EKF avant de la juger fiable')
                if now - self._source_retour < self.delai_recalage:
                    return None
                self._source_perdue, self._source_retour = False, None
        p = self._pose.pose.position
        return p.x, p.y

    def _source_actuelle(self, now):
        """Source de position utilisée par l'EKF : d'après EK3_SRC1_POSXY (l'UWB peut être envoyé sans que
        l'EKF s'en serve, VISO_TYPE 0 sans uwb.param). Paramètre pas encore lu : d'après ce qui arrive."""
        if self._posxy is not None:
            return SOURCES_EKF.get(self._posxy, 'flux')
        self.log.warning('Source de position de l\'EKF inconnue (EK3_SRC1_POSXY pas encore lu) : '
                         'déduite des mesures reçues')
        if self._source_ok('uwb', now):
            return 'uwb'
        if self._source_ok('gps', now):
            return 'gps'
        return 'flux'

    def _source_ok(self, source, now):
        if source == 'uwb':
            return now - self._uwb_time <= self.delai_source
        if source == 'gps':
            return self._gps_fix >= GPS_FIX_MIN and now - self._gps_time <= GPS_MAX_AGE
        return True

    # --- Commandes (non bloquantes) ---
    # Chaque commande renvoie True si la requête est partie (MAVROS prêt) ; la réponse de l'autopilote
    # arrive plus tard (refus journalisé par _check)
    def set_mode(self, mode):
        return self._call(self.set_mode_client, SetMode.Request(custom_mode=mode), f'mode {mode}')

    def arm(self):
        return self._call(self.arming_client, CommandBool.Request(value=True), 'armement')

    def disarm(self):
        return self._call(self.arming_client, CommandBool.Request(value=False), 'désarmement')

    def takeoff(self, altitude):
        """Monte de altitude (m) au-dessus du départ. Avec le lidar, la Pixhawk vise une distance lidar : on
        ajoute ce qu'il lit drone posé. Sans lidar, elle compte depuis le départ."""
        lidar = self.altitude is not None and time.monotonic() - self._range_time < ALT_MAX_AGE
        cible = altitude + (self.lidar_sol if lidar else 0.0)
        return self._call(self.takeoff_client, CommandTOL.Request(altitude=float(cible)),
                          f'décollage à {altitude} m ({cible:.2f} m demandés)')

    def land(self):
        """Mode LAND, seulement depuis GUIDED : dans un autre mode, le pilote a la main à la radio et la Pi
        ne la lui reprend pas. GUIDED lui-même ne s'obtient que par la radio (FLTMODE_GCSBLOCK)."""
        if self.mode != 'GUIDED':
            self.log.warning(f'LAND refusé : autopilote en {self.mode or "?"}, pas en GUIDED (pilote aux commandes)',
                             throttle_duration_sec=5.0)
            return False
        return self.set_mode('LAND')

    @property
    def guided(self):
        """Drone armé en GUIDED : seul cas où les consignes de vitesse sont envoyées."""
        return self.armed and self.mode == 'GUIDED'

    def hover(self):
        """Vol stationnaire (vitesse nulle), seulement si le drone vole sous notre contrôle."""
        self.send_velocity_body(0, 0, 0, 0)

    def send_velocity_local(self, vx, vy, vz, yaw_rate=None):
        """Vitesses dans le repère de l'EKF (map, ENU pour MAVROS : x, y, z vers le haut), en m/s ;
        yaw_rate en rad/s (ENU : positif vers la gauche, MAVROS le convertit), None : cap inchangé.
        Rien n'est envoyé hors GUIDED armé (pilote aux commandes, drone posé)."""
        if not self.guided:
            return
        msg = PositionTarget()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = VELOCITY_ONLY if yaw_rate is not None else VELOCITY_ONLY | PositionTarget.IGNORE_YAW_RATE
        msg.velocity.x, msg.velocity.y, msg.velocity.z = float(vx), float(vy), float(vz)
        if yaw_rate is not None:
            msg.yaw_rate = float(yaw_rate)
        self.setpoint_pub.publish(msg)

    def send_velocity_body(self, vx, vy, vz, yaw_rate):
        """Vitesses dans le repère du drone : vx vers l'avant, vy vers la droite, vz vers le bas
        (négatif pour monter), en m/s ; yaw_rate en rad/s. Rien n'est envoyé hors GUIDED armé."""
        if not self.guided:
            return
        msg = PositionTarget()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
        msg.type_mask = VELOCITY_ONLY
        msg.velocity.x, msg.velocity.y, msg.velocity.z = float(vx), float(vy), float(vz)
        msg.yaw_rate = float(yaw_rate)
        self.setpoint_pub.publish(msg)

    # --- Interne ---
    def _on_state(self, msg):
        if msg.connected != self.state.connected:
            self.log.info('Autopilote connecté' if msg.connected else 'Autopilote DÉCONNECTÉ')
            self._streams_requested = False
            self.gps = None
            self._oublier_sources()
            self._params_demande = None   # une demande faite avant n'aura peut-être jamais de réponse
            if msg.connected:
                self.connexions += 1
        if msg.armed and not self.state.armed:
            # Source de position figée pour tout le vol : sa perte rend la position non fiable
            self.source = self._source_actuelle(time.monotonic())
            self._source_perdue, self._source_retour = False, None
            noms = {'uwb': 'UWB', 'gps': 'GPS', 'flux': 'flux optique seul (relative au départ)'}
            self.log.info(f'Position : {noms[self.source]}')
        elif not msg.armed:
            self.source = None
        self.state = msg

    def _on_pose(self, msg):
        self._pose = msg
        self._pose_time = time.monotonic()
        h = self.node.get_clock().now().nanoseconds / 1e9
        self._suivre_zero(msg.pose.position.z)
        if self._zero is not None:
            self._hauteurs.append((h, msg.pose.position.z - self._zero))
        while self._hauteurs and not 0 <= h - self._hauteurs[0][0] <= HAUTEURS_DUREE:
            self._hauteurs.popleft()

    def _suivre_zero(self, z):
        """Le zéro de l'EKF bouge à chaque atterrissage (jusqu'à 1,5 m vu en simu) : celui de la hauteur est pris
        au sol, avant chaque armement."""
        if not self.connected:
            return
        if not self.armed:
            self._zero = z if self._zero is None else self._zero + ZERO_POIDS * (z - self._zero)
        elif self._zero is None and time.monotonic() - self._lidar_time < ALT_MAX_AGE and self.altitude is not None:
            self._zero = z - (self.altitude - self.lidar_sol)
            self.log.warning('Code lancé drone armé : zéro de la hauteur estimé au lidar')

    def _on_uwb(self, msg):
        self._uwb_time = time.monotonic()

    def _on_range(self, msg):
        # L'heure est mise à jour même pour une mesure invalide : le flux arrive, inutile de le redemander
        self._range_time = time.monotonic()
        if math.isfinite(msg.range) and LIDAR_MIN <= msg.range <= LIDAR_MAX:
            self.altitude = msg.range
            self._lidar_valide(self._range_time, msg.range)
        else:
            self.altitude = None
            self._lidar_stable = None
            self.log.warning(f'Mesure lidar hors plage ignorée : {msg.range}', throttle_duration_sec=1.0)

    def _on_gps(self, msg):
        # ArduPilot n'envoie GPS_RAW_INT qu'avec un GPS configuré : tout message veut dire « GPS présent »,
        # même fix_type 0 (envoyé au démarrage, avant que le GPS soit détecté)
        self._gps_fix = msg.fix_type
        self._gps_time = time.monotonic()
        if self.gps is not True:
            self.log.info(f'GPS présent (fix_type {msg.fix_type}) : pas d\'origine EKF fictive')
        self.gps = True

    def _housekeeping(self):
        """Toutes les secondes : demande les flux MAVLink et envoie l'origine EKF tant que nécessaire."""
        if not self.connected:
            return
        now = time.monotonic()
        if self._streams_requested and now - max(self._range_time, self._streams_time) > STREAM_TIMEOUT:
            self.log.warning('Plus de mesure lidar : flux MAVLink redemandés', throttle_duration_sec=10.0)
            self._streams_requested = False
            self.gps = None   # autopilote redémarré : sa config a pu changer
            if not self.armed:   # en vol, c'est le lidar qui s'est tu
                self._oublier_sources()
        if not self._streams_requested:
            self._streams_time = now   # laisse STREAM_TIMEOUT au flux pour arriver
            self._streams_requested = all([
                self._call(self.interval_client, MessageInterval.Request(message_id=msg_id, message_rate=rate),
                           f'flux MAVLink {msg_id}')
                for msg_id, rate in STREAMS.items()])
        # Origine fictive seulement si l'autopilote n'a aucun GPS : pas de GPS_RAW_INT GPS_TIMEOUT après
        # la demande des flux (ArduPilot ne l'envoie pas sans GPS configuré)
        if self.gps is None and self._streams_requested and now - self._streams_time > GPS_TIMEOUT:
            self.log.info('Pas de GPS_RAW_INT : autopilote sans GPS, origine EKF fictive')
            self.gps = False
        if (self._posxy is None and self.param_client.service_is_ready()
                and (self._params_demande is None or now - self._params_demande > PARAM_DELAI)):
            # Paramètres lus par MAVROS après la connexion : redemandés jusqu'à la réponse
            if self._params_demande is not None:
                self.log.warning('Paramètres de l\'EKF : pas de réponse valide de MAVROS, redemandés',
                                 throttle_duration_sec=30.0)
            self._params_demande = demande = now
            future = self.param_client.call_async(GetParameters.Request(names=PARAMS_SOURCES))
            future.add_done_callback(lambda f: self._on_posxy(f, demande))
            future = self.param_client.call_async(GetParameters.Request(names=[PARAM_LIDAR_SOL]))
            future.add_done_callback(self._on_lidar_sol)
        if not self.armed and self.gps is False:
            msg = GeoPointStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.position.latitude, msg.position.longitude, msg.position.altitude = self.origin
            self.origin_pub.publish(msg)

    def _on_lidar_sol(self, future):
        result = future.result() if future.exception() is None else None
        if result is None or not result.values or result.values[0].type != ParameterType.PARAMETER_DOUBLE:
            return
        valeur = result.values[0].double_value
        valide = 0.0 <= valeur <= LIDAR_SOL_MAX
        self.lidar_sol = valeur if valide else LIDAR_SOL
        if valide:
            self.log.info(f'Lidar drone posé : {valeur:.2f} m ({PARAM_LIDAR_SOL})')
        else:
            self.log.warning(f'{PARAM_LIDAR_SOL} = {valeur} m absurde : {LIDAR_SOL} m utilisé')

    def _on_posxy(self, future, demande):
        if self._params_demande != demande:
            return   # réponse trop tardive, ou autopilote reconnecté : redemandé depuis
        erreur = future.exception()
        result = future.result() if erreur is None else None
        if result is None or len(result.values) != len(PARAMS_SOURCES) \
                or any(v.type != ParameterType.PARAMETER_INTEGER for v in result.values):
            # Demande laissée en cours : _housekeeping la refait après PARAM_DELAI
            self.log.warning(f'Paramètres {", ".join(PARAMS_SOURCES)} illisibles par MAVROS'
                             + (f' ({erreur!r})' if erreur is not None else '')
                             + ' : source de position et capteur de hauteur inconnus, nouvel essai',
                             throttle_duration_sec=30.0)
            return
        self._params_demande = None
        self._sources = {nom: v.integer_value for nom, v in zip(PARAMS_SOURCES, result.values)}
        self._posxy = self._sources['EK3_SRC1_POSXY']
        self.log.info(f'Source de position de l\'EKF : EK3_SRC1_POSXY {self._posxy} '
                      f'({SOURCES_EKF.get(self._posxy, "flux optique seul")})')
        self._sources_ok = all(self._sources[f'EK3_SRC{jeu}_POSZ'] == posz for jeu, posz in POSZ_ATTENDUS.items())
        if not self._sources_ok:
            self.log.warning('Jeux de sources de l\'EKF non gérés (config extérieure, ou interieur.param '
                             'à recharger) : le code ne choisit pas le capteur de hauteur')

    def _oublier_sources(self):
        """Autopilote redémarré ou (re)connecté : jeu actif et position de RC9 inconnus."""
        self._sources = None
        self._sources_ok = False
        self._posxy = None
        self._jeu = None
        self._envoi = None
        self._rc9 = None

    def _changement(self, jeu, now):
        """Jeu actif changé : les hauteurs d'avant ne sont plus comparables."""
        self._jeu = jeu
        self._envoi = None
        self._tolerance_jeu = None
        self._hauteurs.clear()
        self._tolerance = max(self._tolerance, now + SOURCE_TOLERANCE) if self.armed else now

    def _lidar_valide(self, now, mesure):
        if now - self._lidar_time > ALT_MAX_AGE:
            self._lidar_recent.clear()
            self._lidar_stable = None
        self._lidar_time = now
        while self._lidar_recent and now - self._lidar_recent[0][0] > LIDAR_SAUT_DUREE:
            self._lidar_recent.popleft()
        if any(abs(mesure - m) > LIDAR_SAUT for _, m in self._lidar_recent):
            self._lidar_stable = None
        elif self._lidar_stable is None:
            self._lidar_stable = now
        self._lidar_recent.append((now, mesure))

    def _lidar_ok(self, now):
        """Retour au lidar possible en vol : mesures valides et sans saut depuis LIDAR_STABLE."""
        return (self._lidar_stable is not None and now - self._lidar_time < ALT_MAX_AGE
                and now - self._lidar_stable >= LIDAR_STABLE)

    def _on_sys_status(self, msg):
        self._baro_ok = bool(msg.sensors_present & msg.sensors_health & BARO_BIT)
        self._baro_time = time.monotonic()

    def _on_rc(self, msg):
        if len(msg.channels) <= CANAL_RC9 or msg.channels[CANAL_RC9] in (0, 65535):
            return   # radio absente ou perdue : pas un geste du pilote
        v = msg.channels[CANAL_RC9]
        position = 1 if v < 1200 else 3 if v > 1800 else 2   # mêmes seuils qu'ArduPilot
        if position == self._rc9:
            return
        now = time.monotonic()
        premiere, self._rc9 = self._rc9 is None, position
        if premiere and position == 1:
            # La Pixhawk a pu appliquer RC9 elle-même (radio tout juste reçue) : choix renvoyé un peu après
            self._jeu, self._envoi = None, None
            self._envoi_prochain = now + RC_PREMIER_DELAI
            return
        self._changement(position, now)   # la Pixhawk change de jeu elle-même
        if position == 1:
            self._source_voulue = 'lidar'
            self._lidar_bloque = False
            self.log.info('RC9 en bas : jeu 1 (lidar), le code reprend le choix du capteur de hauteur')
        else:
            self.log.warning(f'RC9 : le pilote choisit le jeu de sources {position}, le code ne le change plus')

    def _gerer_source(self):
        """10 Hz : envoie le changement de jeu voulu s'il est permis, un essai par seconde."""
        now = time.monotonic()
        if self._envoi is not None and now - self._envoi[1] > SOURCE_PERIODE:
            self.log.warning('Changement de capteur de hauteur : pas de réponse de l\'autopilote')
            self._envoi = None
            self._jeu = None   # appliqué ou non : inconnu
        if not self.connected or not self._sources_ok or self.pilote_source:
            return
        if self.armed and self.mode != 'GUIDED':
            return   # pilote aux commandes
        if (self.armed and self.source == 'uwb' and self._source_voulue == 'lidar' and self._jeu != 2
                and now - self._lidar_time > LIDAR_MUET):
            self._source_voulue = 'baro'
            self._lidar_bloque = True
            self.log.error('Lidar muet en vol : passage au baromètre (jusqu\'à la prochaine demande de mode)')
        jeu = JEUX[self._source_voulue]
        if self._jeu == jeu or self._envoi is not None or now < self._envoi_prochain:
            return
        if self.armed and jeu == 1 and not self._lidar_ok(now):
            self.log.warning('Retour au lidar en attente : mesures absentes ou avec un saut',
                             throttle_duration_sec=5.0)
            return
        if not self.command_client.service_is_ready():
            return
        # Une seule tolérance par changement : des refus répétés ne doivent pas faire passer la hauteur pour fiable
        if self._jeu is not None and self.armed and self._tolerance_jeu != jeu:
            self._tolerance = now + SOURCE_TOLERANCE
            self._tolerance_jeu = jeu
        self._envoi = envoi = (jeu, now)
        self._envoi_prochain = now + SOURCE_PERIODE
        future = self.command_client.call_async(
            CommandLong.Request(command=MAV_CMD_SET_EKF_SOURCE_SET, param1=float(jeu)))
        future.add_done_callback(lambda f: self._on_source(f, envoi))

    def _on_source(self, future, envoi):
        if self._envoi is not envoi:
            return   # réponse trop tardive, ou RC9 bougé entre-temps
        reponse = future.result() if future.exception() is None else None
        if reponse is None or not reponse.success:
            self._envoi = None
            self.log.warning(f'Refusé par l\'autopilote : jeu de sources {envoi[0]}')
            return
        self._changement(envoi[0], time.monotonic())
        self.log.info(f'Hauteur de l\'EKF : {self.source_hauteur} (jeu {envoi[0]})')

    def _call(self, client, request, label):
        """Appel asynchrone ; l'échec éventuel est journalisé à l'arrivée de la réponse."""
        if not client.service_is_ready():
            self.log.warning(f'MAVROS indisponible ({label})', throttle_duration_sec=5.0)
            return False
        future = client.call_async(request)
        future.add_done_callback(lambda f: self._check(f, label))
        return True

    def _check(self, future, label):
        result = future.result()
        ok = result is not None and getattr(result, 'success', getattr(result, 'mode_sent', False))
        if not ok:
            self.log.warning(f'Refusé par l\'autopilote : {label}')
