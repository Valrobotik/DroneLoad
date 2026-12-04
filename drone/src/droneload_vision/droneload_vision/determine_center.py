"""Centre d'une fenêtre à partir des ArUco collés sur son cadre (caméra avant).

Entrées : /aruco/front/detections (pose de chaque marqueur, nœud detection_daruco), /aruco/front/annotated
(image), /stereo/camera_info (projection du centre sur l'image). Fenêtres et position de chaque marqueur :
droneload_bringup/config/center_detection_parms.yaml.

Sorties :
- /window/center (geometry_msgs/PointStamped) : centre dans le repère optique de la caméra avant
  (x à droite, y vers le bas, z devant, en m), publié seulement quand il est calculé ;
- /window/state (std_msgs/String, JSON, à chaque image) : {"cas": 0} sans centre, sinon
  {"cas": 1|2|4, "fenetre": ..., "ids": [...], "x": ..., "y": ..., "z": ...} ;
- /window/annotated (sensor_msgs/Image) : l'image ArUco avec le centre dessiné, seulement s'il est calculé.

Cas : 4 = les 4 marqueurs de la fenêtre ; 2 = deux marqueurs en diagonale ; 1 = un seul marqueur (le plus
proche), y compris quand seuls deux marqueurs d'un même côté sont vus. Avec 2 ou 4 marqueurs placés
symétriquement, les erreurs d'orientation des marqueurs se compensent : c'est le cas fiable.

Chaque marqueur donne une estimation du centre : sa position moins son décalage (droite, haut) dans le plan
de la fenêtre. Le plan vient de la normale du marqueur ; le « haut » est la verticale de la caméra projetée
sur ce plan (drone à peu près à plat), pas l'orientation du dessin du marqueur, qui peut être tourné.
"""
import json

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

CAMERA_UP = np.array([0.0, -1.0, 0.0])   # haut dans le repère optique (y vers le bas)
COLOR = (0, 255, 0)                      # BGR : centre et liens vers les marqueurs


def quaternion_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def center_from_marker(position, rotation, offset):
    """Centre estimé par un marqueur : position (3,), rotation marqueur -> caméra, offset (droite, haut)."""
    normal = rotation[:, 2]   # z du marqueur : sort de la face imprimée, vers la caméra
    up = CAMERA_UP - normal * normal.dot(CAMERA_UP)
    norm = np.linalg.norm(up)
    if norm < 0.3:   # fenêtre presque horizontale vue par la caméra : pas de « haut » fiable
        return None
    up /= norm
    right = np.cross(up, normal)   # repère du marqueur : x = y ^ z
    return position - offset[0] * right - offset[1] * up


class DetermineCenter(Node):
    def __init__(self):
        super().__init__('determine_center')
        self.declare_parameter('detections_topic', '/aruco/front/detections')
        self.declare_parameter('image_topic', '/aruco/front/annotated')
        self.declare_parameter('camera_info_topic', '/stereo/camera_info')
        self.declare_parameter('fenetres', [''])
        self.windows = {}       # nom -> {'largeur', 'hauteur', 'offsets': {id: (droite, haut)}}
        self.marker_window = {}  # id -> nom de la fenêtre
        for name in self.get_parameter('fenetres').value:
            if name:
                self._load_window(name)
        if not self.windows:
            self.get_logger().error('Aucune fenêtre dans center_detection_parms.yaml : aucun centre ne sera calculé')

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.result = None   # (stamp, résultat) de la dernière image de détections
        p = lambda n: self.get_parameter(n).value
        self.create_subscription(Detection3DArray, p('detections_topic'), self._on_detections, qos_profile_sensor_data)
        self.create_subscription(Image, p('image_topic'), self._on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('camera_info_topic'), self._on_camera_info, qos_profile_sensor_data)
        self.center_pub = self.create_publisher(PointStamped, '/window/center', 10)
        self.state_pub = self.create_publisher(String, '/window/state', 10)
        self.img_pub = self.create_publisher(Image, '/window/annotated', qos_profile_sensor_data)
        self.get_logger().info(f'Centre des fenêtres prêt ({", ".join(self.windows) or "aucune"})')

    def _load_window(self, name):
        for key, default in (('largeur', 0.0), ('hauteur', 0.0), ('ids', [0]), ('offsets', [0.0])):
            self.declare_parameter(f'{name}.{key}', default)
        get = lambda key: self.get_parameter(f'{name}.{key}').value
        ids, offsets = list(get('ids')), list(get('offsets'))
        if len(offsets) != 2 * len(ids):
            self.get_logger().error(f'{name} : offsets doit avoir 2 valeurs (droite, haut) par id, fenêtre ignorée')
            return
        self.windows[name] = {'largeur': get('largeur'), 'hauteur': get('hauteur'),
                              'offsets': {i: (offsets[2 * k], offsets[2 * k + 1]) for k, i in enumerate(ids)}}
        for i in ids:
            self.marker_window[i] = name

    def _on_camera_info(self, msg):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    # --- Calcul ---
    def _on_detections(self, msg):
        markers = {}   # id -> (position, rotation)
        for det in msg.detections:
            if not det.results:
                continue
            try:
                aruco_id = int(det.results[0].hypothesis.class_id)
            except ValueError:
                continue
            if aruco_id in self.marker_window:
                pose = det.results[0].pose.pose
                q = pose.orientation
                markers[aruco_id] = (np.array([pose.position.x, pose.position.y, pose.position.z]),
                                     quaternion_to_matrix(q.x, q.y, q.z, q.w))
        result = self._compute(markers)
        self.result = (msg.header.stamp, result)
        if result is None:
            self.state_pub.publish(String(data=json.dumps({'cas': 0})))
            return
        x, y, z = result['center']
        self.center_pub.publish(PointStamped(header=msg.header, point=self._point(x, y, z)))
        self.state_pub.publish(String(data=json.dumps({
            'cas': result['cas'], 'fenetre': result['fenetre'], 'ids': result['ids'],
            'x': round(x, 3), 'y': round(y, 3), 'z': round(z, 3)})))

    @staticmethod
    def _point(x, y, z):
        point = PointStamped().point
        point.x, point.y, point.z = float(x), float(y), float(z)
        return point

    def _compute(self, markers):
        """Fenêtre la plus vue, puis cas 4, sinon 2 en diagonale, sinon 1 ; None sans marqueur utilisable."""
        by_window = {}
        for aruco_id in markers:
            by_window.setdefault(self.marker_window[aruco_id], []).append(aruco_id)
        if not by_window:
            return None
        distance = lambda i: float(np.linalg.norm(markers[i][0]))
        # Fenêtre avec le plus de marqueurs vus ; à égalité, la plus proche
        name = min(by_window, key=lambda n: (-len(by_window[n]), min(distance(i) for i in by_window[n])))
        offsets = self.windows[name]['offsets']
        seen = sorted(by_window[name], key=distance)

        if len(seen) >= 4:
            cas, used = 4, seen[:4]
        else:
            diagonals = [(a, b) for k, a in enumerate(seen) for b in seen[k + 1:]
                         if offsets[a][0] * offsets[b][0] < 0 and offsets[a][1] * offsets[b][1] < 0]
            if diagonals:
                cas, used = 2, list(min(diagonals, key=lambda d: distance(d[0]) + distance(d[1])))
            else:
                cas, used = 1, seen[:1]

        estimates = [center_from_marker(*markers[i], offsets[i]) for i in used]
        if any(e is None for e in estimates):
            return None
        return {'cas': cas, 'fenetre': name, 'ids': used, 'center': np.mean(estimates, axis=0),
                'markers': [markers[i][0] for i in used]}

    # --- Dessin ---
    def _project(self, point):
        if point[2] <= 0.05:
            return None
        uv = self.camera_matrix @ (point / point[2])
        return int(round(uv[0])), int(round(uv[1]))

    def _on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        stamp, result = self.result if self.result else (None, None)
        # Centre seulement s'il a été calculé pour cette image-là : jamais un centre périmé
        same_image = stamp is not None and (stamp.sec, stamp.nanosec) == (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if result is not None and same_image and self.camera_matrix is not None:
            center = self._project(result['center'])
            if center is not None:
                for marker in result['markers']:
                    m = self._project(marker)
                    if m is not None:
                        cv2.line(frame, m, center, COLOR, 1, cv2.LINE_AA)
                cv2.circle(frame, center, 14, COLOR, 2, cv2.LINE_AA)
                cv2.drawMarker(frame, center, COLOR, cv2.MARKER_CROSS, 40, 2, cv2.LINE_AA)
                x, y, z = result['center']
                text = f"centre (cas {result['cas']}) {x:+.2f} {y:+.2f} {z:.2f} m"
                (width, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
                # À droite du centre, sauf s'il déborderait de l'image : alors à gauche
                tx = center[0] + 18 if center[0] + 18 + width < frame.shape[1] else center[0] - 18 - width
                cv2.putText(frame, text, (max(tx, 0), max(center[1] - 18, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            COLOR, 2, cv2.LINE_AA)
        annotated = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        annotated.header = msg.header
        self.img_pub.publish(annotated)


def main():
    rclpy.init()
    node = DetermineCenter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
