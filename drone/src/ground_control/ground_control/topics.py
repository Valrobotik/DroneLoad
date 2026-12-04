"""Protocole entre la station sol et le drone.

Le drone parle MQTT (mqtt_server sur la Pi, service mqtt en simu), comme pour ground/dashboard.py.
mqtt_bridge traduit en topics ROS 2 : l'interface ne parle que ROS (ros2 topic echo pour déboguer).
"""

# --- Topics ROS de la station sol (std_msgs, traduits par mqtt_bridge) ---
ROS_TELEMETRY = '/ground/telemetry'   # String : JSON de drone/telemetry
ROS_LOGS = '/ground/logs'             # String : texte de drone/logs
ROS_CMD = '/ground/cmd'               # String : JSON envoyé sur drone/cmd
ROS_SYSTEM = '/ground/system'         # String : JSON envoyé sur drone/system
ROS_BROKER = '/ground/broker'         # Bool, chaque seconde : broker MQTT joignable par mqtt_bridge

# --- MQTT (côté drone) ---
MQTT_CMD = 'drone/cmd'              # sol -> drone : JSON {"action": ...} (set_mode, set_class, set_hook)
MQTT_SYSTEM = 'drone/system'        # sol -> drone : JSON {"action": reboot | restart_script | shutdown | reboot_fcu}
MQTT_LOGS = 'drone/logs'            # drone -> sol : texte
MQTT_TELEMETRY = 'drone/telemetry'  # drone -> sol : JSON chaque seconde (voir mqtt_server.py)

# --- Vidéo (sensor_msgs/Image) ---
CAMERA_ANNOTATED = '/camera/annotated'   # image avec les détections YOLO (celle du flux vers le PC)
CAMERA_RAW = '/camera/image_raw'         # caméra vers le sol, sans annotation

# Menu « Flux » de l'interface : tous les topics d'images y figurent, ceux-ci avec un nom lisible
VIDEO_LABELS = {
    CAMERA_ANNOTATED: 'Caméra sol + IA',
    CAMERA_RAW: 'Caméra sol',
    '/aruco/annotated': 'Caméra sol + ArUco',
    '/window/annotated': 'Caméra avant + ArUco + centre',
    '/stereo/color/image_raw': 'Caméra avant (couleur)',
    '/stereo/depth/image_raw': 'Caméra avant (profondeur)',
}
VIDEO_PREFERRED = [CAMERA_ANNOTATED, CAMERA_RAW]   # flux affiché au démarrage, le 1er disponible
VIDEO_HIDDEN = {'/aruco/front/annotated'}   # remplacé dans le menu par /window/annotated (même image + centre)

# Centre de la fenêtre (nœud determine_center du drone)
WINDOW_STATE = '/window/state'   # String JSON : {"cas": 0} ou {"cas", "fenetre", "ids", "x", "y", "z"}

# Modes de main_node (/mission/mode), dans l'ordre des boutons : (mode, libellé)
MODES = [
    ('attente', 'Attente'),
    ('takeoff', 'Décollage'),
    ('land', 'Atterrissage'),
    ('find_window', 'Find window'),
    ('cross_window', 'Cross window'),
    ('epreuve1', 'Find target'),
    ('epreuve2', 'Épreuve 2 (suivi vache)'),   # sans bouton ici, encore utilisable depuis le dashboard
    ('manuel', 'Manuel'),
]

# Cibles de l'IA (set_class) : (classe YOLO, libellé)
TARGET_CLASSES = [
    ('flower', 'Fleur'),
    ('cow', 'Vache'),
    ('dog', 'Chien'),
    ('sheep', 'Mouton'),
]

# Panneau RoboSol : une case par cible, dans l'ordre de TARGET_CLASSES (Target n = n-ième cible IA).
# La case de la cible choisie (confirmée par le drone) s'allume en vert, les autres en rouge
ROBOSOL_TARGETS = [(f'Target {i + 1}', class_name) for i, (class_name, _) in enumerate(TARGET_CLASSES)]
