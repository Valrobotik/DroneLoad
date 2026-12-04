"""Station sol : la version graphique de ground/dashboard.py, plus le retour vidéo.

L'interface ne parle que ROS 2 : télémétrie, logs et commandes passent par les topics /ground/*, que
mqtt_bridge traduit en MQTT pour le drone (mêmes messages que le dashboard du terminal). La vidéo vient
des topics de la caméra.
"""

import collections
import json
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from PyQt5.QtCore import QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel,
    QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton,
    QSizePolicy, QVBoxLayout, QWidget,
)

from ground_control import topics

# États de main_node (fin de /mission/state) affichés en vert ou en rouge ; les autres sont « en cours »
STATES_OK = {'ATTENTE', 'STATIONNAIRE', 'POSE', 'TROUVEE', 'ARRET'}
STATES_ERROR = {'ECHEC', 'REFUSE', 'SANS_VISION', 'SANS_CIBLE', 'SANS_GUIDED', 'NON_IMPLEMENTE'}
MANUAL_SPEED = 0.3   # m/s des flèches de pilotage (plafonnée à 0,5 m/s par main_node)
MANUAL_YAW_RATE = 0.4   # rad/s des boutons de rotation, environ 23°/s (plafonnée à 0,6 rad/s par main_node)
# Croix de pilotage : (symbole, info-bulle, case de la grille 3x3, (vx, vy, lacet)).
# Repère du drone de MAVROS : vx vers l'avant, vy et lacet positifs vers la gauche
PAD_BUTTONS = [
    ('↺', 'Tourner à gauche', (0, 0), (0.0, 0.0, MANUAL_YAW_RATE)),
    ('▲', 'Avancer', (0, 1), (MANUAL_SPEED, 0.0, 0.0)),
    ('↻', 'Tourner à droite', (0, 2), (0.0, 0.0, -MANUAL_YAW_RATE)),
    ('◀', 'Aller à gauche', (1, 0), (0.0, MANUAL_SPEED, 0.0)),
    ('▶', 'Aller à droite', (1, 2), (0.0, -MANUAL_SPEED, 0.0)),
    ('▼', 'Reculer', (2, 1), (-MANUAL_SPEED, 0.0, 0.0)),
]
PAD_CELL = (60, 32)   # px : toutes les cases de la croix ont la même taille (croix symétrique)
MANUAL_RATE = 5.0    # Hz : consigne renvoyée tant qu'une flèche est appuyée (main_node s'arrête après 0,5 s)
CLASS_LOG_PREFIX = 'Cible IA (YOLO) changée :'   # log de mqtt_server après set_class

# Palette
BG = '#0e1217'
CARD = '#161c24'
BORDER = '#252e3a'
TEXT = '#e6edf3'
MUTED = '#7d8896'
ACCENT = '#3ea6ff'
GREEN = '#2fbf71'
ORANGE = '#f2a33a'
RED = '#ef4f4f'
PURPLE = '#9b7bff'
TEAL = '#24b3a8'

STYLESHEET = f"""
QWidget {{ background:{BG}; color:{TEXT}; font-size:13px; }}
QFrame#card {{ background:{CARD}; border:1px solid {BORDER}; border-radius:12px; }}
QFrame#card QLabel {{ background:transparent; }}
QLabel#cardTitle {{ color:{MUTED}; font-size:11px; font-weight:700; letter-spacing:1.5px; }}
QLabel#tileValue {{ font-size:16px; font-weight:600; }}
QLabel#tileLabel {{ color:{MUTED}; font-size:10px; }}
QFrame#tile {{ background:#1c242e; border-radius:8px; }}
QLabel#appTitle {{ font-size:18px; font-weight:700; letter-spacing:1px; }}
QLabel#clock {{ color:{MUTED}; font-size:13px; font-family:monospace; }}

QPushButton {{
    background:#222b36; border:1px solid {BORDER}; border-radius:8px;
    padding:6px 12px; font-weight:600; color:{TEXT};
}}
QPushButton:hover {{ background:#2a3542; border-color:#3a4656; }}
QPushButton:pressed {{ background:#1a222b; }}
QPushButton:disabled {{ color:#4a5564; background:#1a2028; }}
QPushButton:checked {{ background:{ACCENT}; color:#0b1220; border-color:{ACCENT}; }}

QComboBox {{ background:#1c242e; border:1px solid {BORDER}; border-radius:8px; padding:6px 12px; }}
QComboBox:hover {{ border-color:#3a4656; }}
QComboBox QAbstractItemView {{ background:#1c242e; selection-background-color:{ACCENT}; selection-color:#0b1220; }}

QPushButton#primary {{ background:{GREEN}; border:none; color:#06140c; }}
QPushButton#primary:hover {{ background:#3fd683; }}
QPushButton#danger {{ background:transparent; border:1px solid {RED}; color:{RED}; }}
QPushButton#danger:hover {{ background:rgba(239,79,79,0.12); }}
QPushButton#emergency {{
    background:{RED}; border:none; color:white; font-size:14px; font-weight:800;
    padding:10px 18px; border-radius:10px;
}}
QPushButton#emergency:hover {{ background:#ff6464; }}
QPushButton#pad {{ padding:0; font-size:16px; }}
QPushButton#padCenter {{ padding:0; border:1px solid {ORANGE}; color:{ORANGE}; }}
QPushButton#padCenter:hover {{ background:rgba(242,163,58,0.12); }}
QPushButton#pad:pressed {{ background:{ORANGE}; color:#0b1220; }}

QProgressBar {{ background:#1c242e; border:none; border-radius:4px; height:8px; }}
QProgressBar::chunk {{ border-radius:4px; background:{ACCENT}; }}

QPlainTextEdit {{
    background:#10151b; border:none; border-radius:8px; padding:6px;
    font-family:monospace; font-size:12px; color:#b8c2cc;
}}
QScrollBar:vertical {{ background:transparent; width:8px; }}
QScrollBar::handle:vertical {{ background:#2c3643; border-radius:4px; min-height:20px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height:0; }}
"""


class GroundControlNode(Node):
    """Nœud ROS 2 : garde le dernier état reçu (télémétrie, logs, vidéo), l'interface le lit périodiquement."""

    def __init__(self):
        super().__init__('ground_control_gui')
        self.declare_parameter('telemetry_timeout', 3.0)   # s sans télémétrie : liaison perdue
        self.telemetry_timeout = self.get_parameter('telemetry_timeout').value

        self.bridge = CvBridge()
        self.video_topic = None       # flux choisi dans le menu (un seul abonnement à la fois)
        self.video_sub = None
        self.latest_frame = None

        self.telemetry = {}
        self.telemetry_time = 0.0
        self.broker_ok = False      # dernier /ground/broker de mqtt_bridge
        self.broker_time = 0.0
        self.pending_logs = collections.deque(maxlen=500)

        self.create_subscription(String, topics.ROS_TELEMETRY, self._on_telemetry, 10)
        self.create_subscription(String, topics.ROS_LOGS, lambda m: self.pending_logs.append(('drone', m.data)), 100)
        self.create_subscription(Bool, topics.ROS_BROKER, self._on_broker, 10)
        self.window_state = {'cas': 0}   # dernier /window/state (centre de la fenêtre, caméra avant)
        self.window_time = 0.0
        self.create_subscription(String, topics.WINDOW_STATE, self._on_window_state, 10)
        self.cmd_pub = self.create_publisher(String, topics.ROS_CMD, 10)
        self.system_pub = self.create_publisher(String, topics.ROS_SYSTEM, 10)

    def _on_telemetry(self, msg):
        try:
            self.telemetry = json.loads(msg.data)
            self.telemetry_time = time.monotonic()
        except ValueError:
            self.pending_logs.append(('error', f'Télémétrie illisible : {msg.data[:80]}'))

    def _on_window_state(self, msg):
        try:
            self.window_state = json.loads(msg.data)
            self.window_time = time.monotonic()
        except ValueError:
            pass

    def window(self):
        """Dernier état du centre de la fenêtre, {'cas': 0} s'il date de plus d'une seconde."""
        return self.window_state if time.monotonic() - self.window_time < 1.0 else {'cas': 0}

    def _on_broker(self, msg):
        self.broker_ok = msg.data
        self.broker_time = time.monotonic()

    def bridge_ok(self):
        """mqtt_bridge lancé (publie /ground/broker chaque seconde) et connecté au broker."""
        return self.broker_ok and time.monotonic() - self.broker_time < self.telemetry_timeout

    def send(self, topic, action, **fields):
        """Publie {"action": ..., ...} sur /ground/cmd ou /ground/system ; False si mqtt_bridge ne peut
        pas le transmettre (rien n'est envoyé)."""
        if not self.bridge_ok():
            return False
        pub = self.system_pub if topic == topics.MQTT_SYSTEM else self.cmd_pub
        pub.publish(String(data=json.dumps({'action': action, **fields})))
        return True

    def link_state(self):
        """'broker' (pont ou broker injoignable), 'waiting' (jamais de télémétrie), 'ok' ou 'lost'."""
        if not self.bridge_ok():
            return 'broker'
        if not self.telemetry_time:
            return 'waiting'
        return 'ok' if time.monotonic() - self.telemetry_time < self.telemetry_timeout else 'lost'

    # --- Vidéo ---
    def image_topics(self):
        """Tous les topics sensor_msgs/Image visibles sur le réseau ROS (caméras, IA, profondeur...)."""
        return sorted(name for name, types in self.get_topic_names_and_types()
                      if 'sensor_msgs/msg/Image' in types and name not in topics.VIDEO_HIDDEN)

    def select_video(self, topic):
        """S'abonne au seul flux choisi : les autres ne sont ni reçus ni convertis."""
        if topic == self.video_topic:
            return
        if self.video_sub is not None:
            self.destroy_subscription(self.video_sub)
        self.video_topic, self.latest_frame = topic, None
        self.video_sub = self.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg):
        try:
            if msg.encoding in DEPTH_ENCODINGS:
                self.latest_frame = depth_to_rgb(self.bridge.imgmsg_to_cv2(msg))
            else:
                self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        except Exception as exc:  # encodage inattendu
            self.get_logger().warn(f'Image {self.video_topic} illisible : {exc}', throttle_duration_sec=5.0)


DEPTH_ENCODINGS = {'32FC1', '16UC1', 'mono16'}
DEPTH_MAX = 5.0   # m : couleur la plus lointaine de l'image de profondeur


def depth_to_rgb(depth):
    """Image de profondeur (m en 32FC1, mm en 16UC1) -> couleurs (proche = rouge, loin = bleu)."""
    meters = depth.astype(np.float32) / (1000.0 if depth.dtype == np.uint16 else 1.0)
    scaled = np.nan_to_num(np.clip(meters / DEPTH_MAX, 0.0, 1.0), nan=1.0, posinf=1.0) * 255
    colored = cv2.applyColorMap(255 - scaled.astype(np.uint8), cv2.COLORMAP_JET)
    return cv2.cvtColor(colored, cv2.COLOR_BGR2RGB)


# ---------- Widgets réutilisables ----------

def card(title):
    """Carte arrondie avec un titre en petites capitales ; renvoie (carte, layout)."""
    frame = QFrame(objectName='card')
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(12, 8, 12, 10)
    layout.setSpacing(6)
    label = QLabel(title.upper(), objectName='cardTitle')
    layout.addWidget(label)
    return frame, layout


class Pill(QLabel):
    """Badge d'état coloré (liaison, autopilote, ESP32)."""

    def __init__(self, text=''):
        super().__init__(text)
        self.set('—', MUTED)

    def set(self, text, color):
        c = QColor(color)
        self.setText(f'●  {text}')
        self.setStyleSheet(
            f'color:{color}; background:rgba({c.red()},{c.green()},{c.blue()},0.12);'
            f'border:1px solid rgba({c.red()},{c.green()},{c.blue()},0.35);'
            'border-radius:12px; padding:4px 12px; font-weight:600;')


class Tile(QFrame):
    """Case de télémétrie : grande valeur + libellé."""

    def __init__(self, label):
        super().__init__(objectName='tile')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 5, 10, 5)
        layout.setSpacing(0)
        self.value = QLabel('—', objectName='tileValue')
        layout.addWidget(self.value)
        self.label = QLabel(label, objectName='tileLabel')
        layout.addWidget(self.label)

    def set(self, text, color=TEXT):
        self.value.setText(text)
        self.value.setStyleSheet(f'color:{color};')


class TargetTile(QFrame):
    """Case RoboSol : une cible, verte si c'est la cible choisie, rouge sinon, grise sans cible choisie."""

    def __init__(self, name, class_label):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(0)
        self.name = QLabel(name, alignment=Qt.AlignCenter)
        self.detail = QLabel(class_label, alignment=Qt.AlignCenter)
        layout.addWidget(self.name)
        layout.addWidget(self.detail)
        self.shown = ''
        self.set_state(None)

    def set_state(self, chosen):
        """chosen : None (aucune cible choisie), True (cette cible) ou False (une autre)."""
        if chosen == self.shown:
            return
        self.shown = chosen
        color = MUTED if chosen is None else GREEN if chosen else RED
        c = QColor(color)
        self.setStyleSheet(
            f'TargetTile {{ background:rgba({c.red()},{c.green()},{c.blue()},{0.22 if chosen else 0.10});'
            f'border:1px solid {color}; border-radius:8px; }}')
        self.name.setStyleSheet(f'color:{color}; font-size:14px; font-weight:700;')
        self.detail.setStyleSheet(f'color:{color}; font-size:10px;')


class ModeRow(QFrame):
    """Ligne d'un mode de main_node : pastille, nom, état réel de la mission quand c'est le mode en cours."""

    def __init__(self, index, mode, label):
        super().__init__()
        self.mode = mode
        layout = QHBoxLayout(self)
        layout.setContentsMargins(6, 1, 6, 1)
        layout.setSpacing(10)
        self.badge = QLabel(str(index + 1))
        self.badge.setFixedSize(20, 20)
        self.badge.setAlignment(Qt.AlignCenter)
        self.name = QLabel(label)
        self.status = QLabel()
        self.status.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        layout.addWidget(self.badge)
        layout.addWidget(self.name, stretch=1)
        layout.addWidget(self.status)
        self.shown = ''   # différent de None : le premier set_state(None) applique le style
        self.set_state(None)

    def set_state(self, state):
        """state : None (pas le mode en cours) ou état de la mission (ex. MONTEE)."""
        if state == self.shown:
            return
        self.shown = state
        if state is None:
            color, text, filled = MUTED, '', False
        else:
            color = GREEN if state in STATES_OK else RED if state in STATES_ERROR else ORANGE
            text, filled = state.replace('_', ' '), True
        self.badge.setStyleSheet(
            f'border-radius:10px; font-size:11px; font-weight:700; border:2px solid {color};'
            f'background:{color if filled else "transparent"}; color:{"#0b1220" if filled else color};')
        self.name.setStyleSheet(f'color:{TEXT if filled else MUTED}; font-weight:{"600" if filled else "400"};')
        self.status.setText(text)
        self.status.setStyleSheet(f'color:{color}; font-size:12px; font-weight:600;')
        self.setStyleSheet('ModeRow { background:#1f2a36; border-radius:8px; }' if filled
                           else 'ModeRow { background:transparent; }')


class VideoView(QLabel):
    """Affichage vidéo avec un bandeau d'infos (HUD) dessiné par-dessus."""

    def __init__(self):
        super().__init__()
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(320, 240)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setStyleSheet('background:#07090c; border-radius:10px;')
        self.hud_lines = []
        self.show_no_signal()

    def show_no_signal(self):
        self.clear()
        self.setText('<div style="color:#4a5564; font-size:16px; font-weight:600;">'
                     '◌  AUCUN SIGNAL VIDÉO</div>')

    def show_frame(self, frame):
        h, w, _ = frame.shape
        image = QImage(frame.data, w, h, 3 * w, QImage.Format_RGB888)
        pixmap = QPixmap.fromImage(image).scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)

        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing)
        font = QFont('monospace', 10)
        font.setBold(True)
        painter.setFont(font)
        if self.hud_lines:
            box = QRectF(12, 12, 230, 22 * len(self.hud_lines) + 12)
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(0, 0, 0, 150))
            painter.drawRoundedRect(box, 8, 8)
            painter.setPen(QColor(TEXT))
            for i, line in enumerate(self.hud_lines):
                painter.drawText(24, 34 + 22 * i, line)
        painter.setPen(QColor(RED))
        painter.setBrush(QColor(RED))
        painter.drawEllipse(pixmap.width() - 70, 18, 10, 10)
        painter.setPen(QColor(TEXT))
        painter.drawText(pixmap.width() - 54, 28, 'LIVE')
        painter.end()
        self.setPixmap(pixmap)


# ---------- Fenêtre principale ----------

class MainWindow(QMainWindow):

    def __init__(self, node: GroundControlNode):
        super().__init__()
        self.node = node
        self.target_class = None   # dernière cible IA envoyée (la télémétrie ne la renvoie pas)
        self.setWindowTitle('Station sol — Drone')
        # Taille de départ adaptée à l'écran (barre des tâches et titre de fenêtre compris)
        screen = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1400, int(screen.width() * 0.95)), min(860, int(screen.height() * 0.9)))

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 10)
        root.setSpacing(8)

        root.addLayout(self._build_header())

        body = QHBoxLayout()
        body.setSpacing(8)
        body.addWidget(self._build_video_panel(), stretch=5)
        side = QVBoxLayout()
        side.setSpacing(8)
        side.addWidget(self._build_telemetry_panel())
        side.addWidget(self._build_robosol_panel())
        side.addWidget(self._build_mission_panel())
        side.addWidget(self._build_log_panel(), stretch=1)
        body.addLayout(side, stretch=3)
        root.addLayout(body, stretch=1)
        root.addWidget(self._build_command_panel())

        self.refresh_timer = QTimer(self)
        self.refresh_timer.timeout.connect(self.refresh)
        self.refresh_timer.start(50)  # 20 Hz

    # ---------- Construction des panneaux ----------

    def _build_header(self):
        bar = QHBoxLayout()
        bar.setSpacing(10)
        title = QLabel('✈  STATION SOL', objectName='appTitle')
        bar.addWidget(title)
        bar.addSpacing(16)
        self.link_pill = Pill()
        self.fcu_pill = Pill()
        self.esp_pill = Pill()
        for pill in (self.link_pill, self.fcu_pill, self.esp_pill):
            bar.addWidget(pill)
        bar.addStretch(1)
        self.flight_clock = QLabel('Vol  0:00', objectName='clock')
        bar.addWidget(self.flight_clock)
        return bar

    def _build_video_panel(self):
        frame, layout = card('Retour vidéo')
        header = layout.itemAt(0).widget()
        layout.removeWidget(header)

        row = QHBoxLayout()
        row.addWidget(header)
        row.addStretch(1)
        row.addWidget(QLabel('Flux', objectName='tileLabel'))
        # Tous les topics d'images, mis à jour toutes les 2 s (une caméra qui démarre apparaît seule)
        self.video_menu = QComboBox()
        self.video_menu.setMinimumWidth(300)
        self.video_menu.currentIndexChanged.connect(self._on_video_changed)
        row.addWidget(self.video_menu)
        layout.insertLayout(0, row)
        self.topics_timer = QTimer(self)
        self.topics_timer.timeout.connect(self._refresh_video_menu)
        self.topics_timer.start(2000)

        self.video = VideoView()
        layout.addWidget(self.video, stretch=1)
        return frame

    def _build_telemetry_panel(self):
        frame, layout = card('Télémétrie')
        grid = QGridLayout()
        grid.setSpacing(8)
        self.tiles = {}
        # (nom, ligne, colonne, colonnes occupées)
        for name, row, col, span in (('Hauteur (lidar)', 0, 0, 1), ('CPU', 0, 1, 1), ('Centre fenêtre', 1, 0, 2)):
            tile = Tile(name)
            self.tiles[name] = tile
            grid.addWidget(tile, row, col, 1, span)
        layout.addLayout(grid)

        battery_row = QHBoxLayout()
        battery_row.addWidget(QLabel('Batterie', objectName='tileLabel'))
        self.battery_bar = QProgressBar()
        self.battery_bar.setRange(0, 100)
        self.battery_bar.setTextVisible(False)
        self.battery_bar.setFixedHeight(8)
        battery_row.addWidget(self.battery_bar, stretch=1)
        self.battery_text = QLabel('N/C')
        self.battery_text.setMinimumWidth(110)
        self.battery_text.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        battery_row.addWidget(self.battery_text)
        layout.addLayout(battery_row)
        return frame

    def _build_robosol_panel(self):
        frame, layout = card('RoboSol')
        # Connexion avec le robot (ESP32, heartbeat robot/ping), sur la ligne du titre
        header = layout.itemAt(0).widget()
        layout.removeWidget(header)
        title_row = QHBoxLayout()
        title_row.addWidget(header)
        title_row.addStretch(1)
        self.robot_pill = Pill()
        title_row.addWidget(self.robot_pill)
        layout.insertLayout(0, title_row)
        row = QHBoxLayout()
        row.setSpacing(6)
        labels = dict(topics.TARGET_CLASSES)
        self.target_tiles = {}   # classe YOLO -> case
        for name, class_name in topics.ROBOSOL_TARGETS:
            tile = TargetTile(name, labels.get(class_name, class_name))
            self.target_tiles[class_name] = tile
            row.addWidget(tile)
        layout.addLayout(row)
        return frame

    def _build_mission_panel(self):
        frame, layout = card('Mission')
        self.mode_rows = [ModeRow(i, mode, label) for i, (mode, label) in enumerate(topics.MODES)]
        for row in self.mode_rows:
            layout.addWidget(row)
        self.target_label = QLabel()
        layout.addWidget(self.target_label)
        self._show_target()
        return frame

    def _build_log_panel(self):
        frame, layout = card('Logs du drone')
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(500)
        self.log_view.setMinimumHeight(70)
        layout.addWidget(self.log_view)
        return frame

    def _build_command_panel(self):
        frame = QFrame(objectName='card')
        main = QHBoxLayout(frame)
        main.setContentsMargins(12, 8, 12, 8)
        main.setSpacing(8)
        outer = QVBoxLayout()   # deux lignes de boutons, la croix de pilotage à droite
        outer.setSpacing(6)
        main.addLayout(outer, stretch=1)

        def group(layout, title, buttons):
            box = QVBoxLayout()
            box.setSpacing(6)
            box.addWidget(QLabel(title.upper(), objectName='cardTitle'))
            row = QHBoxLayout()
            row.setSpacing(6)
            for b in buttons:
                row.addWidget(b)
            box.addLayout(row)
            layout.addLayout(box)

        def button(text, slot, name=None, color=None, checkable=False):
            b = QPushButton(text, checkable=checkable)
            if name:
                b.setObjectName(name)
            if color:
                b.setStyleSheet(f'QPushButton {{ border-left:3px solid {color}; }}')
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(slot)
            return b

        def separator(layout):
            line = QFrame()
            line.setFixedWidth(1)
            line.setStyleSheet(f'background:{BORDER};')
            layout.addSpacing(8)
            layout.addWidget(line)
            layout.addSpacing(8)

        # Ligne 1 : vol, modes des épreuves, crochet, atterrissage en grand
        top = QHBoxLayout()
        top.setSpacing(8)
        group(top, 'Vol', [button('⇡  Décollage', self._send_takeoff, name='primary'),
                           button('Attente', lambda: self._send_mode('attente'), color=ACCENT)])
        separator(top)
        group(top, 'Part 1', [button('Find window', lambda: self._send_mode('find_window'), color=PURPLE),
                              button('Cross window', lambda: self._send_mode('cross_window'), color=PURPLE)])
        separator(top)
        # Find target = ancienne épreuve 1 (mode epreuve1) : valide la cible IA puis ouvre le crochet
        group(top, 'Part 2', [button('Find target', lambda: self._send_mode('epreuve1'), color=PURPLE)])
        separator(top)
        group(top, 'Crochet', [button('Ouvrir', lambda: self._send_hook(True), color=TEAL),
                               button('Fermer', lambda: self._send_hook(False), color=TEAL)])
        top.addStretch(1)
        land = button('⇣  ATTERRISSAGE', lambda: self._send_mode('land'), name='emergency')
        top.addWidget(land, alignment=Qt.AlignVCenter)
        outer.addLayout(top)

        # Ligne 2 : cible de l'IA, système de la Pi et de la Pixhawk
        bottom = QHBoxLayout()
        bottom.setSpacing(8)
        self.class_group = QButtonGroup(self)
        class_buttons = []
        for class_name, label in topics.TARGET_CLASSES:
            b = button(label, lambda _, c=class_name, l=label: self._send_class(c, l), checkable=True)
            self.class_group.addButton(b)
            class_buttons.append(b)
        group(bottom, 'Cible IA', class_buttons)
        bottom.addStretch(1)
        group(bottom, 'Système', [
            button('Relancer le code', lambda: self._send_system('restart_script', 'Relancer le code du drone ?')),
            button('Redémarrer la Pi', lambda: self._send_system('reboot', 'Redémarrer la Raspberry Pi ?')),
            button('Redémarrer la Pixhawk', lambda: self._send_system('reboot_fcu', 'Redémarrer la Pixhawk ?')),
            button('Éteindre la Pi', lambda: self._send_system('shutdown', 'ÉTEINDRE la Raspberry Pi ?'),
                   name='danger'),
        ])
        outer.addLayout(bottom)

        separator(main)
        main.addLayout(self._build_pad(button))
        return frame

    def _build_pad(self, button):
        """Croix de pilotage : le bouton central passe en mode manuel, les flèches déplacent le drone
        et le font tourner tant qu'ils sont appuyés (repère du drone)."""
        box = QVBoxLayout()
        box.setSpacing(6)
        box.addWidget(QLabel('PILOTAGE MANUEL', objectName='cardTitle'), alignment=Qt.AlignHCenter)
        grid = QGridLayout()
        grid.setSpacing(4)
        self.pad_buttons = []
        for text, tip, (row, col), velocity in PAD_BUTTONS:
            b = QPushButton(text, objectName='pad', toolTip=tip)
            b.setFixedSize(*PAD_CELL)
            b.setCursor(Qt.PointingHandCursor)
            b.pressed.connect(lambda v=velocity, t=text: self._pad_press(v, t))
            b.released.connect(self._pad_release)
            grid.addWidget(b, row, col)
            self.pad_buttons.append(b)
        center = button('Manuel', lambda: self._send_mode('manuel'), name='padCenter')
        center.setFixedSize(*PAD_CELL)
        grid.addWidget(center, 1, 1)
        box.addLayout(grid)
        # Consigne renvoyée tant que la flèche est appuyée : le drone s'arrête seul si elle cesse
        self.pad_velocity = None
        self.pad_timer = QTimer(self)
        self.pad_timer.timeout.connect(self._pad_send)
        return box

    # ---------- Commandes (mêmes messages que ground/dashboard.py) ----------

    def _log(self, text, color=MUTED):
        stamp = time.strftime('%H:%M:%S')
        self.log_view.appendHtml(
            f'<span style="color:#4a5564">{stamp}</span>&nbsp;&nbsp;<span style="color:{color}">{text}</span>')

    def _send(self, topic, action, description, **fields):
        if self.node.send(topic, action, **fields):
            self._log(f'→ {description}', ACCENT)
            return True
        self._log(f'mqtt_bridge ou broker injoignable : « {description} » non envoyé', RED)
        return False

    def _confirm(self, question):
        return QMessageBox.question(self, 'Confirmation', question) == QMessageBox.Yes

    def _send_mode(self, mode):
        label = dict(topics.MODES)[mode]
        self._send(topics.MQTT_CMD, 'set_mode', f'MODE {label.upper()}', mode=mode)

    def _pad_press(self, velocity, arrow):
        self.pad_velocity = velocity
        if self._pad_send():
            self._log(f'→ MANUEL {arrow}  vx={velocity[0]:+.1f} vy={velocity[1]:+.1f} m/s  '
                      f'lacet={velocity[2]:+.1f} rad/s', ACCENT)
        self.pad_timer.start(int(1000 / MANUAL_RATE))

    def _pad_release(self):
        self.pad_timer.stop()
        self.pad_velocity = None
        self.node.send(topics.MQTT_CMD, 'set_velocity', vx=0.0, vy=0.0, yaw_rate=0.0)   # arrêt immédiat

    def _pad_send(self):
        """Envoie la consigne de la flèche appuyée ; pas de log à chaque envoi (5 par seconde)."""
        if self.pad_velocity is None:
            return False
        vx, vy, yaw_rate = self.pad_velocity
        if not self.node.send(topics.MQTT_CMD, 'set_velocity', vx=vx, vy=vy, yaw_rate=yaw_rate):
            self._log('mqtt_bridge ou broker injoignable : consigne manuelle non envoyée', RED)
            self._pad_release()
            return False
        return True

    def _send_takeoff(self):
        # Le décollage arme réellement les moteurs (une fois la radio en GUIDED)
        if self._confirm('Décoller ? Le drone armera les moteurs dès que la radio sera en GUIDED.'):
            self._send_mode('takeoff')

    def _send_hook(self, opened):
        state = 'hook_open' if opened else 'hook_close'
        self._send(topics.MQTT_CMD, 'set_hook', 'OUVRIR CROCHET' if opened else 'FERMER CROCHET', state=state)

    def _send_class(self, class_name, label):
        # La cible affichée est celle confirmée par le drone dans ses logs (_on_drone_log)
        self._send(topics.MQTT_CMD, 'set_class', f'CIBLE IA : {label}', class_name=class_name)

    def _on_drone_log(self, text):
        # mqtt_server confirme chaque cible, d'où qu'elle vienne (interface, dashboard du terminal)
        if text.startswith(CLASS_LOG_PREFIX):
            class_name = text[len(CLASS_LOG_PREFIX):].strip()
            self.target_class = dict(topics.TARGET_CLASSES).get(class_name, class_name)
            self._show_target()
            for target, tile in self.target_tiles.items():
                tile.set_state(target == class_name)
            for b in self.class_group.buttons():
                b.setChecked(b.text() == self.target_class)

    def _send_system(self, action, question):
        # Refusé par le drone s'il est armé ; confirmation comme dans le dashboard
        if self._confirm(question):
            self._send(topics.MQTT_SYSTEM, action, f'SYSTÈME : {action}')

    def _show_target(self):
        self.target_label.setText(f'Cible IA : <b>{self.target_class or "aucune envoyée"}</b>')
        self.target_label.setStyleSheet(f'color:{TEXT if self.target_class else MUTED}; padding-left:8px;')

    def _refresh_video_menu(self):
        available = self.node.image_topics()
        current = self.node.video_topic
        if current and current not in available:   # flux choisi muet : reste dans le menu
            available.append(current)
        if available == [self.video_menu.itemData(i) for i in range(self.video_menu.count())]:
            return
        self.video_menu.blockSignals(True)
        self.video_menu.clear()
        for topic in available:
            label = topics.VIDEO_LABELS.get(topic)
            self.video_menu.addItem(f'{label}  ({topic})' if label else topic, topic)
        self.video_menu.blockSignals(False)
        if current is None:   # premier remplissage : la vue IA si elle existe, sinon la caméra brute
            current = next((t for t in topics.VIDEO_PREFERRED if t in available), available[0] if available else None)
        if current is not None:
            self.video_menu.setCurrentIndex(available.index(current))
            self._on_video_changed()

    def _on_video_changed(self):
        topic = self.video_menu.currentData()
        if topic and topic != self.node.video_topic:
            self.node.select_video(topic)
            self.video.show_no_signal()

    # ---------- Rafraîchissement ----------

    def refresh(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        self._refresh_header()
        self._refresh_telemetry()
        self._refresh_window()
        self._refresh_mission()
        self._refresh_video()
        while self.node.pending_logs:
            kind, text = self.node.pending_logs.popleft()
            self._log(text, {'drone': TEXT, 'error': RED}.get(kind, MUTED))
            if kind == 'drone':
                self._on_drone_log(text)

    def _refresh_header(self):
        t, link = self.node.telemetry, self.node.link_state()
        self.link_pill.set(*{
            'broker': ('Pont MQTT / broker injoignable', RED),
            'waiting': ('En attente du drone', ORANGE),
            'ok': ('Liaison OK', GREEN),
            'lost': ('Liaison perdue', RED),
        }[link])
        if link != 'ok' or 'fcu_connected' not in t:
            self.fcu_pill.set('Pixhawk ?', MUTED)
        elif not t['fcu_connected']:
            self.fcu_pill.set('Pixhawk DÉCONNECTÉE', RED)
        else:
            armed = t.get('armed')
            self.fcu_pill.set(f"{t.get('fcu_mode') or '?'}  {'ARMÉ' if armed else 'désarmé'}",
                              ORANGE if armed else GREEN)
        if link != 'ok':
            self.robot_pill.set('Robot : état inconnu', MUTED)
        else:
            self.robot_pill.set('Robot connecté' if t.get('esp_connected') else 'Robot déconnecté',
                                GREEN if t.get('esp_connected') else RED)
        if link != 'ok':
            self.esp_pill.set('ESP32 ?', MUTED)
        else:
            self.esp_pill.set('ESP32 OK' if t.get('esp_connected') else 'ESP32 OFF',
                              GREEN if t.get('esp_connected') else MUTED)
        if 'flight_time_sec' in t:
            minutes, seconds = divmod(int(t['flight_time_sec']), 60)
            self.flight_clock.setText(f"Vol{' en cours' if t.get('armed') else ''}  {minutes}:{seconds:02d}")

    def _refresh_telemetry(self):
        t = self.node.telemetry
        if not t:
            return
        height = t.get('height')
        self.tiles['Hauteur (lidar)'].set('?' if height is None else f'{height:.2f} m',
                                          MUTED if height is None else TEXT)

        cpu = f"{t.get('cpu_percent', 0):.0f} %"
        if t.get('cpu_temp') is not None:
            cpu += f"  {t['cpu_temp']:.0f}°C"
        if t.get('undervoltage'):   # alimentation de la Pi trop faible
            self.tiles['CPU'].set(cpu + '  SOUS-TENSION', RED)
        else:
            self.tiles['CPU'].set(cpu, ORANGE if t.get('cpu_percent', 0) > 85 else TEXT)

        volts, pct = t.get('batt_v', -1), t.get('batt_pct', -1)
        if volts == -1:
            self.battery_bar.setValue(0)
            self.battery_text.setText('N/C')
            self.battery_text.setStyleSheet(f'color:{MUTED};')
            return
        color = MUTED if pct == -1 else RED if pct < 20 else ORANGE if pct < 40 else GREEN
        self.battery_bar.setValue(max(0, int(pct)))
        self.battery_bar.setStyleSheet(f'QProgressBar::chunk {{ background:{color}; border-radius:4px; }}')
        self.battery_text.setText(f'{volts:.1f} V' + ('' if pct == -1 else f'  ·  {pct:.0f} %'))
        self.battery_text.setStyleSheet(f'color:{color}; font-weight:600;')

    def _refresh_window(self):
        # Centre de la fenêtre vu par la caméra avant : cas (1, 2 en diagonale ou 4 ArUco) et coordonnées
        w, tile = self.node.window(), self.tiles['Centre fenêtre']
        if not w.get('cas'):
            tile.set('non calculé', MUTED)
            tile.label.setText('Centre fenêtre')
            return
        cas = {1: '1 ArUco', 2: '2 en diagonale', 4: '4 ArUco'}.get(w['cas'], f"{w['cas']} ArUco")
        # Repère optique (x droite, y bas, z devant) -> droite / haut / devant ; vert si 2 ou 4 ArUco
        tile.set(f"{w['x']:+.2f}  {-w['y']:+.2f}  {w['z']:.2f} m", GREEN if w['cas'] >= 2 else ORANGE)
        tile.label.setText(f'Centre fenêtre : droite / haut / devant  ·  calculé sur {cas}')

    def _refresh_mission(self):
        # État réel de main_node (« takeoff:MONTEE »), sinon le dernier mode demandé
        t = self.node.telemetry
        mission = t.get('mission') or ''
        mode, _, state = mission.partition(':')
        if not mode:
            mode, state = t.get('mode') or '', '?'
        for row in self.mode_rows:
            row.set_state((state or '?') if row.mode == mode else None)
        # Flèches actives seulement en mode manuel (sinon main_node ignorerait les consignes)
        manual = mode == 'manuel' and self.node.link_state() == 'ok'
        if self.pad_buttons[0].isEnabled() != manual:
            for b in self.pad_buttons:
                b.setEnabled(manual)
            if not manual and self.pad_velocity:
                self._pad_release()

    def _refresh_video(self):
        frame = self.node.latest_frame
        if frame is None:
            return
        t = self.node.telemetry
        lines = []
        if t.get('mission') or t.get('mode'):
            lines.append(f"MIS  {(t.get('mission') or t.get('mode')).upper()}")
        if t.get('height') is not None:
            lines.append(f"H    {t['height']:6.2f} m")
        if t.get('batt_v', -1) != -1:
            lines.append(f"BAT  {t['batt_v']:6.1f} V")
        self.video.hud_lines = lines
        self.video.show_frame(frame)


def main(args=None):
    rclpy.init(args=args)
    node = GroundControlNode()
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setStyleSheet(STYLESHEET)
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    window = MainWindow(node)
    window.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
