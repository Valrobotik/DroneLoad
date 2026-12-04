"""Faux drone : imite mqtt_server et main_node (télémétrie, logs, commandes MQTT) et publie une vidéo,
pour tester la station sol sans simulation ni matériel.

Ne pas le lancer en même temps que le vrai code du drone (service drone de la simu, ou la Pi) :
deux drones répondraient sur le même broker.
"""

import json
import math
import os

import cv2
import numpy as np
import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from ground_control import topics

TAKEOFF_ALTITUDE = 1.0   # m, comme takeoff_altitude de drone.yaml
CLIMB_RATE = 0.5         # m/s
# Étapes simulées de chaque mode : (état, durée en s ; None = jusqu'au mode suivant)
SEQUENCES = {
    'attente': [('ATTENTE', None)],
    'takeoff': [('ATTENTE_GUIDED', 2.0), ('ARMEMENT', 1.5), ('MONTEE', None), ('STATIONNAIRE', None)],
    'land': [('LAND', 1.0), ('DESCENTE', None), ('POSE', None)],
    'epreuve1': [('RECHERCHE', 5.0), ('TROUVEE', None)],
    'epreuve2': [('SUIVI', None)],
    'manuel': [('ARRET', None)],
    'find_window': [('NON_IMPLEMENTE', None)],
    'cross_window': [('NON_IMPLEMENTE', None)],   # DEPLACEMENT tant que des set_velocity non nulles arrivent
}
MANUEL_DELAI = 0.5   # s sans set_velocity : arrêt, comme main_node


class FakeDrone(Node):

    def __init__(self):
        super().__init__('fake_drone')
        self.declare_parameter('broker_ip', '127.0.0.1')
        self.declare_parameter('broker_port', 1883)
        broker = (self.get_parameter('broker_ip').value, self.get_parameter('broker_port').value)

        self.bridge = CvBridge()
        self.t = 0.0
        self.mode, self.step, self.step_time = 'attente', 0, 0.0
        self.height = 0.0
        self.armed = False
        self.fcu_mode = 'STABILIZE'
        self.flight_time = 0.0
        self.battery = 1.0
        self.hook_open = False
        self.target_class = None
        self.manuel_time = -1.0   # self.t de la dernière set_velocity non nulle

        self.pub_raw = self.create_publisher(Image, topics.CAMERA_RAW, qos_profile_sensor_data)
        self.pub_annotated = self.create_publisher(Image, topics.CAMERA_ANNOTATED, qos_profile_sensor_data)

        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, f'fake_drone_{os.getpid()}')
        self.client.on_connect = lambda c, *_: c.subscribe([(topics.MQTT_CMD, 0), (topics.MQTT_SYSTEM, 0)])
        self.client.on_message = self._on_message
        self.client.connect_async(*broker, keepalive=10)
        self.client.loop_start()

        self.create_timer(0.1, self._tick)
        self.create_timer(1.0, self._telemetry)
        self.create_timer(1 / 15, self._video_tick)
        self._log(f'Faux drone prêt (broker {broker[0]}:{broker[1]})')

    @property
    def state(self):
        if self.mode == 'manuel' and self.t - self.manuel_time < MANUEL_DELAI:
            return 'DEPLACEMENT'
        return SEQUENCES[self.mode][self.step][0]

    def _log(self, text):
        self.get_logger().info(text)
        self.client.publish(topics.MQTT_LOGS, text)

    # --- Commandes (comme mqtt_server) ---
    def _on_message(self, client, userdata, msg):
        try:
            data = json.loads(msg.payload)
            action = data['action']
        except (ValueError, KeyError, TypeError):
            self._log(f'Erreur : message mal formé sur {msg.topic} : {msg.payload[:80]!r}')
            return
        if msg.topic == topics.MQTT_SYSTEM:
            if self.armed:
                self._log(f'Refusé : {action} impossible drone armé')
            else:
                self._log(f'(faux drone) {action} reçu, ignoré')
        elif action == 'set_mode' and data.get('mode') in SEQUENCES:
            self.mode, self.step, self.step_time = data['mode'], 0, 0.0
            self._log(f'Mode : {self.mode}')
        elif action == 'set_class' and data.get('class_name'):
            self.target_class = data['class_name']
            self._log(f'Cible IA (YOLO) changée : {self.target_class}')
        elif action == 'set_velocity':
            moving = self.mode == 'manuel' and (data.get('vx') or data.get('vy') or data.get('yaw_rate'))
            self.manuel_time = self.t if moving else -1.0
        elif action == 'set_hook' and data.get('state') in ('hook_open', 'hook_close'):
            self.hook_open = data['state'] == 'hook_open'
            self._log('Crochet ouvert' if self.hook_open else 'Crochet fermé')
        else:
            self._log(f'Erreur : commande inconnue ou invalide : {data}')

    # --- Simulation de main_node et de l'autopilote ---
    def _next_step(self):
        self.step += 1
        self.step_time = 0.0
        self._log(f'{self.mode}:{self.state}')

    def _tick(self):
        dt = 0.1
        self.t += dt
        self.step_time += dt
        sequence = SEQUENCES[self.mode]
        duration = sequence[self.step][1]
        if duration is not None and self.step_time >= duration:
            self._next_step()

        state = self.state
        if state == 'ATTENTE_GUIDED':
            self.fcu_mode = 'GUIDED'
        elif state == 'ARMEMENT':
            self.armed = True
        elif state == 'MONTEE':
            self.height = min(TAKEOFF_ALTITUDE, self.height + CLIMB_RATE * dt)
            if self.height >= TAKEOFF_ALTITUDE:
                self._next_step()
        elif state == 'LAND':
            self.fcu_mode = 'LAND'
        elif state == 'DESCENTE':
            self.height = max(0.0, self.height - CLIMB_RATE * dt)
            if self.height == 0.0:
                if self.armed:
                    self.armed = False
                    self._log('Vol terminé')
                self._next_step()
        elif state == 'TROUVEE' and self.step_time < dt and self.target_class:
            self.hook_open = True
            self._log(f'Cible trouvée : {self.target_class}, ouverture du crochet')

        if self.armed:
            self.flight_time += dt
            self.battery = max(0.0, self.battery - 0.0005)

    def _telemetry(self):
        telemetry = {
            'fps': 6, 'cam_fps': 15, 'hook_ready': True,
            'cpu_percent': round(40 + 10 * math.sin(self.t / 5), 1), 'cpu_temp': 55.0,
            'ram_percent': 31.0, 'undervoltage': False,
            'flight_time_sec': int(self.flight_time),
            'mode': self.mode, 'mission': f'{self.mode}:{self.state}',
            'fcu_connected': True, 'fcu_mode': self.fcu_mode, 'armed': self.armed,
            # Lidar : le MTF-01 voit le sol à 0,135 m drone posé
            'height': round(max(self.height, 0.135), 2),
            'batt_v': round(10.5 + 2.1 * self.battery, 2), 'batt_pct': round(100 * self.battery),
            'esp_connected': False,
        }
        self.client.publish(topics.MQTT_TELEMETRY, json.dumps(telemetry))

    # --- Vidéo ---
    def _make_frame(self):
        frame = np.zeros((480, 640, 3), np.uint8)
        frame[:] = (40, 110, 40)
        cx = int(320 + 200 * math.sin(self.t))
        cv2.circle(frame, (cx, 240), 40, (255, 255, 255), -1)
        cv2.putText(frame, 'CAMERA SOL (simulee)', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        cv2.putText(frame, f't = {self.t:.1f} s', (20, 460), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        return frame, cx

    def _video_tick(self):
        frame, cx = self._make_frame()
        stamp = self.get_clock().now().to_msg()
        raw = self.bridge.cv2_to_imgmsg(frame, encoding='rgb8')
        raw.header.stamp = stamp
        self.pub_raw.publish(raw)
        # Image annotée comme celle de vision.py : cadre et classe de la « détection »
        cv2.rectangle(frame, (cx - 50, 190), (cx + 50, 290), (255, 200, 0), 2)
        cv2.putText(frame, f'{self.target_class or "objet"} 0.87', (cx - 50, 180),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 200, 0), 2)
        annotated = self.bridge.cv2_to_imgmsg(frame, encoding='rgb8')
        annotated.header.stamp = stamp
        self.pub_annotated.publish(annotated)

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FakeDrone()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
