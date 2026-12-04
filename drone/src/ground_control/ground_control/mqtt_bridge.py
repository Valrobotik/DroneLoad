"""Pont MQTT <-> ROS 2 de la station sol : le drone parle MQTT (mqtt_server), l'interface parle ROS.

Tout ce qu'échange la station sol passe ainsi par des topics ROS, visibles avec ros2 topic echo :
  drone/telemetry -> /ground/telemetry (std_msgs/String, JSON tel quel)
  drone/logs      -> /ground/logs      (std_msgs/String)
  /ground/cmd     -> drone/cmd         (std_msgs/String, JSON {"action": ...})
  /ground/system  -> drone/system      (std_msgs/String, JSON {"action": ...})
  /ground/broker  (std_msgs/Bool, chaque seconde) : broker MQTT joignable

Le drone n'a rien à changer : ce sont les mêmes messages que ground/dashboard.py.
"""
import json
import os

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from ground_control import topics


class MqttBridge(Node):

    def __init__(self):
        super().__init__('mqtt_bridge')
        self.declare_parameter('broker_ip', '127.0.0.1')
        self.declare_parameter('broker_port', 1883)
        self.broker = (self.get_parameter('broker_ip').value, self.get_parameter('broker_port').value)
        self.connected = False

        self.telemetry_pub = self.create_publisher(String, topics.ROS_TELEMETRY, 10)
        self.logs_pub = self.create_publisher(String, topics.ROS_LOGS, 100)
        self.broker_pub = self.create_publisher(Bool, topics.ROS_BROKER, 10)
        self.create_subscription(String, topics.ROS_CMD, lambda m: self._forward(topics.MQTT_CMD, m), 10)
        self.create_subscription(String, topics.ROS_SYSTEM, lambda m: self._forward(topics.MQTT_SYSTEM, m), 10)

        # Identifiant différent de celui du dashboard (PC_Dashboard) : les deux peuvent tourner ensemble
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, f'ground_bridge_{os.getpid()}')
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message
        self.client.connect_async(*self.broker, keepalive=10)   # reconnexion automatique par loop_start
        self.client.loop_start()
        self.create_timer(1.0, lambda: self.broker_pub.publish(Bool(data=self.connected)))
        self.get_logger().info(f'Broker MQTT : {self.broker[0]}:{self.broker[1]}')

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            self.get_logger().error(f'Connexion au broker refusée : {reason_code}')
            return
        self.connected = True
        client.subscribe([(topics.MQTT_TELEMETRY, 0), (topics.MQTT_LOGS, 0)])
        self.get_logger().info('Connecté au broker MQTT')

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        if self.connected:
            self.get_logger().warning('Broker MQTT perdu, reconnexion...')
        self.connected = False

    def _on_message(self, client, userdata, msg):
        text = msg.payload.decode('utf-8', errors='replace')
        pub = self.telemetry_pub if msg.topic == topics.MQTT_TELEMETRY else self.logs_pub
        pub.publish(String(data=text))

    def _forward(self, mqtt_topic, msg):
        """Commande ROS -> MQTT, après vérification du JSON (le drone ignorerait un message mal formé)."""
        try:
            json.loads(msg.data)['action']
        except (ValueError, KeyError, TypeError):
            self.get_logger().error(f'Commande ignorée, JSON {{"action": ...}} attendu : {msg.data}')
            return
        if not self.connected:
            self.get_logger().error(f'Broker injoignable, commande non envoyée : {msg.data}')
            return
        self.client.publish(mqtt_topic, msg.data)
        self.get_logger().info(f'{mqtt_topic} <- {msg.data}')

    def destroy_node(self):
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MqttBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
