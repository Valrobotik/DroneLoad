"""Crochet du largage simulé : /hook/cmd (true = ouvert) -> l'objet accroché sous le drone tombe dans Gazebo.

Lancé par le service crochet de sim/compose.yml (par chemin, sans colcon build). Le code du drone est le même
qu'en réel : le nœud servo (mock:=true en simu) reçoit /hook/cmd et ne fait que le journaliser ; ce script
écoute le même topic et joue le rôle du servo et de la mécanique.

- true (ouvert) : /sim/crochet/detach (pont vers Gazebo, sim/bridge.yaml) : le joint détachable du modèle du
  drone est supprimé, l'objet tombe avec la physique de Gazebo ;
- false (fermé) : rien. Un crochet qui se referme ne rattrape pas l'objet tombé : on le raccroche en le
  remettant sous le drone au départ, comme le cube placé à la main en zone A (sim/scripts/reset_drone.sh).
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty


class CrochetSim(Node):
    def __init__(self):
        super().__init__('crochet_sim')
        self.detach_pub = self.create_publisher(Empty, '/sim/crochet/detach', 10)
        self.create_subscription(Bool, '/hook/cmd', self._on_cmd, 10)
        self.get_logger().info('Crochet simulé : /hook/cmd -> /sim/crochet/detach')

    def _on_cmd(self, msg):
        if msg.data:
            self.detach_pub.publish(Empty())
            self.get_logger().info('Crochet ouvert : objet lâché')
        else:
            self.get_logger().info('Crochet fermé (l\'objet tombé n\'est pas rattrapé)')


def main():
    rclpy.init()
    node = CrochetSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
