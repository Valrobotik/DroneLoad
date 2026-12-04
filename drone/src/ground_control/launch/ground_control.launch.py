"""Lance la station sol : pont MQTT <-> ROS (mqtt_bridge) et interface graphique.

  ros2 launch ground_control ground_control.launch.py                          # simu (broker local)
  ros2 launch ground_control ground_control.launch.py broker_ip:=192.168.31.10 # drone réel : IP de la Pi
  ros2 launch ground_control ground_control.launch.py fake_drone:=true         # sans drone : faux drone

La fenêtre s'ouvre sur l'écran du PC (:0) ; display:=:1 pour la GUI web de la simu. Depuis un conteneur,
l'écran du PC doit accepter root : xhost +SI:localuser:root (fait par sim/run.sh).
Ne pas utiliser fake_drone:=true quand le vrai code du drone tourne (deux drones sur le même broker).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    config = os.path.join(get_package_share_directory('ground_control'), 'config', 'ground_control.yaml')
    params = [config]
    broker_ip = LaunchConfiguration('broker_ip').perform(context)
    if broker_ip:
        params.append({'broker_ip': broker_ip})
    display = LaunchConfiguration('display').perform(context) or os.environ.get('DISPLAY') or ':0'
    return [
        Node(package='ground_control', executable='mqtt_bridge', name='mqtt_bridge',
             parameters=params, output='screen'),
        Node(package='ground_control', executable='ground_control_gui', name='ground_control_gui',
             parameters=params, output='screen', additional_env={'DISPLAY': display}),
        Node(package='ground_control', executable='fake_drone', name='fake_drone',
             parameters=params, output='screen',
             condition=IfCondition(LaunchConfiguration('fake_drone'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake_drone', default_value='false',
                              description='Lance aussi un faux drone pour tester l\'interface'),
        DeclareLaunchArgument('broker_ip', default_value='',
                              description='Broker MQTT du drone (vide : celui de config/ground_control.yaml)'),
        DeclareLaunchArgument('display', default_value='',
                              description='Écran de la fenêtre (vide : $DISPLAY, sinon :0, l\'écran du PC)'),
        OpaqueFunction(function=nodes),
    ])
