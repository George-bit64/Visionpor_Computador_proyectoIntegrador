"""Demostración completa del lazo: simulación (rv_gazebo) + percepción + detector de obstáculo + control.

Uso:  ros2 launch rv_control demo.launch.py [mundo:=pista_ovalada.sdf] [gui:=false]
          [params_percepcion:=<ruta.yaml>] [params_control:=<ruta.yaml>]

NO lanza ``avance_constante`` (nodo_control es el único publicador de /cmd_vel) ni el evaluador de métricas, que se
ejecuta aparte con ``herramientas/evaluador_metricas.py``. Todos los nodos usan ``use_sim_time``.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Construye la descripción de lanzamiento. Sin entradas; salida: LaunchDescription."""
    control = get_package_share_directory("rv_control")
    percepcion = get_package_share_directory("rv_perception")
    gazebo = get_package_share_directory("rv_gazebo")
    sim_time = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("mundo", default_value="pista_ovalada.sdf", description="Mundo en rv_gazebo/worlds"),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo con interfaz gráfica"),
        DeclareLaunchArgument("params_percepcion", default_value=os.path.join(percepcion, "config", "percepcion.yaml"),
                              description="YAML de nodo_percepcion y nodo_obstaculo"),
        DeclareLaunchArgument("params_control", default_value=os.path.join(control, "config", "control.yaml"),
                              description="YAML de nodo_control"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo, "launch", "simulacion.launch.py")),
            launch_arguments={"mundo": LaunchConfiguration("mundo"), "gui": LaunchConfiguration("gui")}.items()),
        Node(package="rv_perception", executable="nodo_percepcion", name="nodo_percepcion", output="screen",
             parameters=[LaunchConfiguration("params_percepcion"), sim_time]),
        Node(package="rv_perception", executable="nodo_obstaculo", name="nodo_obstaculo", output="screen",
             parameters=[LaunchConfiguration("params_percepcion"), sim_time]),
        Node(package="rv_control", executable="nodo_control", name="nodo_control", output="screen",
             parameters=[LaunchConfiguration("params_control"), sim_time]),
    ])
