"""Lanza la simulación (rv_gazebo) y el nodo de percepción con el YAML de parámetros.

Uso:  ros2 launch rv_perception percepcion.launch.py [mundo:=pista_ovalada.sdf] [gui:=false] [params:=<ruta.yaml>]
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
    compartido = get_package_share_directory("rv_perception")
    gazebo = get_package_share_directory("rv_gazebo")
    return LaunchDescription([
        DeclareLaunchArgument("mundo", default_value="pista_ovalada.sdf", description="Mundo en rv_gazebo/worlds"),
        DeclareLaunchArgument("gui", default_value="false", description="Gazebo con interfaz gráfica"),
        DeclareLaunchArgument("params", default_value=os.path.join(compartido, "config", "percepcion.yaml"),
                              description="YAML de parámetros de percepción"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo, "launch", "simulacion.launch.py")),
            launch_arguments={"mundo": LaunchConfiguration("mundo"), "gui": LaunchConfiguration("gui")}.items()),
        Node(package="rv_perception", executable="nodo_percepcion", name="nodo_percepcion", output="screen",
             parameters=[LaunchConfiguration("params"), {"use_sim_time": True}]),
    ])
