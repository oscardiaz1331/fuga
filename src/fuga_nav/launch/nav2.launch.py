from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Por defecto, el YAML de este paquete (radio del robot, alturas del
    # collision_monitor). Se puede cambiar para probar otros sin recompilar
    declare_params = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('fuga_nav'), 'config', 'nav2_params.yaml']),
        description='YAML de parametros de Nav2')
    # El namespace de los nodos lo pone quien incluye este launch, con
    # PushRosNamespace. Este argumento solo hace que navigation_launch.py meta
    # los parametros bajo esa clave (r0: {bt_navigator: ...}), porque las claves
    # del YAML se comparan con el nombre completo del nodo (/r0/bt_navigator)
    declare_namespace = DeclareLaunchArgument(
        'namespace', default_value='',
        description='Namespace en el que van los nodos (p. ej. r0), sin /')

    # navigation_launch.py y no bringup_launch.py: este ultimo anade map_server
    # y AMCL, que chocarian con SLAM (ya publica /map y map -> odom).
    # use_sim_time porque scan y TF llevan la hora de Gazebo (/clock).
    # navigation_launch.py ya remapea /tf -> tf en sus nodos
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('nav2_bringup'), 'launch',
             'navigation_launch.py'])),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            'namespace': LaunchConfiguration('namespace'),
            'use_sim_time': 'true',
        }.items())

    return LaunchDescription([
        declare_params,
        declare_namespace,
        nav2,
    ])
