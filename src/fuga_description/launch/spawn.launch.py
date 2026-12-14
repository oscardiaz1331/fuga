import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, Command, LaunchConfiguration,
                                  NotSubstitution, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def render_bridge_config(robot_name, bridge_clock):
    """
    Escribe el bridge.yaml de este robot y devuelve su ruta.

    config/bridge.yaml es una plantilla con {robot} en los topics de Gazebo.
    Sin bridge_clock se quita /clock: con varios robots se puentea una sola vez
    """
    template = os.path.join(get_package_share_directory('fuga_description'),
                            'config', 'bridge.yaml')
    with open(template) as f:
        entries = yaml.safe_load(f.read().replace('{robot}', robot_name))
    if not bridge_clock:
        entries = [e for e in entries if e['ros_topic_name'] != '/clock']
    out = tempfile.NamedTemporaryFile(
        'w', prefix='bridge_%s_' % robot_name, suffix='.yaml', delete=False)
    with out:
        yaml.safe_dump(entries, out)
    return out.name


def generate_launch_description():
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    robot_name = LaunchConfiguration('robot_name')

    # Por defecto, centro de la celda (0, 0) del laberinto (celdas de 1 m).
    # bringup.launch.py los calcula a partir de start_x/start_y
    declare_x = DeclareLaunchArgument('x', default_value='0.5')
    declare_y = DeclareLaunchArgument('y', default_value='0.5')
    declare_rviz = DeclareLaunchArgument('rviz', default_value='true')
    declare_rviz_frame = DeclareLaunchArgument(
        'rviz_frame', default_value='odom',
        description='Fixed Frame de RViz. map solo si hay SLAM: sin el frame map RViz '
                    'no puede colocar el scan y lo descarta (queue is full)')
    declare_robot_name = DeclareLaunchArgument(
        'robot_name', default_value='fuga',
        description='Nombre del modelo en Gazebo y prefijo de sus topics de '
                    'Gazebo. Unico por robot (multi.launch.py usa r0, r1...)')
    declare_keyboard = DeclareLaunchArgument(
        'keyboard', default_value='true',
        description='Teleoperacion con el Key Publisher de la GUI. false con '
                    'varios robots: los moveria a todos a la vez')
    declare_headless = DeclareLaunchArgument(
        'headless', default_value='false',
        description='true si Gazebo va sin GUI: no hay camara que mover')
    declare_follow = DeclareLaunchArgument(
        'follow_camera', default_value='true',
        description='La camara de la GUI sigue al robot. false con varios '
                    'robots: solo puede seguir a uno')
    declare_bridge_clock = DeclareLaunchArgument(
        'bridge_clock', default_value='true',
        description='Puentear /clock. false con varios robots: '
                    'multi.launch.py lo puentea una sola vez')

    # Expande el xacro a URDF al lanzar, asi siempre se usa la version instalada.
    # robot_name pone el nombre del robot delante de los topics de Gazebo
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution(
            [FindPackageShare('fuga_description'), 'urdf', 'fuga.urdf.xacro']),
            ' robot_name:=', robot_name,
            ' keyboard:=', LaunchConfiguration('keyboard')]),
        value_type=str)

    # Publica en TF los links del robot: los fixed desde el URDF y las ruedas a
    # partir de /joint_states. use_sim_time porque los mensajes llegan con la
    # hora de Gazebo (/clock); sin el los descartaria por antiguos
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen')

    # Launch de ros_gz_sim que hace dos cosas: crea el robot en el Gazebo que ya
    # este corriendo (p. ej. maze.launch.py), leyendo el modelo de
    # /robot_description, y arranca el puente Gazebo <-> ROS con los topics,
    # tipos y sentidos del YAML. z = wheel_r + 1 cm para que caiga sobre las
    # ruedas sin atravesar el suelo.
    # En OpaqueFunction porque el YAML del puente se genera con el nombre del
    # robot, que solo se conoce al lanzar
    def spawn_and_bridge(context):
        name = robot_name.perform(context)
        bridge_clock = LaunchConfiguration('bridge_clock').perform(context)
        config_file = render_bridge_config(name, bridge_clock.lower() == 'true')
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch',
                 'ros_gz_spawn_model.launch.py'])),
            launch_arguments={
                'entity_name': name,
                'topic': 'robot_description',
                'x': x, 'y': y, 'z': '0.05',
                'bridge_name': name + '_bridge',
                'config_file': config_file,
            }.items())]

    # Cuando el robot ya existe, pide a la GUI de Gazebo que la camara lo siga
    # (plugin CameraTracking, cargado por defecto). El offset es la posicion de
    # la camara respecto al robot: detras y por encima para verlo desde arriba.
    # El nodo create esta dentro del include y no se puede referenciar, asi que
    # se reconoce por el nombre del ejecutable
    def is_create(action):
        return getattr(action, 'node_executable', None) == 'create'

    follow_requests = [
        ExecuteProcess(cmd=[
            'gz', 'service', '-s', '/gui/follow/offset',
            '--reqtype', 'gz.msgs.Vector3d', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', 'x: -1.5, y: 0, z: 2'],
            output='screen'),
        ExecuteProcess(cmd=[
            'gz', 'service', '-s', '/gui/follow',
            '--reqtype', 'gz.msgs.StringMsg', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', ['data: "', robot_name, '"']],
            output='screen'),
    ]
    # Sin GUI estos servicios no existen y cada uno esperaria 5 s para nada
    follow_condition = IfCondition(AndSubstitution(
        LaunchConfiguration('follow_camera'),
        NotSubstitution(LaunchConfiguration('headless'))))
    follow_camera = RegisterEventHandler(
        OnProcessExit(target_action=is_create, on_exit=follow_requests),
        condition=follow_condition)

    # RViz con RobotModel, TF y LaserScan. use_sim_time para que acepte los
    # mensajes con la hora de Gazebo; sin el descarta TF y scan por antiguos
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', PathJoinSubstitution(
            [FindPackageShare('fuga_description'), 'config', 'fuga.rviz']),
            '-f', LaunchConfiguration('rviz_frame')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        declare_x,
        declare_y,
        declare_rviz,
        declare_rviz_frame,
        declare_headless,
        declare_robot_name,
        declare_keyboard,
        declare_follow,
        declare_bridge_clock,
        robot_state_publisher,
        follow_camera,
        OpaqueFunction(function=spawn_and_bridge),
        rviz,
    ])
