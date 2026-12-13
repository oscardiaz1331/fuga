from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (EqualsSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    detector = LaunchConfiguration('detector')
    # Los dos detectores leen el mismo yaml: size y el resto de parametros en un solo sitio
    params = [PathJoinSubstitution(
        [FindPackageShare('fuga_perception'), 'config', 'apriltag.yaml']),
        {'use_sim_time': True}]

    declare_detector = DeclareLaunchArgument(
        'detector', default_value='apriltag_ros',
        choices=['apriltag_ros', 'opencv', 'both'],
        description='apriltag_ros (paquete de ROS), opencv (AprilTagFinder de '
                    'fuga_perception) o both para compararlos: los dos a la vez, '
                    'con apriltag_ros publicando exit_tag_ros en vez de exit_tag')

    def apriltag_ros(extra_params, condition):
        return Node(
            package='apriltag_ros', executable='apriltag_node',
            parameters=params + extra_params,
            # El nodo espera image_rect; en Gazebo no hay distorsión, así que image_raw vale.
            # Relativos para que valgan dentro de un namespace (/r0/camera/...)
            remappings=[('image_rect', 'camera/image_raw'),
                        ('camera/camera_info', 'camera/camera_info')],
            condition=condition,
            output='screen')

    # Solo uno publica exit_tag, el frame que buscan los agentes
    apriltag_ros_only = apriltag_ros(
        [], IfCondition(EqualsSubstitution(detector, 'apriltag_ros')))
    # Con both, apriltag_ros cambia de frame para no pisar el de AprilTagFinder.
    # Va después del yaml en parameters, así que sustituye su tag.frames
    apriltag_ros_compare = apriltag_ros(
        [{'tag.frames': ['exit_tag_ros']}],
        IfCondition(EqualsSubstitution(detector, 'both')))

    opencv = Node(
        package='fuga_perception', executable='apriltag_finder',
        parameters=params,
        condition=IfCondition(PythonExpression(
            ["'", detector, "' in ('opencv', 'both')"])),
        output='screen')

    return LaunchDescription(
        [declare_detector, apriltag_ros_only, apriltag_ros_compare, opencv])
