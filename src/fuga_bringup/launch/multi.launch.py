"""N robots, cada uno en su laberinto, en un solo Gazebo.

Ejemplos:
  ros2 launch fuga_bringup multi.launch.py n:=3
  ros2 launch fuga_bringup multi.launch.py n:=3 agent:=wall_follower,pledge,wall_follower
  ros2 launch fuga_bringup multi.launch.py n:=2 agent:=frontier_explorer detector:=opencv
  # Cada robot lanza SLAM, Nav2 y AprilTag segun su agente (AGENT_STACKS en
  # bringup.launch.py). Se pueden forzar: slam:=true, apriltag:=false...
  # Experimento: todos en el namespace raiz, para ver como chocan
  ros2 launch fuga_bringup multi.launch.py n:=2 namespaced:=false

Robot i:
  - laberinto en <folder>/r<i> (maze.sdf, meta.yaml...), metido en el mundo
    comun con nombres maze_r<i>, exit_tags_r<i>... y desplazado offset_i
  - modelo r<i> en Gazebo (topics de Gazebo r<i>/lidar, r<i>/odom...)
  - nodos ROS en el namespace /r<i>, con /tf y /tf_static remapeados a
    /r<i>/tf y /r<i>/tf_static: cada robot tiene su propio arbol de TF

No lanza juez: cada ejecucion acaba con Ctrl+C.
"""
import importlib.util
import os
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

# include(), kill_gz() y gz_running() de bringup.launch.py, que esta en esta
# misma carpeta (tambien una vez instalado). Asi no se duplican
_spec = importlib.util.spec_from_file_location(
    'fuga_bringup_common',
    os.path.join(os.path.dirname(os.path.abspath(__file__)), 'bringup.launch.py'))
common = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(common)

# Lado de una celda en metros (kCell en maze_export/export.hpp)
CELL = 1.0


def compute_offsets(n, width, gap):
    """Posicion (x, y) del origen del laberinto de cada robot en el mundo.

    Es el unico sitio donde se calculan: con ellos se colocan los laberintos y
    los robots, y son lo que necesita el arbitro para pasar ground_truth/pose
    (coordenadas del mundo) a las de su meta.yaml (restando el offset)
    """
    spacing = width * CELL + gap
    return [(i * spacing, 0.0) for i in range(n)]


def parse_agents(text, n):
    """Agente de cada robot: 'pledge' (el mismo para todos) o 'a,b,c' (uno cada uno)."""
    agents = [a.strip() for a in text.split(',')]
    if len(agents) == 1:
        agents *= n
    if len(agents) != n:
        raise RuntimeError('agent tiene %d agentes y n es %d' % (len(agents), n))
    return agents


def generate_maze(folder, maze, seed):
    """Ejecuta maze2world (genera maze.sdf, meta.yaml...) y espera a que acabe."""
    exe = os.path.join(get_package_prefix('maze_export'), 'lib', 'maze_export',
                       'maze2world')
    cmd = [exe, '--ros-args',
           '-p', 'folder:=' + folder,
           '-p', 'width:=' + maze['width'],
           '-p', 'height:=' + maze['height'],
           '-p', 'difficulty:=' + maze['difficulty'],
           '-p', 'seed:=' + str(seed),
           '-p', 'start_x:=' + maze['start_x'],
           '-p', 'start_y:=' + maze['start_y'],
           # float(): con step:=1 ROS lo leeria como int y maze2world lo rechazaria
           '-p', 'step_size:=' + repr(float(maze['step']))]
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError('maze2world ha fallado para %s:\n%s'
                           % (folder, result.stdout + result.stderr))


def combine_worlds(folders, offsets, out_path):
    """Un solo mundo con los modelos de cada maze.sdf, renombrados y desplazados.

    Del primero se toman fisica, plugins y luz. De cada laberinto i, sus modelos
    (ground_plane, maze, exit_tags) con sufijo _r<i> y su offset sumado a la
    pose. El plano del suelo es infinito: solo se deja la colision del primero,
    los demas son solo el visual (coplanares, darian contactos duplicados)
    """
    base = ET.parse(os.path.join(folders[0], 'maze.sdf'))
    world = base.getroot().find('world')
    for model in world.findall('model'):
        world.remove(model)

    for i, (folder, (ox, oy)) in enumerate(zip(folders, offsets)):
        maze_world = ET.parse(os.path.join(folder, 'maze.sdf')).getroot().find('world')
        for model in maze_world.findall('model'):
            name = model.get('name')
            model.set('name', '%s_r%d' % (name, i))
            pose = model.find('pose')
            if pose is None:
                pose = ET.Element('pose')
                pose.text = '0 0 0 0 0 0'
                model.insert(0, pose)
            values = [float(v) for v in pose.text.split()]
            values[0] += ox
            values[1] += oy
            pose.text = ' '.join('%g' % v for v in values)
            if name == 'ground_plane' and i > 0:
                for link in model.findall('link'):
                    for collision in link.findall('collision'):
                        link.remove(collision)
            world.append(model)

    base.write(out_path, xml_declaration=True, encoding='utf-8')


def generate_launch_description():
    maze_args = {'width': '10', 'height': '10', 'difficulty': '10', 'seed': '0',
                 'start_x': '0', 'start_y': '0', 'rtf': '1.0', 'step': '0.001'}
    declare_args = [DeclareLaunchArgument(name, default_value=value)
                    for name, value in maze_args.items()]
    declare_args += [
        DeclareLaunchArgument('n', default_value='3', description='Numero de robots'),
        DeclareLaunchArgument(
            'folder', default_value='/tmp/maze_multi',
            description='Cada laberinto va en <folder>/r<i>; el mundo comun en '
                        '<folder>/world.sdf'),
        DeclareLaunchArgument(
            'gap', default_value='12.0',
            description='Metros libres entre un laberinto y el siguiente. Por '
                        'encima del alcance del lidar (10 m) para que ningun '
                        'robot vea el laberinto de otro por las salidas'),
        DeclareLaunchArgument(
            'agent', default_value='wall_follower',
            description='Un agente para todos (wall_follower, pledge, '
                        'frontier_explorer, none) o uno por robot separados '
                        'por comas: wall_follower,pledge,none'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'wait_for_start', default_value='false',
            description='true: los agentes esperan quietos a que el arbitro '
                        'de la salida (/race_status en RUNNING)'),
        DeclareLaunchArgument(
            'namespaced', default_value='true',
            description='false para el experimento: todos los nodos en el '
                        'namespace raiz, sin remapear /tf'),
        # slam, nav2, apriltag: auto por defecto, cada robot lanza lo que use
        # su agente (AGENT_STACKS en bringup.launch.py)
        *common.declare_stack_args(),
        DeclareLaunchArgument(
            'detector', default_value='apriltag_ros',
            choices=['apriltag_ros', 'opencv', 'both']),
    ]

    def start(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)

        def flag(name):
            return arg(name).lower() == 'true'

        if common.gz_running():
            raise RuntimeError(
                'Ya hay un Gazebo corriendo, de un bringup anterior que no se '
                "cerro bien. Verlo: pgrep -fa 'gz sim'. Cerrarlo: "
                "pkill -f '%s'" % common.GZ_PATTERN)

        n = int(arg('n'))
        if n < 1:
            raise RuntimeError('n tiene que ser >= 1')
        agents = parse_agents(arg('agent'), n)
        # Antes de generar nada: asi un agente mal escrito falla al momento
        stacks = [common.resolve_stacks(a, context) for a in agents]

        maze = {name: arg(name) for name in maze_args}
        folder = arg('folder')
        namespaced = flag('namespaced')
        offsets = compute_offsets(n, int(maze['width']), float(arg('gap')))

        # 1) Laberintos: uno por robot, cada uno en su carpeta. Con seed:=0
        # cada uno sale al azar; con otra seed todos son el mismo laberinto
        folders = [os.path.join(folder, 'r%d' % i) for i in range(n)]
        seed = int(maze['seed'])
        for maze_folder in folders:
            generate_maze(maze_folder, maze, seed)
        world_path = os.path.join(folder, 'world.sdf')
        combine_worlds(folders, offsets, world_path)

        # 2) Un solo Gazebo con todos. -z = pasos de fisica por segundo real,
        # como en maze.launch.py
        rtf, step = float(maze['rtf']), float(maze['step'])
        if rtf <= 0:
            raise RuntimeError("rtf tiene que ser un numero > 0, no '%s'" % rtf)
        gz_args = '-r -v 3 -z %d ' % round(rtf / step)
        if flag('headless'):
            gz_args += '-s '
        actions = [common.include('ros_gz_sim', 'gz_sim.launch.py',
                                  {'gz_args': gz_args + world_path})]

        # /clock una sola vez, en el namespace raiz: es donde lo leen todos
        # los nodos con use_sim_time, esten en el namespace que esten
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen'))

        def in_robot_ns(name, robot_actions):
            """Grupo con el namespace del robot y /tf remapeado.

            tf2 publica y escucha en /tf y /tf_static, nombres absolutos que el
            namespace no cambia. SetRemap se aplica a todos los nodos del grupo,
            tambien a los de los launches incluidos (slam_toolbox no remapea tf
            por su cuenta)
            """
            if not namespaced:
                return GroupAction(robot_actions)
            return GroupAction([PushRosNamespace(name),
                                SetRemap(src='/tf', dst='tf'),
                                SetRemap(src='/tf_static', dst='tf_static'),
                                *robot_actions])

        # 3) Robots
        start_x, start_y = float(maze['start_x']), float(maze['start_y'])
        for i, ((ox, oy), agent, robot_stacks) in enumerate(
                zip(offsets, agents, stacks)):
            name = 'r%d' % i
            actions.append(LogInfo(msg='%s: %s, %s' % (
                name, agent,
                ', '.join(s for s in common.STACKS if s in robot_stacks)
                or 'sin extras')))
            # Centro de la celda de start (+0.5) en su laberinto (+offset)
            spawn = common.include('fuga_description', 'spawn.launch.py', {
                'robot_name': name,
                'x': str(start_x + 0.5 + ox),
                'y': str(start_y + 0.5 + oy),
                'headless': arg('headless'),
                'rviz': 'false',
                'follow_camera': 'false',
                'keyboard': 'false',
                'bridge_clock': 'false',
            })
            actions.append(in_robot_ns(name, [spawn]))

            # Lo que usa su agente, con el robot ya creado (como en bringup)
            after_spawn = []
            if 'slam' in robot_stacks:
                after_spawn.append(common.include('fuga_slam', 'slam.launch.py', {}))
            if 'nav2' in robot_stacks:
                after_spawn.append(common.include(
                    'fuga_nav', 'nav2.launch.py',
                    {'namespace': name if namespaced else ''}))
            if 'apriltag' in robot_stacks:
                after_spawn.append(common.include(
                    'fuga_perception', 'apriltag.launch.py',
                    {'detector': arg('detector')}))
            if agent != 'none':
                after_spawn.append(Node(
                    package='fuga_agents', executable='fuga_agents',
                    arguments=[agent],
                    parameters=[{'use_sim_time': True,
                                 'require_exit_tag': 'apriltag' in robot_stacks,
                                 'wait_for_start': flag('wait_for_start')}],
                    output='screen'))
            if not after_spawn:
                continue

            if namespaced:
                # Cuando sale el create de este robot. Se distingue de los demas
                # por el namespace. Lo que devuelve un event handler no hereda
                # el namespace del grupo donde se registro: por eso va en su
                # propio in_robot_ns
                def is_my_create(action, ns='/' + name):
                    return (getattr(action, 'node_executable', None) == 'create'
                            and getattr(action, 'expanded_node_namespace', None) == ns)
                actions.append(RegisterEventHandler(OnProcessExit(
                    target_action=is_my_create,
                    on_exit=[in_robot_ns(name, after_spawn)])))
            else:
                # Sin namespace todos los create son iguales y no se sabe cual
                # es de quien: se arranca ya (habra avisos hasta que salga el robot)
                actions.append(in_robot_ns(name, after_spawn))

        actions.append(LogInfo(msg='Offsets de los laberintos: ' + ', '.join(
            'r%d (%.1f, %.1f)' % (i, ox, oy) for i, (ox, oy) in enumerate(offsets))))

        # 4) Al salir Gazebo, matar sus restos (server/gui)
        actions.append(RegisterEventHandler(OnProcessExit(on_exit=common.kill_gz)))
        return actions

    return LaunchDescription([*declare_args, OpaqueFunction(function=start)])
