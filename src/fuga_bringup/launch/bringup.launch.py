import re
import subprocess
import time

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetLaunchConfiguration, Shutdown)
from launch.event_handlers import OnProcessExit
import launch.logging
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, arguments):
    """IncludeLaunchDescription de <package>/launch/<launch_file>."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=arguments.items())


def is_create(action):
    """True para el nodo create de spawn.launch.py (mete el robot en Gazebo).

    Esta dentro de un include, asi que no hay variable con la que apuntarlo y
    se reconoce por el nombre del ejecutable (mismo truco que la camara de
    spawn.launch.py)
    """
    return getattr(action, 'node_executable', None) == 'create'


# Regex de pgrep/pkill para Gazebo: casa con el envoltorio (ruby .../gz sim) y
# con sus hijos (gz sim server, gz sim gui). Exige que gz vaya al principio o
# tras '/': asi no casa con una shell que tenga el texto "gz sim" en un comando
GZ_PATTERN = '(^|/)gz sim( |$)'


def gz_running():
    """True si queda algun proceso de Gazebo vivo."""
    return subprocess.run(['pgrep', '-f', GZ_PATTERN],
                          stdout=subprocess.DEVNULL).returncode == 0


def kill_gz(event, context):
    """Mata lo que quede de Gazebo cuando sale su proceso.

    gz_sim.launch.py lanza sh -> ruby gz sim -> {server, gui}. Al cerrar, el
    launch solo mata el primero y server y gui siguen vivos: el siguiente
    bringup meteria el robot en ese Gazebo viejo, con otro laberinto. Se puede
    matar por patron porque start() comprueba que no habia ningun Gazebo antes
    de lanzar el nuestro.
    """
    if not re.search(GZ_PATTERN, ' '.join(event.cmd)):
        return None  # Ha salido otro proceso
    if not gz_running():
        return None
    launch.logging.get_logger('bringup').info(
        'Gazebo ha dejado procesos vivos (server/gui): cerrandolos')
    subprocess.run(['pkill', '-INT', '-f', GZ_PATTERN])
    for _ in range(30):  # Hasta 3 s para cerrarse bien
        if not gz_running():
            return None
        time.sleep(0.1)
    subprocess.run(['pkill', '-KILL', '-f', GZ_PATTERN])
    launch.logging.get_logger('bringup').warning(
        'Gazebo no se cerraba: matado con SIGKILL')
    return None


# Lo que se lanza ademas del robot, segun el agente. Comun a bringup y multi.
# needs: sin ello el agente no funciona. wants: lo usa si esta, pero funciona
# sin ello (todos miran la TF exit_tag para salir; sin detector salen a ciegas)
STACKS = ('slam', 'nav2', 'apriltag')
AGENT_STACKS = {
    'wall_follower': {'needs': set(), 'wants': {'apriltag'}},
    'pledge': {'needs': set(), 'wants': {'apriltag'}},
    'frontier_explorer': {'needs': {'slam', 'nav2'}, 'wants': {'apriltag'}},
    # N9: grafo de celdas con lidar y odometria, sin SLAM ni Nav2. Sin tags: las
    # salidas las encuentra con el propio grafo
    'graph_explorer': {'needs': set(), 'wants': set()},
    # N9: politica aprendida en tools/fuga_rl (solo si fuga_agents tiene ONNX Runtime)
    'policy_agent': {'needs': set(), 'wants': {'apriltag'}},
    'none': {'needs': set(), 'wants': set()},
}
# Nav2 necesita el /map y la TF map -> odom que publica SLAM
STACK_NEEDS = {'nav2': {'slam'}}


def declare_stack_args():
    """slam, nav2 y apriltag: auto (lo que use el agente), true o false."""
    descriptions = {
        'slam': 'slam_toolbox. Con true y cualquier agente, el juez guarda el '
                'mapa y su IoU',
        'nav2': 'Nav2 (arrastra slam). Ojo con true y wall_follower o pledge: '
                'tambien publican en cmd_vel',
        'apriltag': 'Deteccion del tag de las salidas (detector:=...)',
    }
    return [DeclareLaunchArgument(
        stack, default_value='auto', choices=['auto', 'true', 'false'],
        description=descriptions[stack] + '. auto: solo si el agente lo usa')
        for stack in STACKS]


def resolve_stacks(agent, context):
    """Conjunto de STACKS a lanzar para este agente.

    auto lo decide AGENT_STACKS; true y false lo fuerzan. Falla si se quita
    algo que el agente necesita, y anade lo que necesite otro stack (nav2 ->
    slam) salvo que se haya quitado a mano
    """
    if agent not in AGENT_STACKS:
        raise RuntimeError("Agente desconocido '%s'. Opciones: %s"
                           % (agent, ', '.join(AGENT_STACKS)))
    needs = AGENT_STACKS[agent]['needs']
    wants = AGENT_STACKS[agent]['wants']
    choice = {stack: LaunchConfiguration(stack).perform(context).lower()
              for stack in STACKS}

    enabled = set()
    for stack in STACKS:
        if choice[stack] == 'false' and stack in needs:
            raise RuntimeError('%s necesita %s: quita %s:=false'
                               % (agent, stack, stack))
        if choice[stack] == 'true' or (choice[stack] == 'auto'
                                       and stack in needs | wants):
            enabled.add(stack)

    for stack in list(enabled):
        for dep in STACK_NEEDS.get(stack, ()):
            if dep in enabled:
                continue
            if choice[dep] == 'false':
                raise RuntimeError('%s necesita %s: quita %s:=false'
                                   % (stack, dep, dep))
            enabled.add(dep)
    return enabled


def generate_launch_description():
    # Argumentos de cada launch incluido, reexpuestos aqui con los mismos
    # nombres y valores por defecto para poder cambiarlos desde bringup
    maze_args = {'folder': '/tmp/maze', 'width': '10', 'height': '10',
                 'difficulty': '10', 'seed': '0', 'start_x': '0', 'start_y': '0',
                 'rtf': '1.0', 'step': '0.001', 'headless': 'false'}
    spawn_args = {'rviz': 'true'}

    declare_args = [DeclareLaunchArgument(name, default_value=value)
                    for name, value in {**maze_args, **spawn_args}.items()]
    declare_agent = DeclareLaunchArgument(
        'agent', default_value='wall_follower',
        description='wall_follower, pledge, frontier_explorer, graph_explorer, '
                    'policy_agent o none para no lanzar agente ni juez (p. ej. '
                    'para mover el robot con teleop). SLAM, Nav2 y AprilTag se lanzan segun lo que use '
                    '(AGENT_STACKS)')
    declare_results = DeclareLaunchArgument(
        'results',
        default_value=PathJoinSubstitution([LaunchConfiguration('folder'),
                                            'results.csv']),
        description='CSV donde el juez anade una fila por ejecucion')
    declare_maps = DeclareLaunchArgument(
        'maps',
        default_value=PathJoinSubstitution([LaunchConfiguration('folder'),
                                            'maps']),
        description='Carpeta donde el juez guarda el mapa SLAM al terminar '
                    '(si hay SLAM) y su IoU frente a maze.pgm')
    declare_detector = DeclareLaunchArgument(
        'detector', default_value='apriltag_ros',
        choices=['apriltag_ros', 'opencv', 'both'],
        description='Detector de AprilTags con apriltag:=true: apriltag_ros, '
                    'opencv (AprilTagFinder de fuga_perception) o both para '
                    'compararlos (los agentes usan el de opencv; apriltag_ros '
                    'publica exit_tag_ros)')
    agent = LaunchConfiguration('agent')

    # 1) Mundo: genera el laberinto y abre Gazebo con el
    maze = include('maze_export', 'maze.launch.py',
                   {name: LaunchConfiguration(name) for name in maze_args})

    # 2) Robot y puente. Puede arrancar a la vez que el mundo: el nodo create
    # repite la peticion a Gazebo hasta que este responde
    # La posicion sale de start_x/start_y, los mismos que recibe maze2world,
    # para que el robot aparezca en el start de meta.yaml: centro de la celda,
    # con celdas de 1 m (kCell en maze_export/export.hpp)
    spawn = include('fuga_description', 'spawn.launch.py',
                    {**{name: LaunchConfiguration(name) for name in spawn_args},
                     'headless': LaunchConfiguration('headless'),
                     'rviz_frame': LaunchConfiguration('rviz_frame'),
                     'x': PythonExpression([LaunchConfiguration('start_x'), ' + 0.5']),
                     'y': PythonExpression([LaunchConfiguration('start_y'), ' + 0.5'])})

    # 6) Cuando sale Gazebo (al cerrar el launch o su ventana), matar sus
    # restos. Sin target_action: el proceso esta dentro de gz_sim.launch.py y
    # kill_gz lo reconoce por el comando
    cleanup = RegisterEventHandler(OnProcessExit(on_exit=kill_gz))

    # Antes de lanzar nada: si ya hay un Gazebo (de un bringup anterior que no
    # se cerro bien), create meteria el robot ahi, en otro laberinto, y SLAM y
    # el juez medirian una ejecucion que no es. Mejor parar con un aviso. Con
    # una excepcion ros2 launch sale con codigo 1, y un script en bucle lo ve
    def start(context):
        if gz_running():
            raise RuntimeError(
                'Ya hay un Gazebo corriendo, de un bringup anterior que no se '
                "cerro bien. Verlo: pgrep -fa 'gz sim'. Cerrarlo: "
                "pkill -f '%s'" % GZ_PATTERN)

        # Que se lanza ademas del robot: lo que use el agente, salvo que se
        # fuerce con slam:=/nav2:=/apriltag:=
        agent_name = agent.perform(context)
        stacks = resolve_stacks(agent_name, context)
        # RViz en map solo si SLAM lo publica; si no, en odom (siempre existe)
        rviz_frame = 'map' if 'slam' in stacks else 'odom'
        actions = [SetLaunchConfiguration('rviz_frame', rviz_frame),
                   maze, spawn, cleanup, LogInfo(msg='Agente %s: %s' % (
                       agent_name,
                       ', '.join(s for s in STACKS if s in stacks) or 'sin extras'))]

        # 3) SLAM, Nav2 y AprilTags cuando el robot ya existe (sale el nodo
        # create). Antes no habria TF odom -> base_link, /scan ni imagen y
        # darian avisos al principio. Los costmaps de Nav2 esperan a que SLAM
        # publique /map y map -> odom, asi que no hace falta mas retraso.
        # AprilTags publica /detections y la TF camara -> tag
        after_spawn = []
        if 'slam' in stacks:
            after_spawn.append(include('fuga_slam', 'slam.launch.py', {}))
        if 'nav2' in stacks:
            after_spawn.append(include('fuga_nav', 'nav2.launch.py', {}))
        if 'apriltag' in stacks:
            after_spawn.append(include(
                'fuga_perception', 'apriltag.launch.py',
                {'detector': LaunchConfiguration('detector')}))

        # 4) Agente y juez, juntos y tambien cuando el robot ya existe. Juntos
        # para que el start_timeout del juez no corra mientras el agente aun no
        # esta. El nombre del agente va a los dos: al agente para elegir cual
        # crear y al juez para apuntarlo en el CSV
        if agent_name != 'none':
            agent_node = Node(
                package='fuga_agents', executable='fuga_agents',
                arguments=[agent_name],
                # use_sim_time: el agente usa now() (exit_timeout) y
                # frontier_explorer un timer con el reloj del nodo
                parameters=[{'use_sim_time': True}],
                output='screen')
            # Lifecycle node: autostart hace configure (carga meta.yaml) y
            # activate (empieza a juzgar) en cuanto arranca
            judge = LifecycleNode(
                package='fuga_eval', executable='judge_node',
                name='judge', namespace='', autostart=True,
                parameters=[{
                    'meta_file': PathJoinSubstitution(
                        [LaunchConfiguration('folder'), 'meta.yaml']),
                    'csv_file': LaunchConfiguration('results'),
                    'algorithm': agent_name,
                    # Sin SLAM no hay /map que guardar
                    'save_map': 'slam' in stacks,
                    'map_dir': LaunchConfiguration('maps'),
                }],
                output='screen')
            after_spawn += [agent_node, judge]

            # 5) Cuando el juez termina (exit, timeout o no_start, ya con la
            # fila en el CSV) se cierra todo: Gazebo, agente, SLAM, RViz. Asi
            # cada ros2 launch vuelve solo y un script puede encadenar ejecuciones
            actions.append(RegisterEventHandler(
                OnProcessExit(target_action=judge,
                              on_exit=[Shutdown(reason='el juez ha terminado')])))

        if after_spawn:
            actions.append(RegisterEventHandler(
                OnProcessExit(target_action=is_create, on_exit=after_spawn)))
        return actions

    return LaunchDescription([
        *declare_args,
        *declare_stack_args(),
        declare_agent,
        declare_results,
        declare_maps,
        declare_detector,
        OpaqueFunction(function=start),
    ])
