"""Carrera: multi.launch.py + el arbitro, que da la salida y publica la clasificacion.

Ejemplos:
  ros2 launch fuga_bringup race.launch.py n:=3 seed:=7 \
      agent:=wall_follower,pledge,frontier_explorer
  ros2 topic echo /race_status

Acepta los mismos argumentos que multi.launch.py, mas timeout, start_timeout,
bag, results y exit_on_finish. Abre RViz con la clasificacion (salvo
headless:=true) y graba la carrera en <folder>/bags/race_<fecha> (salvo
bag:=false). Con results:=<csv> el arbitro anade una fila por robot. Para verla
otra vez:
  ros2 bag play /tmp/maze_multi/bags/race_<fecha>
  rviz2 -d $(ros2 pkg prefix fuga_bringup)/share/fuga_bringup/rviz/race.rviz
Los agentes esperan quietos (wait_for_start) hasta que el arbitro se activa,
y se activa cuando todos los agentes estan en marcha: asi salen todos a la vez.
Al terminar la carrera sigue abierto (Ctrl+C), salvo con exit_on_finish:=true:
entonces el arbitro sale y el launch se cierra (benchmark.py lo usa).
"""
import importlib.util
import os
import time

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetLaunchConfiguration, Shutdown)
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

# compute_offsets(), parse_agents() y la descripcion de multi.launch.py, que
# esta en esta misma carpeta (como multi hace con bringup.launch.py)
_spec = importlib.util.spec_from_file_location(
    'fuga_bringup_multi',
    os.path.join(os.path.dirname(os.path.abspath(__file__)), 'multi.launch.py'))
multi = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(multi)


def check_namespaced(context):
    """Falla si namespaced:=false.

    Sin namespaces todos publican en /ground_truth/pose, y el arbitro, que
    escucha /r<i>/ground_truth/pose, esperaria para siempre
    """
    if LaunchConfiguration('namespaced', default='true').perform(context).lower() != 'true':
        raise RuntimeError('race.launch.py necesita namespaced:=true')


def generate_launch_description():
    def arbiter(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)

        n = int(arg('n'))
        agents = multi.parse_agents(arg('agent'), n)
        # Los mismos que usa multi para colocar laberintos y robots
        offsets = multi.compute_offsets(n, int(arg('width')), float(arg('gap')))
        robots = ['r%d' % i for i in range(n)]

        node = LifecycleNode(
            package='fuga_eval', executable='arbiter_node',
            name='arbiter', namespace='',
            parameters=[{
                'use_sim_time': True,
                'robots': robots,
                'algorithms': agents,
                'meta_files': [os.path.join(arg('folder'), r, 'meta.yaml') for r in robots],
                # float(): una lista de int no vale para un parametro double[]
                'offsets_x': [float(x) for x, _ in offsets],
                'offsets_y': [float(y) for _, y in offsets],
                'timeout': float(arg('timeout')),
                'start_timeout': float(arg('start_timeout')),
                'results_file': arg('results'),
                'exit_when_finished': arg('exit_on_finish').lower() == 'true',
            }],
            output='screen')

        def transition(transition_id):
            return EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node), transition_id=transition_id))

        # La salida necesita dos cosas, en cualquier orden: el arbitro
        # configurado (inactive) y todos los agentes arrancados
        pending = {'configured': False, 'agents': sum(a != 'none' for a in agents)}

        def maybe_start():
            if pending['configured'] and pending['agents'] == 0:
                return [LogInfo(msg='Todos listos: salida!'),
                        transition(Transition.TRANSITION_ACTIVATE)]
            return []

        def on_arbiter_output(event):
            # Por su log y no por OnStateTransition: transition_event se publica
            # una sola vez, y si el launch aun no lo ha descubierto se pierde y
            # no hay salida. Solo la primera vez: tras un deactivate, configurar
            # de nuevo no tiene que reanudar la carrera
            if pending['configured'] or b'Arbitro configurado' not in event.text:
                return []
            pending['configured'] = True
            return maybe_start()

        def on_agent_started(event, context):
            pending['agents'] -= 1
            return maybe_start()

        def is_agent(action):
            return getattr(action, 'node_executable', None) == 'fuga_agents'

        extras = []
        if arg('headless').lower() != 'true':
            extras.append(Node(
                package='rviz2', executable='rviz2', name='race_rviz',
                arguments=['-d', os.path.join(get_package_share_directory('fuga_bringup'),
                                              'rviz', 'race.rviz')],
                parameters=[{'use_sim_time': True}],
                output='log'))
        if arg('bag').lower() == 'true':
            bags = os.path.join(arg('folder'), 'bags')
            os.makedirs(bags, exist_ok=True)
            bag = os.path.join(bags, time.strftime('race_%Y-%m-%d_%H-%M-%S'))
            # Lo justo para revivir la carrera: estado, texto de RViz, reloj y
            # la pose real de cada robot. Nada de sensores: el bag seria enorme
            topics = ['/clock', '/race_status', '/race_markers']
            topics += ['/%s/ground_truth/pose' % r for r in robots]
            extras += [LogInfo(msg='Grabando la carrera en ' + bag),
                       ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag, *topics],
                                      output='log')]

        return [
            *extras,
            node,
            RegisterEventHandler(OnProcessStart(
                target_action=node,
                on_start=[transition(Transition.TRANSITION_CONFIGURE)])),
            # El arbitro solo sale si falla (p. ej. un meta.yaml roto): sin el no
            # hay carrera, y los robots esperarian la salida para siempre
            RegisterEventHandler(OnProcessExit(
                target_action=node,
                on_exit=[Shutdown(reason='el arbitro ha terminado')])),
            RegisterEventHandler(OnProcessIO(
                target_action=node,
                on_stdout=on_arbiter_output, on_stderr=on_arbiter_output)),
            # Arrancado el proceso basta: el agente lee /race_status con
            # transient_local, asi que recibe la salida aunque llegue despues
            RegisterEventHandler(OnProcessStart(
                target_action=is_agent, on_start=on_agent_started)),
        ]

    return LaunchDescription([
        # Antes que el DeclareLaunchArgument de multi, que solo pone su
        # valor por defecto (false) si no hay ninguno
        SetLaunchConfiguration('wait_for_start', 'true'),
        DeclareLaunchArgument('timeout', default_value='600.0',
                              description='s desde que cada robot empieza a moverse'),
        DeclareLaunchArgument('bag', default_value='true',
                              description='Grabar la carrera con rosbag2'),
        DeclareLaunchArgument('results', default_value='',
                              description='CSV donde el arbitro anade una fila por '
                                          'robot al terminar ("" = no escribir)'),
        DeclareLaunchArgument('exit_on_finish', default_value='false',
                              description='true: cerrar todo al terminar la carrera '
                                          '(para lanzar carreras en bucle)'),
        # El explorador no se mueve hasta que Nav2 esta activo, y eso tarda
        DeclareLaunchArgument('start_timeout', default_value='60.0',
                              description='s que tiene cada robot para empezar a moverse'),
        # Antes que multi: asi falla sin generar laberintos ni abrir Gazebo
        OpaqueFunction(function=check_namespaced),
        *multi.generate_launch_description().entities,
        OpaqueFunction(function=arbiter),
    ])
