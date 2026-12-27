# fuga

[![CI](https://github.com/oscardiaz1331/fuga/actions/workflows/ci.yml/badge.svg)](https://github.com/oscardiaz1331/fuga/actions/workflows/ci.yml)

Un robot diferencial que tiene que escapar de laberintos generados al azar, simulado
con **ROS 2 Jazzy** y **Gazebo Harmonic**.

El proyecto va por etapas: primero escapar con agentes reactivos (seguir la pared,
Pledge) y medir cómo lo hacen; después construir el mapa con SLAM y navegar sobre él
con Nav2.

![Robot explorando un laberinto en RViz: mapa de SLAM en construcción y lidar en rojo](docs/imgs/robot-lidar-slam.png)

*El robot (rojo, en el centro) recorriendo un laberinto. En gris claro, el mapa que
va construyendo slam_toolbox; en rojo, las lecturas del lidar sobre los muros.*

![Tres robots compitiendo en el mismo laberinto, vistos desde arriba](docs/imgs/race.gif)

*Carrera de tres agentes en el mismo laberinto, vista desde arriba en Gazebo a 6x. Gana
el explorador de fronteras; Pledge vuelve varias veces sobre sus pasos.*

![Seguidor de pared y Pledge recorriendo el mismo laberinto](docs/imgs/wall_agents.gif)

*Los dos agentes que solo miran la pared: seguidor de mano derecha y Pledge.*

## Qué hay

- **Generador de laberintos** (`maze_gen`): librería C++ sin ROS con 13 algoritmos
  (DFS, Kruskal, Prim, Wilson, Eller…), salidas, habitaciones y un parámetro de
  dificultad que añade bucles e islas. Con la misma `seed` sale siempre el mismo
  laberinto.
- **Exportador a Gazebo** (`maze_export`): convierte el laberinto en un mundo SDF, un
  mapa PGM de referencia y un `meta.yaml` con los límites, la salida y el camino más
  corto.
- **Robot** (`fuga_description`): diferencial con lidar 2D de 360° (10 m), IMU y pose
  real (*ground truth*) para el juez. Incluye el puente Gazebo ↔ ROS y la
  configuración de RViz.
- **Agentes** (`fuga_agents`), elegibles por argumento: seguidor de pared (mano derecha
  o izquierda), Pledge, explorador de fronteras, `graph_explorer` (explora un grafo de
  celdas solo con lidar y odometría, sin SLAM; corrige la deriva con los muros) y
  `policy_agent` (política entrenada con PPO en `tools/fuga_rl`, exportada a ONNX). El
  explorador de fronteras busca en el mapa de
  SLAM las fronteras (celdas libres junto a zonas desconocidas), elige la más
  cercana por camino (BFS por celdas libres, rodeando las paredes; el tamaño solo
  desempata entre fronteras a distancia parecida) y manda el robot con Nav2. El
  objetivo de cada frontera se elige a 0,25 m o más de los muros, para que el robot
  quepa.
- **SLAM** (`fuga_slam`): slam_toolbox configurado para este robot y `map_iou.py`,
  que compara el mapa de SLAM con el PGM de referencia (IoU, precisión y recall).
- **Juez y árbitro** (`fuga_eval`): el juez decide si el robot ha salido, en cuánto
  tiempo y con qué recorrido, lo apunta en un CSV y, con SLAM, guarda el mapa y su
  IoU. El árbitro hace lo mismo con varios robots a la vez, da la salida y publica
  la clasificación. Los dos son *lifecycle nodes*: configurar carga el laberinto y
  activar empieza a juzgar.
- **Mensajes de carrera** (`fuga_interfaces`): `RaceStatus` (estado de la carrera)
  y `RobotResult` (estado, tiempo, recorrido y puesto de cada robot).
- **Navegación** (`fuga_nav`): Nav2 sobre el mapa de SLAM, con parámetros ajustados
  al robot (radio y alturas del `collision_monitor`).
- **Clientes de Nav2** (`fuga_py_navigate_to_pose` y `fuga_cpp_navigate_to_pose`):
  nodos Python y C++ que mandan un goal a `NavigateToPose`, imprimen el feedback y
  cancelan si tarda demasiado. La clase C++ (`NavigateToPoseCpp`) también se usa como
  librería: devuelve un future por goal y permite cancelarlo; la usa el explorador de
  fronteras.
- **Bringup** (`fuga_bringup`): un solo launch para mundo, robot, agente y juez, que
  añade SLAM, Nav2 y la detección de AprilTags solo si el agente los usa. Se cierra
  solo cuando el juez termina, así que se puede lanzar en bucle. `multi.launch.py`
  lanza N robots, cada uno en su laberinto y en su namespace (`/r0`, `/r1`…),
  dentro del mismo Gazebo, y `race.launch.py` los hace competir.

## Estructura

```
tools/maze_gen/          librería de laberintos (C++ puro)
tools/fuga_rl/           entrenamiento del agente que aprende (Python, gymnasium y PPO)
src/maze_gen/            paquete maze_export: maze2world + maze.launch.py
src/fuga_description/    robot (xacro), puente, RViz, spawn.launch.py
src/fuga_agents/         agentes (wall_follower, pledge, frontier_explorer, graph_explorer,
                         policy_agent)
src/fuga_slam/           parámetros y launch de slam_toolbox, map_iou.py
src/fuga_eval/           juez y árbitro (librería + judge_node + arbiter_node)
src/fuga_interfaces/     mensajes de carrera (RaceStatus, RobotResult)
src/fuga_nav/            parámetros y launch de Nav2
src/fuga_py_navigate_to_pose/  cliente Python de NavigateToPose
src/fuga_cpp_navigate_to_pose/ cliente C++ de NavigateToPose
src/fuga_bringup/        bringup.launch.py (1 robot), multi.launch.py (N robots),
                         race.launch.py (carrera) y la vista de RViz de la carrera
docs/                    notas de aprendizaje e imágenes
knowledge.md             chuleta de comandos y diagnóstico
```

## Requisitos

- Ubuntu 24.04 con ROS 2 Jazzy y Gazebo Harmonic (`ros_gz`).
- `slam_toolbox`, Nav2 (`navigation2` y `nav2_bringup`), `teleop_twist_keyboard` y
  `yaml-cpp`.

El repositorio es el propio workspace de colcon. Las dependencias se instalan con
rosdep:

```bash
git clone https://github.com/oscardiaz1331/fuga.git
cd fuga
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src tools --ignore-src -r -y
```

## Compilar

```bash
colcon build --symlink-install
source install/setup.bash
```

## Uso rápido

Un solo comando genera un laberinto 10x10, abre Gazebo y RViz, mete el robot y
arranca el seguidor de pared, el detector de AprilTags de las salidas y el juez.
Cuando el robot sale (o se acaba el tiempo) el juez escribe el resultado y se cierra
todo:

```bash
ros2 launch fuga_bringup bringup.launch.py
```

El bringup lanza SLAM, Nav2 y AprilTags solo si el agente los usa (`slam`, `nav2` y
`apriltag` valen `auto` por defecto):

| Agente | Qué lanza además del robot |
|---|---|
| `wall_follower`, `pledge`, `policy_agent` | AprilTags |
| `frontier_explorer` | SLAM, Nav2 y AprilTags |
| `graph_explorer`, `none` | nada |

Con `true` o `false` se fuerza cada uno. Si se quita algo que el agente necesita
(`agent:=frontier_explorer nav2:=false`), el launch falla al momento con un
mensaje; `nav2:=true` añade SLAM, porque Nav2 navega sobre su mapa. La tabla está en
`AGENT_STACKS` (`bringup.launch.py`), y el log de arranque dice qué se lanza
(`Agente wall_follower: apriltag`).

Algunas variantes:

```bash
ros2 launch fuga_bringup bringup.launch.py agent:=pledge                  # otro agente
ros2 launch fuga_bringup bringup.launch.py width:=15 height:=15 difficulty:=5 seed:=42
ros2 launch fuga_bringup bringup.launch.py start_x:=4 start_y:=4          # robot en la celda (4, 4)
ros2 launch fuga_bringup bringup.launch.py slam:=true                     # wall_follower + SLAM: el juez guarda el mapa y su IoU
ros2 launch fuga_bringup bringup.launch.py apriltag:=false rviz:=false    # solo mundo, robot, agente y juez
ros2 launch fuga_bringup bringup.launch.py rtf:=10 step:=0.005 headless:=true rviz:=false  # ~5x más rápido, sin ventanas
ros2 launch fuga_bringup bringup.launch.py --show-args                    # todos los argumentos

# Sin agente ni juez, para conducir a mano
ros2 launch fuga_bringup bringup.launch.py agent:=none
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Explorador de fronteras: lanza solo SLAM y Nav2. No publica en /cmd_vel (mueve
# el robot a través de Nav2), así que es el único agente compatible con Nav2
ros2 launch fuga_bringup bringup.launch.py agent:=frontier_explorer
# Con Gazebo, RViz, SLAM y Nav2 a la vez la simulación puede ir por debajo del
# tiempo real (se ve con gz topic -e -t /stats). Sin ventanas va más rápido
ros2 launch fuga_bringup bringup.launch.py agent:=frontier_explorer rviz:=false headless:=true

# Nav2 con un cliente a mano (con agent:=none: wall_follower y pledge también
# publican en /cmd_vel). Cuando el log diga "Managed nodes are active", el
# cliente lleva el robot al origen del mapa, que es la casilla de salida
ros2 launch fuga_bringup bringup.launch.py nav2:=true agent:=none
ros2 run fuga_py_navigate_to_pose navigate_to_pose
ros2 run fuga_cpp_navigate_to_pose fuga_cpp_navigate_to_pose   # o la versión C++
```

El explorador decide cada 200 ms de tiempo simulado (el timer usa el reloj del
nodo, no el real, así que se adapta a `rtf`). Mientras Nav2 navega, comprueba que
siga habiendo frontera cerca del objetivo (0,5 m); si ha desaparecido (el lidar ya
ha descubierto esa zona), manda directamente el goal siguiente y Nav2 sustituye el
actual sin frenar el robot. Cuando Nav2 termina, elige otra frontera. Las fronteras
a las que Nav2 no ha podido llegar se evitan mientras haya otras; si solo quedan
esas, se vuelven a intentar. Cuando no queda ninguna, el log dice por qué (pegadas a
muros o sin camino).

`difficulty` va de 0 a 10: con 10 el laberinto es perfecto (un solo camino, sin
bucles); cuanto más bajo, más bucles e islas, que es justo donde fallan los
seguidores de pared.

Si queda un Gazebo abierto de una ejecución anterior, el bringup no arranca y avisa
(el robot aparecería en el laberinto viejo). Se cierra con
`pkill -f '(^|/)gz sim( |$)'`.

## Varios robots

`multi.launch.py` mete N robots en un solo Gazebo, cada uno en su propio laberinto
y con sus nodos en su namespace (`/r0`, `/r1`…). Cada robot lanza lo que use su
agente, con la misma tabla que el bringup:

```bash
ros2 launch fuga_bringup multi.launch.py n:=3                                       # 3 seguidores de pared
ros2 launch fuga_bringup multi.launch.py n:=3 agent:=wall_follower,pledge,frontier_explorer  # un agente por robot
ros2 launch fuga_bringup multi.launch.py n:=3 seed:=42                              # el mismo laberinto para todos
ros2 launch fuga_bringup multi.launch.py n:=2 namespaced:=false                     # experimento: sin namespaces, todo choca
```

- Los laberintos van en `<folder>/r<i>/` (por defecto `/tmp/maze_multi`), con su
  `meta.yaml`, y se juntan en `<folder>/world.sdf` con nombres únicos (`maze_r0`,
  `maze_r1`…). El laberinto *i* va desplazado *i* · (`width` + `gap`) en x; `gap`
  (12 m por defecto) es mayor que el alcance del lidar, para que ningún robot vea el
  laberinto de otro.
- Con `seed:=0` (por defecto) cada robot tiene un laberinto distinto; con otra
  `seed`, todos el mismo.
- No lanza juez ni RViz: termina con Ctrl+C. Para competir, `race.launch.py`
  (abajo). La pose real (`/r<i>/ground_truth/pose`) va en coordenadas del mundo:
  para compararla con el `meta.yaml` de cada robot hay que restar su offset, que el
  log muestra al arrancar.
- `wait_for_start:=true`: los agentes esperan quietos hasta que el árbitro da la
  salida.

Cómo se separan los robots, en [knowledge.md](knowledge.md#11-varios-robots-multilaunchpy).

## Carrera

`race.launch.py` es `multi.launch.py` más el árbitro: lanza los robots, da la
salida a todos y publica la clasificación.

```bash
ros2 launch fuga_bringup race.launch.py n:=3 seed:=7 agent:=wall_follower,pledge,frontier_explorer
ros2 topic echo /race_status          # en otra terminal
```

- Los agentes arrancan con `wait_for_start:=true` y esperan quietos. Cuando el
  árbitro está configurado y todos los agentes están en marcha, el launch lo activa:
  esa es la salida.
- Cada robot se cronometra desde que empieza a moverse. Gana el que sale antes; si
  empatan en tiempo, el de recorrido más corto; si empatan en los dos, comparten
  puesto. Quien no sale (`timeout` o `no_start`) no tiene puesto.
- RViz muestra la clasificación como texto encima de cada laberinto (verde: ha
  salido; rojo: no lo ha conseguido; blanco: en carrera). Con `headless:=true` no se
  abre.
- Cada carrera se graba en `<folder>/bags/race_<fecha>` (`/clock`, `/race_status`,
  `/race_markers` y la pose real de cada robot); `bag:=false` no graba. Para verla
  otra vez:

  ```bash
  ros2 bag play /tmp/maze_multi/bags/race_<fecha>
  rviz2 -d $(ros2 pkg prefix fuga_bringup)/share/fuga_bringup/rviz/race.rviz
  ```

- Argumentos propios: `timeout` (600 s), `start_timeout` (60 s: el explorador no se
  mueve hasta que Nav2 está activo) y `bag` (`true`). El resto, como en
  `multi.launch.py`.
- No se cierra al terminar la carrera: Ctrl+C.

Detalles del árbitro y de la salida, en [knowledge.md](knowledge.md#12-carrera-racelaunchpy).

## Resultados

Por defecto todo va a la carpeta del laberinto (`folder`, `/tmp/maze`):

- `results.csv` (argumento `results`): una fila por ejecución con
  `date, algorithm, seed, width, height, difficulty, result, time_s, path_length_m,
  shortest_m, exit_x, exit_y`. `result` es `exit`, `timeout` o `no_start`.
- `maps/` (argumento `maps`, solo si hay SLAM: con `frontier_explorer` o
  `slam:=true`): el mapa de SLAM (`.pgm` +
  `.yaml`), una imagen con la diferencia frente al laberinto real (`_diff.png`) y
  las métricas (`_iou.json`).

Para comparar agentes, basta un bucle; cada ejecución añade una fila al mismo CSV
(wall_follower y pledge ya van sin SLAM por defecto):

```bash
for seed in 1 2 3; do
  for agent in wall_follower pledge; do
    ros2 launch fuga_bringup bringup.launch.py seed:=$seed agent:=$agent \
      rviz:=false headless:=true rtf:=10 step:=0.005 \
      results:=$HOME/fuga_results.csv
  done
done
```

`rtf` es el máximo de veces que la simulación va más rápida que el reloj real, y
`step` el paso de física en segundos. Hacen falta los dos: cada paso tiene un coste
fijo, así que con el paso por defecto (1 ms) Gazebo no pasa de ~1,5x aunque se le
pida más. Con 5 ms, el mismo laberinto da el mismo resultado (tiempo y recorrido) en
menos de la mitad de tiempo real. Los tiempos del CSV son de simulación, así que no
cambian con esto. El factor real se ve con `gz topic -e -t /stats`
(`real_time_factor`).

## Tests

```bash
colcon test --packages-select maze_gen maze_export fuga_description fuga_slam fuga_eval fuga_agents
colcon test-result --verbose
```

## Benchmark

Lanza una carrera sin GUI por cada semilla y dificultad y acumula los resultados en un
CSV. Se puede cortar con Ctrl+C: al repetir el comando sigue por donde iba.

```bash
ros2 run fuga_bringup benchmark.py --seeds 17 --difficulties 10,5,0 \
    --agents wall_follower,pledge,frontier_explorer,graph_explorer,policy_agent \
    --step 0.005 --out docs/benchmark/races.csv
ros2 run fuga_bringup plot_benchmark.py docs/benchmark/races.csv   # -> races.md y races.png
```

Resultado de 51 carreras en laberintos de 6×6 (17 semillas × 3 dificultades), con los
cinco agentes a la vez y 300 s simulados de límite:

| Agente | Salidas | Dif. 10 | Dif. 5 | Dif. 0 | Tiempo medio al salir (s) |
| --- | --- | --- | --- | --- | --- |
| `graph_explorer` | 51/51 | 100 % | 100 % | 100 % | 116.9 |
| `wall_follower` | 50/51 | 94 % | 100 % | 100 % | 90.3 |
| `pledge` | 49/51 | 88 % | 100 % | 100 % | 98.3 |
| `frontier_explorer` | 27/51 | 35 % | 53 % | 71 % | 68.3 |
| `policy_agent` | 24/51 | 53 % | 47 % | 41 % | 66.0 |

![Éxito, tiempo, recorrido y cobertura por agente y dificultad](docs/benchmark/races.png)

- El tiempo solo cuenta las carreras en que cada agente sale, así que favorece a los que
  fallan en las difíciles.
- `graph_explorer` es el único que sale siempre, a cambio de recorrer más.
- `frontier_explorer` falla casi siempre porque Nav2 se atasca («Failed to make
  progress»). En 3 de sus 24 fallos SLAM no llegó a publicar el mapa: es un problema del
  arranque, no del agente.

Tabla completa en [races.md](docs/benchmark/races.md) y datos en
[races.csv](docs/benchmark/races.csv).

## Documentación

- [knowledge.md](knowledge.md): todos los comandos (compilar, lanzar por partes,
  comprobar sensores y TF, SLAM, IoU, diagnóstico de odometría) y el diseño del juez.
- [tools/maze_gen/docs/](tools/maze_gen/docs/README.md): algoritmos, fallos
  corregidos, rendimiento y calidad de código del generador.
- [docs/](docs/): notas sobre conceptos de ROS 2.

## Estado

Hecho:
- Generación de laberintos y exportación a Gazebo.
- Robot simulado con lidar, IMU y odometría.
- Agentes: seguidor de pared y Pledge, elegibles con `agent:=`.
- `graph_explorer` y la política aprendida ([devlog 09](docs/09_agente_que_aprende.md)).
- SLAM online con slam_toolbox.
- Juez: CSV de resultados, mapa SLAM e IoU frente al PGM de referencia.
- Bringup completo que se cierra solo, para baterías de pruebas.
- Nav2 sobre el mapa de SLAM y clientes de `NavigateToPose` en Python y C++: el
  robot vuelve a la casilla de salida.
- Explorador de fronteras con distancia por camino (BFS), cambio de rumbo cuando el
  objetivo deja de ser frontera, y tests de la detección, el BFS y la elección.
- Bringup que lanza SLAM, Nav2 y AprilTags según el agente.
- Varios robots en un Gazebo (`multi.launch.py`), cada uno en su laberinto y su
  namespace, también con SLAM y Nav2.
- Carrera (`race.launch.py`): árbitro *lifecycle* con un juez por robot, salida
  para todos a la vez, clasificación en `/race_status` y en RViz, y grabación con
  rosbag2.

Pendiente:
- Devlog de N7.
- Carrera: RViz solo muestra los textos de la clasificación, no los laberintos ni
  los robots.
- Explorador de fronteras: tener en cuenta el radio del robot en el BFS (ahora
  puede contar huecos por los que el robot no cabe; Nav2 falla y la frontera se
  descarta).
- Ajustar las velocidades de Nav2 a las celdas de 1 m (siguen los valores por
  defecto: hasta 0.5 m/s). La inflación de los costmaps y la carga de MPPI ya están
  ajustadas al laberinto.
- Tests de `PathLength` y `meta`.

## Licencia

Apache-2.0 (ver el `LICENSE` de cada paquete).
