# Fuga del laberinto — aprender ROS 2 construyendo

Proyecto personal de aprendizaje: robots en Gazebo que escapan de laberintos generados por mi propio generador C++, usando solo percepción local. Solo simulación, sin hardware. Empecé sin experiencia en ROS.

## Cómo quiero que me ayudes

- **Estoy aprendiendo: ayúdame a hacerlo yo, no lo hagas por mí.** Explica, da pistas y nombres de API, revisa mi código y señala errores. Escribe código completo solo si te lo pido explícitamente.
- **Antes de un paso, dime su objetivo y cómo encaja con el siguiente.** Si no entiendo el para qué, no sé por dónde empezar.
- Cada nivel sigue el bucle: construir → romperlo a propósito → una prueba mínima → explicarlo (devlog en `docs/`) → criterios de "hecho".

## Entorno

- WSL2 · Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic (`ros-jazzy-ros-gz`).
- OpenCV del sistema, el mismo que usa `cv_bridge` (4.6 en Ubuntu 24.04): API antigua de ArUco (`cv::aruco::detectMarkers`); `ArucoDetector` llegó en la 4.7.
- Todos los nodos con `use_sim_time:=true`.

```bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select <pkg> && colcon test-result --verbose
```

## Convenciones de código

- Nodos en C++20 con `rclcpp`. Python (`rclpy`) solo para launch, scripts, el cliente de N4 y el entrenamiento de N9.
- Código, comentarios y docstrings en inglés; textos de interfaz en español.
- La lógica va en funciones puras sin ROS, probadas con gtest: una prueba mínima por cada lógica no trivial. La configuración no lleva test.
- No reimplementes lo que ROS ya trae (mira index.ros.org). Nada de abstracciones ni dependencias que nadie pidió; cambios mínimos y localizados.
- Simplificaciones intencionadas, con un comentario `// ponytail:` que diga su techo y cómo mejorarla.

## Estructura (prevista; si difiere, manda el repo)

```text
src/
├── maze_gen/          N1   generador (C++ puro) + maze2world → maze.sdf, maze.pgm/.yaml, meta.yaml
├── fuga_description/  N2   robot xacro: diferencial, gpu_lidar, IMU, cámara
├── fuga_bringup/      N1+  launch, parámetros, mundos, RViz
├── fuga_agents/       N3+  wall_follower, pledge, frontier_explorer, graph_explorer y policy_agent (N9)
├── fuga_py/           N4   cliente de NavigateToPose en rclpy (ament_python)
├── fuga_eval/         N3+  juez (1 robot) y árbitro (carrera): lifecycle nodes + rank()
├── fuga_interfaces/   N7   msg/RaceStatus, msg/RobotResult
└── fuga_race/         N8   benchmark
docs/                       devlog por nivel: 00-tutorial.md, 01-laberinto.md…
```

## Niveles y estado

| Nivel | Objetivo | Estado |
| --- | --- | --- |
| N0 Tutorial | Entorno y CLI: nodos, topics, servicios, acciones | Hecho |
| N1 El laberinto existe | Laberinto generado → mundo Gazebo + mapa verdad | Hecho |
| N2 El ratón | Robot con LiDAR conducido a mano; árbol TF | Falta devlog 02 |
| N3 Mano en la pared | Agentes seguidor de pared y Pledge | Faltan gtest, devlog 03 y GIF |
| N4 Mapear | slam_toolbox + Nav2; cliente de NavigateToPose | Falta devlog 04 |
| N5 Fronteras | Explorador de fronteras propio | Falta devlog 05 |
| N6 Ver la salida | Cámara + AprilTag en la salida; detector propio | Falta devlog 06 |
| N7 Carrera | Varios robots, árbitro y clasificación | Faltan vídeo, devlog 07 y probar la carrera de 3 en RViz |
| N8 Benchmark | Lote de carreras → CSV y gráficas; CI | Pendiente |
| N9 Agente que aprende | Política RL desplegada como nodo C++ con ONNX Runtime | Pendiente |
| N10 Modo mazmorra | Enemigos con vida, ataque y armadura | Pendiente |
| M1–M3 Manipulación | MoveIt 2: brazo que ordena piezas vistas por cámara | Pendiente (tras N6) |

Mantén esta tabla al día cuando te diga que he cerrado algo.

## Decisiones ya tomadas

- **Nav2 con SLAM en vivo (N4):** `slam_toolbox` online async + `nav2_bringup navigation_launch.py`, sin AMCL ni map_server.
- **Adónde ir frente a cómo llegar:** los agentes deciden el destino y Nav2 lo alcanza. El cliente de `NavigateToPose` es una pieza, no un agente.
- **`frontier_explorer` (N5)** vive en `fuga_agents`: no publica `/cmd_vel`; elige fronteras y delega en Nav2 con `rclcpp_action`. `find_frontiers` es pura: recibe ancho, alto y celdas int8 (−1 desconocida, 0 libre, 100 ocupada).
- **La salida es desconocida (N6):** el robot se localiza con SLAM y el tag solo dice dónde está la salida. Detector: `detectMarkers` (DICT_APRILTAG_36h11) → `solvePnP` con `SOLVEPNP_IPPE_SQUARE` y las esquinas en el frame del tag (basta el lado) → TF frame óptico → `exit_tag` con `TransformBroadcaster` y el stamp de la imagen. El explorador hace `lookupTransform("map", "exit_tag", …)`. La salida se reconoce por el ID del tag; «delante» es su +z.

## Lo que queda

### N7 · Carrera

Objetivo: `ros2 launch fuga_bringup race.launch.py n:=3 agent:=wall_follower,pledge,frontier_explorer seed:=7` lanza una carrera y publica la clasificación.

Hecho (detalles en `knowledge.md`, secciones 11 y 12):

1. Un clon del laberinto por robot, desplazados en el mundo (`multi.launch.py`).
2. Un namespace por robot (`/r0`, `/r1`…) con su bridge, `robot_state_publisher`, TF y agente.
3. `fuga_interfaces`: `msg/RaceStatus` y `msg/RobotResult`. Sin `srv/StartRace`: la salida es activar el árbitro.
4. Árbitro (`arbiter_node`, en `fuga_eval`) como lifecycle node: configurar carga cada `meta.yaml`, activar da la salida y detecta llegadas con la pose real de Gazebo menos el offset. Los agentes esperan la salida (`wait_for_start`, en `FugaAgent`).
5. `rosbag2` graba cada carrera; clasificación en RViz con un `MarkerArray` de texto.

Hecho cuando: carrera de 3 agentes con clasificación en RViz, bag grabado y reproducido, gtest del árbitro (llegada, orden por tiempo, empates), vídeo de 30 s en el README.

### N8 · Benchmark

- Script Python que lanza carreras sin GUI (`gz sim -s`, sin RViz) para N semillas × tipos de laberinto y vuelca cada `RaceStatus` a un CSV.
- Métricas: tasa de éxito, tiempo, longitud del camino y % de celdas recorridas. Gráfica y tabla en el README.
- CI con GitHub Actions (`ros-tooling/setup-ros` + `ros-tooling/action-ros-ci`) que compila y pasa los gtest; Dockerfile reproducible.

Hecho cuando: CSV con 50 carreras o más y su gráfica, badge de CI en verde, devlog 08.

### N9 · El agente que aprende

- Entorno 2D rápido en Python (gymnasium) con mis laberintos y rayos tipo LiDAR; Gazebo es demasiado lento para entrenar.
- Observación: rayos, yaw y memoria (GRU/LSTM o mapa egocéntrico). Sin memoria, como mucho reaprende la mano en la pared.
- PPO con Stable-Baselines3 (RecurrentPPO de sb3-contrib si hay memoria) y aleatorización: ruido en rayos, anchos de pasillo, deslizamiento.
- Exportar a ONNX (estado oculto como entrada y salida si es recurrente) y desplegar `policy_agent` en C++ con ONNX Runtime + CUDA. Misma interfaz que los demás: entra `/scan`, sale `/cmd_vel`.

Hecho cuando: tasa de éxito en laberintos 2D no vistos anotada, test de paridad PyTorch frente a C++ (tolerancia 1e-4), compite en el benchmark de N8.

### N10 · Modo mazmorra

- Enemigos con vida, ataque y armadura guiados por un modelo compartido; ganan si me eliminan, yo si escapo.
- Conduzco con mando (`joy` + `teleop_twist_joy`); el árbitro añade vida, daño por proximidad y un servicio de ataque.
- Enemigos primero con BehaviorTree.CPP; después, con la política de N9.

### M1–M3 · Manipulación

- **M1:** MoveIt 2 con el Panda de los tutoriales (ros2_control simulado). Planificar desde RViz y desde C++ (`MoveGroupInterface`), con la mesa como objeto de colisión.
- **M2:** pick and place con MoveIt Task Constructor; la pose del objeto llega por TF (`instrument_N`), no escrita en el código.
- **M3:** escena Gazebo con mesa, bandeja, cámara cenital y piezas. Calibración cámara-robot medida contra la verdad de Gazebo; detector → un TF por pieza → ordenar por tipo y comprobar que no falta ninguna.