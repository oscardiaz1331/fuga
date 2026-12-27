# Chuleta del proyecto fuga

Todos los comandos se lanzan desde la raiz del workspace (`~/source/repos/fuga`).
En cada terminal nueva hay que cargar ROS (y el workspace si ya esta compilado):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash        # solo tras compilar
```

## 1. Dependencias (rosdep)

rosdep lee los `package.xml` e instala con apt lo que falte. Ahora mismo **no esta
inicializado** en esta maquina; se hace una sola vez:

```bash
sudo rosdep init
rosdep update                    # repetir de vez en cuando para refrescar la base de datos
```

Comprobar e instalar. Hay que pasar `src` y `tools`, porque `maze_gen` (la libreria)
esta en `tools/maze_gen`; `--ignore-src` evita que intente instalar desde apt los
paquetes que ya estan en el workspace:

```bash
rosdep check   --from-paths src tools --ignore-src           # solo informa
rosdep install --from-paths src tools --ignore-src -r -y     # instala lo que falte
```

Regla: si un launch o el xacro empieza a usar un paquete nuevo (p. ej.
`teleop_twist_keyboard`, `slam_toolbox`), anadirlo como `<exec_depend>` en el
`package.xml` de ese paquete. Si no, rosdep no lo ve y en otra maquina falla al lanzar.

## 2. Compilar

```bash
# Primera vez o tras tocar maze_gen: --packages-up-to compila tambien sus dependencias
colcon build --packages-up-to maze_export fuga_description --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash

# Solo el exportador de laberintos
colcon build --packages-select maze_export
ros2 run maze_export maze2world

# Todo lo necesario para el bringup (mundo + robot + SLAM + agentes + juez)
colcon build --packages-up-to fuga_bringup --symlink-install

# Solo agentes y juez
colcon build --packages-select fuga_agents fuga_eval
```

Paquetes del workspace:

| Paquete | Ruta | Que es |
|---|---|---|
| `maze_gen` | `tools/maze_gen` | Libreria C++ pura que genera laberintos (sin ROS) |
| `maze_export` | `src/maze_gen` | Nodo `maze2world`: laberinto -> `maze.sdf`, `maze.pgm`, `maze.yaml`, `meta.yaml` |
| `fuga_description` | `src/fuga_description` | Robot (xacro), puente Gazebo <-> ROS, RViz, `spawn.launch.py` |
| `fuga_agents` | `src/fuga_agents` | Agentes que escapan: seguidor de pared y Pledge |
| `fuga_slam` | `src/fuga_slam` | Parametros y launch de slam_toolbox |
| `fuga_bringup` | `src/fuga_bringup` | `bringup.launch.py`: mundo + robot + agente + juez de una vez, y SLAM/Nav2/AprilTags si el agente los usa. `multi.launch.py`: N robots en un Gazebo (seccion 11) |
| `fuga_eval` | `src/fuga_eval` | Juez (`judge_node`): decide si el robot ha salido, en cuanto tiempo y con que recorrido |

Si `maze_export` falla con `maze_gen/maze_generator.hpp: No such file`, falta
`find_package(maze_gen REQUIRED)` en su `CMakeLists.txt` o no se ha compilado antes
`maze_gen`: usar `--packages-up-to maze_export`, que compila las dependencias en orden.

- `--symlink-install`: el xacro y los launch instalados son enlaces a `src/`, asi que
  cambiarlos no requiere recompilar (el C++ si). Si se cambia de modo (con/sin
  symlink), borrar antes `build/` e `install/`.
- Si algo se comporta raro tras renombrar ficheros o paquetes: compilacion limpia.

```bash
rm -rf build install log
```

### Anadir una dependencia C++ (y que clangd la vea)

Ejemplo: usar `NavigateToPose` en C++. Ojo, la accion esta en **`nav2_msgs`**, no
en `nav_msgs` (`nav_msgs` solo tiene `msg/` y `srv/`: Odometry, Path, OccupancyGrid...).
Para saber en que paquete esta algo: `ls /opt/ros/jazzy/include/<paquete>/<paquete>/`.

1. `CMakeLists.txt`: `find_package` y enlazarla al target.

   ```cmake
   find_package(nav2_msgs REQUIRED)
   find_package(rclcpp_action REQUIRED)

   target_link_libraries(navigate_to_pose PUBLIC
     rclcpp::rclcpp rclcpp_action::rclcpp_action
     ${geometry_msgs_TARGETS} ${nav2_msgs_TARGETS})
   ```

   Paquetes de mensajes (`*_msgs`): `${<paquete>_TARGETS}`. Librerias normales:
   `<paquete>::<paquete>`.

2. `package.xml`: un `<depend>` por paquete (sirve para compilar y ejecutar, y para
   que rosdep lo instale).

   ```xml
   <depend>nav2_msgs</depend>
   <depend>rclcpp_action</depend>
   ```

3. `#include` en el codigo: `paquete/tipo/nombre_en_snake_case.hpp`.

   ```cpp
   #include "nav2_msgs/action/navigate_to_pose.hpp"
   #include "rclcpp_action/rclcpp_action.hpp"
   ```

4. **Recompilar**, siempre con `CMAKE_EXPORT_COMPILE_COMMANDS=ON`:

   ```bash
   colcon build --packages-select fuga_cpp_navigate_to_pose --symlink-install \
     --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
   ```

5. En VS Code: `Ctrl+Shift+P` -> **clangd: Restart language server**.

Por que hacen falta el 4 y el 5: clangd no lee el `CMakeLists.txt`. Saca las rutas
de los includes de `build/<paquete>/compile_commands.json` (lo indica `.clangd` en la
raiz, un bloque por paquete) y ese fichero solo se regenera al compilar. Hasta
entonces el include sale como `file not found` aunque este bien escrito.

- Paquete C++ nuevo: anadir su bloque a `.clangd`
  (`PathMatch: src/<paquete>/.*` -> `CompilationDatabase: build/<paquete>`).
- Si falla el enlazado (p. ej. `undefined reference to main`), el
  `compile_commands.json` se genera igual: clangd funciona aunque el build falle.
  Si falla CMake (`find_package`, `target_link_libraries` sobre un target que no
  existe), no se genera.

## 3. Tests

```bash
colcon test --packages-select maze_gen maze_export fuga_description
colcon test-result --verbose     # colcon test no falla aunque fallen tests; mirar esto
```

`fuga_description` pasa los linters de `ament_lint_common` (xmllint, etc.).

### Formato del C++ (estilo ROS 2)

`colcon test` comprueba el formato con **uncrustify** (`ament_uncrustify`, de
`ament_lint_common`). El editor (clangd) formatea con **clang-format**, que lee
`.clang-format` de la raiz: es el oficial de ROS (`ament_clang_format`) mas unos
ajustes para parecerse a uncrustify. Casi todo coincide, pero no todo:

- Lambdas: uncrustify sangra su cuerpo 2 espacios mas que clang-format.
- `pi_v<float>/ 180.0f`: uncrustify quita el espacio antes de `/` tras un `>`.

clang-format deshace esas dos cosas si formatea el fichero entero. Por eso uncrustify
manda, y conviene:

```bash
ament_uncrustify src tools                  # comprobar (es lo que mira colcon test)
ament_uncrustify --reformat src tools       # arreglar, antes de hacer commit
```

y en VS Code formatear solo lo que se cambia (`"editor.formatOnSaveMode": "modifications"`)
en vez del fichero entero.

## 4. Comprobar el xacro

Cada paso detecta errores distintos; hacerlos en orden tras cada cambio:

```bash
xacro src/fuga_description/fuga.urdf.xacro -o /tmp/fuga.urdf   # 1. sintaxis xacro: propiedades, macros, ${...}
check_urdf /tmp/fuga.urdf                                      # 2. arbol links/joints: un solo root, sin huerfanos
gz sdf -p /tmp/fuga.urdf > /tmp/fuga.sdf                       # 3. conversion a SDF: lo que carga Gazebo de verdad
gz sdf -k /tmp/fuga.sdf                                        # 4. valida el SDF: debe acabar en "Valid."
grep -c "<sensor" /tmp/fuga.sdf                                # 5. deben salir 2 (imu_sensor y lidar_sensor)
urdf_to_graphviz /tmp/fuga.urdf /tmp/fuga                      # opcional: PDF con el arbol de frames
```

- **El paso 5 es el importante.** Un `<sensor>` o `<plugin>` que no este dentro de un
  `<gazebo>` pasa xacro y check_urdf, pero `gz sdf` lo descarta **sin avisar**.
  Sensores: `<gazebo reference="link">`. Plugins del modelo: `<gazebo>` sin reference.
- Los links unidos por joint `fixed` (lidar, imu_link, caster) se fusionan con
  `base_link` en el SDF. Es normal; por eso los sensores llevan `<gz_frame_id>`.
- Aviso esperado y sin importancia:
  `XML Element[gz_frame_id], child of element[sensor], not defined in SDF`.
  SDFormat no conoce la etiqueta, pero gz-sensors (Harmonic) la lee igualmente.
- Todo link con fisica (collision) necesita `<inertial>` con masa e inercia
  realistas; si no, Gazebo lo ignora o la simulacion se vuelve inestable.

## 5. Simulacion: laberinto + robot

### Todo de una vez (recomendado)

```bash
ros2 launch fuga_bringup bringup.launch.py                       # laberinto 10x10, robot, wall_follower, AprilTags y juez
ros2 launch fuga_bringup bringup.launch.py agent:=pledge          # otro agente
ros2 launch fuga_bringup bringup.launch.py difficulty:=5 seed:=42  # mismo laberinto siempre
ros2 launch fuga_bringup bringup.launch.py slam:=true             # con SLAM aunque el agente no lo use (mapa e IoU)
ros2 launch fuga_bringup bringup.launch.py agent:=none            # sin agente ni juez (teleop)
ros2 launch fuga_bringup bringup.launch.py agent:=frontier_explorer  # explorar: lanza SLAM + Nav2 solo
ros2 launch fuga_bringup bringup.launch.py --show-args            # todos los argumentos
```

Argumentos: los de `maze.launch.py` (`folder`, `width`, `height`, `difficulty`,
`seed`, `start_x`, `start_y`, `rtf`, `step`, `headless`), `rviz` de `spawn.launch.py`,
`agent` (`wall_follower` por defecto, `pledge`, `frontier_explorer` o `none`),
`slam`, `nav2` y `apriltag` (`auto` por defecto, ver abajo), `detector`
(`apriltag_ros`, `opencv` o `both`), `results` (CSV del juez, por defecto
`<folder>/results.csv`) y `maps` (mapas del juez, `<folder>/maps`).

**Que se lanza segun el agente.** `slam`, `nav2` y `apriltag` valen `auto`: se
lanzan solo si el agente los usa, segun `AGENT_STACKS` en `bringup.launch.py`
(la misma tabla para `multi.launch.py`):

| Agente | necesita | usa si esta | `auto` lanza |
|---|---|---|---|
| `wall_follower`, `pledge` | - | apriltag | apriltag |
| `frontier_explorer` | slam, nav2 | apriltag | slam, nav2, apriltag |
| `none` | - | - | nada |

- `necesita`: sin ello no funciona (`frontier_explorer` lee `map` y manda goals a
  `navigate_to_pose`). Quitarlo con `false` hace fallar el launch con un mensaje.
- `usa si esta`: todos los agentes miran la TF `exit_tag` (en `FugaAgent`) para
  salir. Se puede quitar con `apriltag:=false`: los agentes siguen funcionando, pero
  no reconocen la salida. El seguidor de pared y Pledge pueden salir igual siguiendo
  la pared; `frontier_explorer` no tiene otra forma de encontrarla (no busca salidas
  en el mapa: lo de fuera se queda desconocido en SLAM).
- `true` lo fuerza aunque el agente no lo use: `slam:=true` con `wall_follower` para
  que el juez guarde el mapa y su IoU.
- `nav2` arrastra `slam` (`STACK_NEEDS`): Nav2 navega sobre el `/map` y la TF
  `map -> odom` de SLAM. `nav2:=true slam:=false` falla.
- El log de arranque dice que ha decidido: `Agente wall_follower: apriltag`.
- Un agente nuevo: anadirlo a `AGENT_STACKS` (si no, el launch falla con
  `Agente desconocido`).
`start_x`/`start_y` es la celda de inicio (por defecto `0 0`): el bringup se la pasa
a `maze2world`, que mide desde ella las distancias de `meta.yaml`, y coloca el robot
en su centro. Por eso `x`/`y` ya no se pasan a mano en el bringup.

Orden de arranque dentro del bringup:
1. `maze.launch.py`: genera el laberinto y, cuando `maze2world` termina, abre Gazebo.
2. `spawn.launch.py`: arranca a la vez; el nodo `create` repite la peticion a
   Gazebo ("Requesting list of world names") hasta que responde.
3. `slam.launch.py`, `nav2.launch.py` y `apriltag.launch.py` (los que toquen segun
   el agente): cuando `create` termina, es decir, cuando el robot ya existe. Asi no
   hay avisos de TF, `/scan` o imagen por arrancar antes que el robot.
4. Agente y juez: tambien cuando `create` termina, los dos juntos (si `agent` no es
   `none`). Juntos para que el `start_timeout` del juez no corra mientras el agente
   aun no existe. El valor de `agent` va a los dos: al agente para elegir cual crear
   y al juez como `algorithm` para el CSV.
5. Cuando el juez termina (`exit`, `timeout` o `no_start`) se cierra todo
   (`OnProcessExit(juez) -> Shutdown`) y `ros2 launch` vuelve solo.

Cada pieza sigue siendo un launch independiente; el bringup solo las incluye. Asi
se puede lanzar o matar una sola (p. ej. matar SLAM en plena navegacion).

**Cuidado con una simulacion vieja abierta:** `create` mete el robot en el Gazebo que
encuentre. Si ya habia uno corriendo, aparece un segundo robot que publica en los
mismos `/odom` y `/tf` y obedece el mismo `/cmd_vel`. Antes de relanzar, cerrar
Gazebo (`pgrep -fa "gz sim"` para comprobarlo).

Paso de verdad: un mapa SLAM girado 18 grados y desplazado ~2 m respecto a la
verdad. El robot estaba en el Gazebo del bringup anterior, con otro laberinto
(`create` termino antes de que arrancara el Gazebo nuevo, y SLAM recibia scans con
hora de simulacion 14 s a los 4 s de lanzar).

Causa: `gz_sim.launch.py` lanza `sh -> ruby gz sim -> {gz sim server, gz sim gui}`.
Al cerrar, el launch solo mata el primero (`failed to terminate ... escalating to
SIGTERM`) y server y gui siguen vivos. El bringup ahora lo cubre de dos formas:
- Al arrancar, si ya hay un Gazebo, no lanza nada y sale con codigo 1
  (`Ya hay un Gazebo corriendo`). Un bucle de pruebas lo ve y puede parar.
- Cuando sale el proceso de Gazebo, mata los restos (`Gazebo ha dejado procesos
  vivos (server/gui): cerrandolos`); SIGINT y, si a los 3 s siguen, SIGKILL.

Si se cierra el launch a lo bruto (dos Ctrl+C, cerrar la terminal) la limpieza no
llega a ejecutarse; el siguiente bringup avisara. A mano:
`pkill -f '(^|/)gz sim( |$)'` (el patron evita matar shells con "gz sim" en el texto).

### Por partes (para depurar)

```bash
# Terminal 1: genera el laberinto en /tmp/maze (maze.sdf, maze.pgm, maze.yaml...) y abre Gazebo con el
ros2 launch maze_export maze.launch.py            # otra carpeta: folder:=/ruta; otro inicio: start_x:=1 start_y:=0

# Terminal 2: con Gazebo ya abierto, mete el robot en la celda de inicio (0.5, 0.5)
ros2 launch fuga_description spawn.launch.py      # otra posicion: x:=1.5 y:=0.5 (debe coincidir con start de meta.yaml)
# Otros argumentos de spawn.launch.py (los usa multi.launch.py): robot_name (fuga),
# keyboard (true), follow_camera (true), bridge_clock (true), headless, rviz

# Terminal 3: mover el robot (Ctrl+C no lo para; mandar velocidad 0)
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
# Mas comodo: teclado (publica en /cmd_vel)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Terminal 4: agente. El primer argumento elige cual: wall_follower (por defecto), pledge
# o frontier_explorer (este necesita SLAM y Nav2 ya lanzados)
ros2 run fuga_agents fuga_agents pledge --ros-args -p use_sim_time:=true
ros2 run fuga_agents fuga_agents frontier_explorer --ros-args -p use_sim_time:=true
ros2 run fuga_agents fuga_agents wall_follower --ros-args -p use_sim_time:=true -p side:=left -p velocity:=0.2

# Terminal 5: juez, a la vez que el agente. Al terminar escribe el CSV y sale
ros2 run fuga_eval judge_node --ros-args -p algorithm:=pledge
```

El agente es un argumento y no un parametro ROS porque hay que saberlo antes de crear
el nodo. `main.cpp` lo saca con `rclcpp::remove_ros_arguments()`, que quita los
`--ros-args ...`. Con un nombre desconocido sale con error en vez de lanzar otro:
el juez apuntaria en el CSV un agente que no es.

Desde la propia ventana de Gazebo, sin ROS: menu de plugins (los tres puntos, arriba
a la derecha) > **Key Publisher**, hacer clic en la escena y usar las flechas (espacio
para). Lo hacen los `TriggeredPublisher` del xacro: leen `/keyboard/keypress` (fijo,
es el topic del Key Publisher) y publican en `/<robot_name>/cmd_vel`. Solo existen
con `keyboard:=true` (por defecto); `multi.launch.py` los quita, porque todos los
robots leerian las mismas teclas. Ver que llegan las teclas:

```bash
gz topic -e -t /keyboard/keypress             # flechas: 16777234-16777237, espacio: 32
```

Tras cambiar el xacro hay que volver a spawnear el robot: lo mas sencillo es cerrar
los dos launch y relanzarlos.

## 6. Comprobar sensores y puente (con la simulacion corriendo)

En Gazebo todos los topics del robot llevan su nombre delante (`robot_name` del
xacro, `fuga` por defecto): el lidar publica en `/fuga/lidar` y el puente lo
renombra a `/scan` en ROS (el nombre que esperan slam_toolbox y nav2). Gazebo no
tiene namespaces: sin el prefijo, varios robots publicarian todos en `/lidar`.

El puente sale de `config/bridge.yaml`, que es una plantilla: `spawn.launch.py`
cambia `{robot}` por `robot_name` y escribe el resultado en `/tmp/bridge_<robot>_*.yaml`.
El lado ROS va con nombres relativos (`scan`, `odom`, `tf`...), asi que dentro de
un namespace salen como `/r0/scan`; `/clock` es absoluto (seccion 11).

Primero en Gazebo y luego en ROS. Si un topic sale en gz pero no en ROS, falla el
puente (`spawn.launch.py`); si no sale ni en gz, falla el sensor o falta el sistema
en el mundo (`Sensors` / `Imu`, los anade `maze_export`).

```bash
gz topic -l                                   # lado Gazebo: deben salir /fuga/imu y /fuga/lidar
gz topic -e -t /fuga/imu -n 1                 # un mensaje directo de Gazebo

ros2 topic list                               # lado ROS
ros2 topic echo /imu --once                   # frame_id: imu_link; parado, linear_acceleration.z ~ 9.8
ros2 topic echo /scan --once --field header   # frame_id: lidar
ros2 topic hz /imu                            # ~100 Hz
ros2 topic hz /scan                           # ~10 Hz
ros2 topic echo /ground_truth/pose --once     # pose real en el mundo, frame_id: maze
rqt_graph                                     # nodos y topics conectados
```

**WSL2 y gpu_lidar:** el lidar se calcula con el motor de render (ogre2). Si `/lidar`
no publica o Gazebo se cierra al cargar el robot, probar con render por software
(lento, pero funciona):

```bash
export LIBGL_ALWAYS_SOFTWARE=1                # en la terminal de maze.launch.py, antes de lanzar
```

## 7. TF y RViz

```bash
ros2 run tf2_tools view_frames                # frames.pdf: map -> odom -> base_link -> ruedas, caster, lidar, imu_link
ros2 run tf2_ros tf2_echo base_link lidar     # debe dar traslacion 0 0 0.05
rviz2 --ros-args -p use_sim_time:=true
```

Quien publica cada flecha de TF:

| Transformada | La publica |
|---|---|
| `map -> odom` | slam_toolbox (solo con SLAM) |
| `odom -> base_link` | plugin DiffDrive de Gazebo, por el puente `/tf` |
| `base_link -> lidar`, `imu_link`, `caster` | robot_state_publisher (joints fixed del URDF) |
| `base_link -> ruedas` | robot_state_publisher, a partir de `/joint_states` |

`spawn.launch.py` abre RViz con `fuga_description/config/fuga.rviz`: Fixed Frame
`map`, `Map` (`/map`), `RobotModel`, `TF` y `LaserScan` (`/scan`). **Sin SLAM (lo
normal con `wall_follower` y `pledge`) no existe `map`**: cambiar el Fixed Frame a
`odom` a mano en RViz, o lanzar con `slam:=true`.

**use_sim_time:** todo nodo que se anada (RViz, nav2, SLAM...) debe llevar
`use_sim_time:=true`. Los mensajes llevan la hora de Gazebo (`/clock`); con la hora
del sistema los descarta por antiguos y TF da errores de extrapolacion.

## 8. SLAM (slam_toolbox)

slam_toolbox en modo online asincrono construye el mapa mientras el robot se mueve.
Lo lanza el bringup; por separado (con mundo y robot ya corriendo):

```bash
ros2 launch fuga_slam slam.launch.py
ros2 launch fuga_slam slam.launch.py slam_params_file:=/ruta/otro.yaml   # probar otros parametros
```

slam_toolbox es un *lifecycle node*. `slam.launch.py` incluye el
`online_async_launch.py` de slam_toolbox con `use_lifecycle_manager:=true` y lanza
un `lifecycle_manager` de Nav2 (`lifecycle_manager_slam`, `node_names: [slam_toolbox]`)
que lo configura y activa por servicios. Sin eso, el launch de slam_toolbox lo
configura y espera el evento de transicion para activarlo; con varios robots
arrancando a la vez el evento a veces se pierde, SLAM se queda en `inactive` y no hay
`/map` (el explorador no se mueve y el planner de Nav2 no termina de activarse). Se
ve en el log: `lifecycle_manager_slam ... Managed nodes are active`. A mano:
`ros2 lifecycle get /slam_toolbox` (o `/r0/slam_toolbox`).

Parametros en `src/fuga_slam/config/mapper_params_online_async.yaml`. Cambiados
respecto al de slam_toolbox:

- `base_frame: base_link`. El de serie es `base_footprint`, que este robot no tiene;
  sin el cambio salen `Message Filter dropping message` y no hay mapa.
- `max_laser_range: 10.0`, el alcance del lidar del xacro.
- `scan_topic: scan` y `map_name: map`, relativos. Los de serie (`/scan`, `/map`)
  son absolutos y no cambian dentro de un namespace (seccion 11).
- Clave `/**` en vez de `slam_toolbox`: la clave del YAML se compara con el nombre
  completo del nodo, que en un namespace es `/r0/slam_toolbox`. Solo slam_toolbox
  carga este fichero, asi que el comodin no afecta a nadie mas.
- `resolution: 0.05` se deja igual a proposito: coincide con `maze.pgm`
  (20 px por celda de 1 m), asi el IoU no necesita remuestrear.

Guardar el mapa (genera `.pgm` + `.yaml`; necesita `nav2_map_server`):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/n1_slam --ros-args -p use_sim_time:=true
```

El origen del mapa SLAM es la pose de spawn (0.5, 0.5), no la esquina del laberinto
como en `maze.yaml`. Hay que tenerlo en cuenta al comparar con el PGM verdad.

Comparar con el PGM verdad (`scripts/map_iou.py`). Alinea el mapa con el `start` de
`meta.yaml` (yaw 0, como el spawn) y da el IoU de las celdas ocupadas:

```bash
ros2 run fuga_slam map_iou.py --slam ~/maps/n1_slam.yaml            # verdad: /tmp/maze/maze.yaml
ros2 run fuga_slam map_iou.py --slam ~/maps/n1_slam.yaml --tolerance 0.05 --diff /tmp/n1_diff.png
ros2 run fuga_slam map_iou.py --slam ~/maps/n1_slam.yaml --json      # para scripts
```

- `IoU`: sobre todo el laberinto. Si el agente no lo recorre entero sale bajo aunque
  el mapa sea bueno. `IoU explorado`: solo donde SLAM ha visto algo (+ 0.1 m).
- `precision`: muros de SLAM que existen. `recall`: muros verdad que SLAM ha visto.
- `--tolerance` (m) amplia los muros de los dos antes de comparar. Celda a celda
  (0) penaliza mucho: SLAM pinta la cara del muro (1 px) y la verdad el muro entero
  (2 px), y hay desfases de 1 px por deriva o redondeo.
- `--diff`: PNG. Negro, coinciden; rojo, solo SLAM; azul, solo verdad; gris, sin
  explorar.
- **El mapa y `/tmp/maze` deben ser del mismo laberinto**: cada bringup lo regenera
  (otra `seed` si es 0). Comprobar la `seed` de `meta.yaml`.

Comprobar que funciona:

```bash
ros2 run tf2_ros tf2_echo map odom    # al principio identidad; despues cambia poco y despacio
ros2 topic hz /map                    # una vez cada map_update_interval (5 s)
```

**Diagnostico si `map -> odom` es grande** (metros o decenas de grados): comparar
las tres poses **con el robot parado** (si se mueve, las lecturas no son del mismo
instante):

```bash
ros2 topic echo /ground_truth/pose --once     # verdad, en coordenadas de mundo
ros2 run tf2_ros tf2_echo odom base_link      # lo que cree la odometria
ros2 run tf2_ros tf2_echo map base_link       # lo que cree SLAM
```

`odom` y `map` nacen en el spawn: restar (0.5, 0.5) a la verdad antes de comparar.
En un laberinto de 10x10 ninguna de las dos puede pasar de ~9.5 m.

- `map` ~ verdad y `odom` lejos: la odometria deriva y SLAM la corrige (bien).
- `odom` ~ verdad y `map` lejos: SLAM perdido (muros duplicados en RViz). Suele ser
  aliasing: todos los pasillos de 1 m se parecen.
- Los dos lejos: la odometria deriva tanto que el scan matching ya no la recupera.

DiffDrive calcula la odometria con la velocidad de las ruedas, no con el movimiento
real: si el robot empuja un muro o patina, la odometria sigue sumando. Para aislarla:
`agent:=none` (sin SLAM), teleop, y comparar con la verdad tras una recta de 2 m, un giro de
360 grados y unos segundos empujando un muro.

## 9. Juez (fuga_eval)

Decide si una ejecucion ha terminado y como: si el robot ha salido del laberinto,
en cuanto tiempo y con que longitud de camino. Escribe una fila por ejecucion en
un CSV, para comparar agentes y laberintos.

**Estado:** libreria (`fuga_eval_lib`) y nodo (`judge_node`) probados con
ejecuciones completas en Gazebo: el bringup lo lanza, el juez escribe la fila y todo
se cierra. Para varios robots, el arbitro (seccion 12) reutiliza la misma libreria.

### Libreria (sin ROS)

| Fichero | Que hace |
|---|---|
| `judge.hpp` | `Judge`: maquina de estados ESPERANDO -> CORRIENDO -> TERMINADO |
| `meta.hpp` | `load_meta()`: lee `meta.yaml` (bounds, tamano, seed, camino mas corto) |
| `geometry.hpp` | `Point`, `Bounds`, `is_outside()` |
| `path_length.hpp` | Suma la distancia recorrida; solo cuenta un tramo cuando la pose se ha alejado `min_step` del ultimo punto contado, para que el ruido no la infle |
| `csv.hpp` | Cabecera, filas y `append_row()` del CSV de resultados |
| `ranking.hpp` | `rank()`: puesto de cada robot en una carrera (seccion 12) |

`Judge::update(t, p)` recibe cada pose con su hora:
- ESPERANDO: guarda la primera pose. Pasa a CORRIENDO cuando el robot se aleja mas
  de `start_threshold` (0.02 m); si no lo hace en `start_timeout` (30 s) -> `no_start`.
- CORRIENDO: acumula distancia. `exit` la primera vez que la pose queda fuera de
  `bounds` + `exit_margin` (0.2 m); `timeout` si pasan `timeout` (600 s).

Columnas del CSV: `date,algorithm,seed,width,height,difficulty,result,time_s,`
`path_length_m,shortest_m,exit_x,exit_y`.

### Nodo (`judge_node`)

Adaptador fino entre ROS y la libreria. Es un *lifecycle node*:
- `configure`: lee `meta.yaml` y crea el `Judge`. Si falla, `FAILURE` y se queda en
  `unconfigured`.
- `activate`: se suscribe a `/ground_truth/pose`. Es la salida: solo juzga mientras
  esta activo. Las suscripciones normales no se pausan con el estado, por eso se
  crea aqui y se suelta en `deactivate`; `cleanup` suelta tambien el `Judge`.
- El bringup lo lanza con `LifecycleNode(..., autostart=True)`, que hace
  configure + activate al arrancar. A mano:
  `ros2 lifecycle set /judge configure` y luego `activate`.
- Los parametros se declaran en el constructor y se leen en `configure`; asi
  `cleanup` -> `configure` vuelve a funcionar (declararlos dos veces lanza excepcion).
- Cada callback de transicion tiene que devolver `CallbackReturn`; sin `return`, es
  comportamiento indefinido.
- `JudgeConfig` sale de dos sitios: `bounds` de `meta.yaml` (con `load_meta()`), y
  `timeout`, `start_timeout`, `exit_margin`, `start_threshold` y `min_step` de
  parametros ROS. `meta.yaml` describe el laberinto; los tiempos y margenes son del juez.
- Otros parametros: `meta_file` (`/tmp/maze/meta.yaml`), `csv_file`
  (`/tmp/maze/results.csv`) y `algorithm` (nombre del agente para el CSV; el juez
  no puede adivinarlo).
- Se suscribe a `/ground_truth/pose`. **No a `/odom`**: la odometria deriva (ver
  seccion 8) y `meta.bounds` esta en coordenadas de mundo, como la verdad.
- La hora sale de `header.stamp` (hora de simulacion), no de `now()`, y con
  `rclcpp::Time(stamp).seconds()`. Solo `stamp.sec` redondea a segundos enteros y
  solo `stamp.nanosec` es la parte fraccionaria (vuelve a 0 cada segundo).
- Al terminar: log, fila en el CSV, mapa SLAM (ver abajo) y `rclcpp::shutdown()`,
  que hace que `spin()` vuelva y el proceso salga. Si `meta.yaml` no existe o esta mal,
  `configure` falla: log `FATAL`, `rclcpp::shutdown()` y sale con codigo 1 (el
  bringup tambien se cierra). Sin el `shutdown()` el proceso seguiria vivo en
  `unconfigured` y el bringup no se cerraria nunca. El arbitro hace lo mismo, y
  `race.launch.py` se cierra si el arbitro sale.
- Arrancarlo a la vez que el agente: la primera pose que recibe es el origen, y
  `start_timeout` (30 s) cuenta desde ella.

**Mapa al terminar** (`save_map`, por defecto `true`; el bringup le pasa si lanza
SLAM, ver seccion 5):
tras escribir el CSV, el juez lanza `map_saver_cli` y luego `map_iou.py --json`
(seccion 8) y deja en `map_dir` (`/tmp/maze/maps`; en el bringup, argumento `maps`):

```
<fecha>_<agente>_seed<seed>.pgm / .yaml   mapa SLAM
<fecha>_<agente>_seed<seed>_diff.png      comparacion con maze.pgm
<fecha>_<agente>_seed<seed>_iou.json      IoU, IoU explorado, precision, recall
```

- Se hace **antes** del `shutdown()` a proposito: el bringup cierra SLAM cuando sale
  el juez, asi que `/map` solo existe mientras el juez siga vivo. Tarda ~2 s.
- La verdad es el `maze.yaml` junto a `meta_file`: se compara en el momento, antes
  de que el siguiente bringup regenere `/tmp/maze`.
- `iou_tolerance` (m, por defecto 0) es el `--tolerance` de `map_iou.py`.
- Sin `/map` (SLAM caido, o el juez lanzado a mano con `save_map:=true` y sin SLAM), `map_saver_cli`
  falla a los ~2 s: log de error y el juez termina igual.
- El mapa es el ultimo `/map` publicado, que llega cada `map_update_interval`
  (5 s): pueden faltar los ultimos segundos antes de salir.
- Los comandos van por `ros2 run` (`map_capture.hpp`, rutas entre comillas
  simples): el juez necesita el entorno de ROS cargado, como cualquier nodo.

Callback de un metodo: `std::bind(&JudgeNode::callback, this, std::placeholders::_1)`.
El metodo necesita el objeto (`this`); `_1` es el hueco donde ROS pone el mensaje.
El `10` de `create_subscription` es la QoS: con un numero, perfil por defecto
(`reliable`, `volatile`) y cola de 10 mensajes. Publicador y suscriptor tienen que
ser compatibles (`best_effort` contra `reliable` no conecta y no da error).

### Baterias de pruebas

Cada `ros2 launch` vuelve solo cuando el juez termina, asi que basta un bucle. Cada
ejecucion anade una fila al mismo CSV (wall_follower y pledge ya van sin SLAM;
con `slam:=true` el juez guarda ademas el mapa y su IoU):

```bash
for seed in 1 2 3; do
  for agent in wall_follower pledge; do
    ros2 launch fuga_bringup bringup.launch.py seed:=$seed agent:=$agent \
      rviz:=false headless:=true rtf:=10 step:=0.005 \
      results:=$HOME/fuga_results.csv
  done
done
```

`results` fuera de `/tmp` para no perderlo al reiniciar.

### Acelerar la simulacion

```bash
ros2 launch fuga_bringup bringup.launch.py rtf:=10 step:=0.005 headless:=true rviz:=false
```

- `step`: paso de fisica (s). `maze2world` lo escribe en el `<physics>` de
  `maze.sdf` (`max_step_size`). Por defecto 0.001, el de Gazebo.
- `rtf`: maximo de veces mas rapido que el reloj real. El launch pasa
  `gz sim -z <rtf / step>` (pasos de fisica por segundo real).
- `headless:=true`: solo `gz sim server` (`-s`), sin GUI; tampoco pide a la GUI que
  la camara siga al robot.
- Es seguro porque todo va con hora de simulacion: el agente reacciona a cada
  `/scan`, el juez mide con el `stamp` de `/ground_truth/pose` y `exit_timeout`,
  `timeout` y `start_timeout` son segundos simulados.
- Factor real: `gz topic -e -t /stats` (campo `real_time_factor`).

**Por que `rtf` solo no basta.** Cada paso de fisica tiene un coste fijo
(~0.3 ms el laberinto solo, ~0.65 ms con el robot, medido en WSL2 con
`gz sim -s` y `-z` alto). Con pasos de 1 ms el techo es ~1.5x aunque se pida 10x, y
la CPU queda medio vacia: no es falta de potencia, es trabajo en serie por paso. El
lidar no es el freno (sin el sale igual), aunque renderiza por software (llvmpipe).
Medido con `gz sim -s` solo (sin ROS):

| paso  | rtf maximo |
|-------|------------|
| 1 ms  | ~1.5x      |
| 2 ms  | ~2.9x      |
| 3 ms  | ~4.7x      |
| 5 ms  | ~6.2x      |

Con todo el bringup (puente, agente, juez) se queda en ~5x con 5 ms.

**Por que 5 ms es seguro.** Mismo arco (0.2 m/s, 0.4 rad/s, 20 s) con pasos de 1 a
5 ms: el robot no rebota (z estable) y la pose final queda igual o mas cerca de la
teorica. Bringup con `seed:=42`, 5x5: 93.2 s / 26.47 m a 1 ms y 93.5 s / 26.49 m a
5 ms; con SLAM el IoU no empeora (0.35 a 1 ms, 0.45 a 5 ms, una ejecucion de cada).
Mejor un paso que divida los periodos de los sensores (IMU 10 ms, pose 20 ms, lidar
50 ms): 1, 2 o 5 ms. Con 3 o 4 ms salen a intervalos irregulares.

**JointStatePublisher** lleva `<update_rate>30</update_rate>`: sin el publica
`/joint_states` en cada paso de fisica, y el puente y robot_state_publisher gastaban
CPU que frenaba la simulacion acelerada (46 s -> 40 s en la prueba de arriba).
`/clock` sigue saliendo en cada paso; Gazebo no tiene opcion para espaciarlo.

## 10. Clientes de NavigateToPose

Mandan un goal a Nav2 (por defecto el origen del mapa, la casilla de salida),
imprimen el feedback y cancelan si la navegacion pasa de 30 s. Con Nav2 activo
(`nav2:=true agent:=none`, que lanza tambien SLAM):

```bash
ros2 run fuga_py_navigate_to_pose navigate_to_pose
ros2 run fuga_cpp_navigate_to_pose fuga_cpp_navigate_to_pose
```

El C++ es una libreria (`libnavigate_to_pose.so`, exportada) y el ejecutable solo
tiene el `main.cpp`. Para usarla desde otro paquete:

```cmake
find_package(fuga_cpp_navigate_to_pose REQUIRED)
target_link_libraries(mi_target PRIVATE fuga_cpp_navigate_to_pose::navigate_to_pose)
```

```xml
<depend>fuga_cpp_navigate_to_pose</depend>
```

```cpp
#include "fuga_cpp_navigate_to_pose/navigate_to_pose.hpp"
auto node = std::make_shared<fuga_cpp_navigate_to_pose::NavigateToPoseCpp>();
```

No hace falta `find_package` de `rclcpp`, `nav2_msgs`... para esta libreria: los trae
`ament_export_dependencies`. El header se instala en `include/<paquete>/<paquete>/`
(layout recomendado desde Humble) y el target exporta `include/<paquete>`, asi que
el `#include` es el mismo dentro y fuera del paquete.

Notas del C++ (`NavigateToPoseCpp`):

- `send_goal` devuelve un `std::shared_future<rclcpp_action::ResultCode>`. `main`
  espera con `rclcpp::spin_until_future_complete` y sale con 0 solo si es
  `SUCCEEDED`. Si el servidor no aparece en 10 s o rechaza el goal, el future vale
  `UNKNOWN`.
- La clase **no** llama a `rclcpp::shutdown()`: apaga el contexto global y pararia
  todos los nodos del proceso si se usa como libreria. Decide quien la usa.
- Cancelar: en C++ el `ClientGoalHandle` no tiene `cancel()` (en Python si,
  `goal_handle.cancel_goal_async()`); se hace con
  `action_client_->async_cancel_goal(goal_handle)`. El resultado llega despues a
  `result_callback` como `CANCELED`.
- `feedback->navigation_time` es un `builtin_interfaces/Duration` (`sec` +
  `nanosec`): se compara como `rclcpp::Duration(feedback->navigation_time)`. Lo mide
  Nav2 con su reloj, asi que con `use_sim_time` son segundos simulados (vale con la
  simulacion acelerada).
- `rclcpp::Duration` no puede ser `static constexpr` (destructor virtual, no es
  tipo literal): `static inline const`. `wait_for_action_server` pide un
  `std::chrono`, no un `rclcpp::Duration`.
- En el goal response el estado siempre es `ACCEPTED`: el resultado final
  (`SUCCEEDED`, `ABORTED`, `CANCELED`) solo se ve en `result_callback`.

## 11. Varios robots (multi.launch.py)

N robots en un solo Gazebo, cada uno en su laberinto. Cada robot lanza lo que use
su agente (misma tabla `AGENT_STACKS` que el bringup, seccion 5):

```bash
ros2 launch fuga_bringup multi.launch.py n:=3
ros2 launch fuga_bringup multi.launch.py n:=3 agent:=wall_follower,pledge,frontier_explorer  # uno por robot
ros2 launch fuga_bringup multi.launch.py n:=2 agent:=frontier_explorer detector:=opencv
ros2 launch fuga_bringup multi.launch.py n:=3 seed:=42          # el mismo laberinto para todos
ros2 launch fuga_bringup multi.launch.py n:=2 namespaced:=false # experimento: sin namespaces
ros2 launch fuga_bringup multi.launch.py --show-args
```

Argumentos propios: `n` (3), `folder` (`/tmp/maze_multi`), `gap` (12 m),
`agent` (uno para todos o uno por robot separados por comas), `namespaced` (`true`),
y los mismos `slam`/`nav2`/`apriltag`/`detector` y de laberinto que el bringup.
No lanza juez ni RViz: termina con Ctrl+C.

Que hace, en orden:
1. `maze2world` una vez por robot, en `<folder>/r<i>/` (`maze.sdf`, `meta.yaml`...).
   Con `seed:=0` cada laberinto sale al azar; con otra `seed` todos son iguales.
2. Junta los `maze.sdf` en `<folder>/world.sdf`: fisica, plugins y luz del primero,
   y los modelos de cada uno renombrados (`maze_r0`, `exit_tags_r0`,
   `ground_plane_r0`...) y desplazados su offset. Solo el primer suelo tiene
   colision: el plano es infinito y los demas serian coplanares.
3. Un solo Gazebo con ese mundo y un solo puente de `/clock`.
4. Por robot, dentro de `GroupAction([PushRosNamespace('r<i>'), SetRemap(...)])`:
   `spawn.launch.py` con `robot_name:=r<i>` (robot_state_publisher, puente y
   `create`) y, cuando sale su `create`, SLAM/Nav2/AprilTags y el agente.

**Offsets.** Se calculan solo en `compute_offsets()`: el laberinto *i* empieza en
x = *i* · (`width` + `gap`). Con ellos se colocan los laberintos y el spawn
(`start + 0.5 + offset`). `gap` es mayor que el alcance del lidar (10 m) para que un
robot no vea el laberinto de otro por las salidas. El log los muestra al arrancar
(`Offsets de los laberintos: r0 (0.0, 0.0), r1 (22.0, 0.0)`). La odometria, SLAM y
los agentes no los necesitan (todo nace en el spawn de cada robot); la pose real
(`/r<i>/ground_truth/pose`) si va en coordenadas del mundo: el arbitro (seccion 12)
resta el offset antes de compararla con el `meta.yaml` del robot.

`wait_for_start:=true` (por defecto `false`) pasa el parametro a cada agente: espera
quieto a la salida del arbitro (seccion 12). Lo usa `race.launch.py`.

**Que separa a los robots** (cada trampa, con su arreglo):

| Trampa | Arreglo |
|---|---|
| Gazebo no tiene namespaces: con `<topic>lidar</topic>` todos publican en `/lidar` | `robot_name` en el xacro delante de cada topic (`r0/lidar`) y `{robot}` en la plantilla del puente |
| `/tf` y `/tf_static` son nombres absolutos: el namespace no los cambia y todos los arboles se mezclarian | `SetRemap('/tf' -> 'tf')` y `'/tf_static' -> 'tf_static'` en el grupo de cada robot; vale tambien para los nodos de los launches incluidos (slam_toolbox no remapea tf por su cuenta) |
| Topics absolutos en codigo o YAML (`/scan`, `/map`, `/odom`, `/camera/image_raw`) | Relativos: SLAM, `nav2_params.yaml`, `apriltag.launch.py` y `apriltag_finder.cpp` |
| Claves de YAML por nombre de nodo (`slam_toolbox:`) no casan con `/r0/slam_toolbox` | `/**` en el de SLAM; a Nav2 se le pasa `namespace:=r0` y `navigation_launch.py` mete los parametros bajo esa clave |
| `/clock`: relativo saldria como `/r0/clock`, pero `use_sim_time` lo lee en `/clock` | Absoluto en la plantilla del puente y un solo puente de clock (`bridge_clock:=false` en cada spawn) |
| Teclado: el Key Publisher publica siempre en `/keyboard/keypress` | `keyboard:=false` en cada spawn |
| Nombre del modelo: `/model/fuga/pose`, `follow` de la camara | `entity_name` = `robot_name`; `follow_camera:=false` |

Lo que devuelve un event handler no hereda el namespace del grupo donde se
registro: por eso lo que arranca al salir `create` va en su propio grupo con
`PushRosNamespace` y `SetRemap`. Cada robot espera a **su** `create`, que se
reconoce por `expanded_node_namespace` (`/r0`).

**Experimento** (`namespaced:=false`): mismos robots, sin namespace ni remap. Se ve
el choque: `/scan` con 2 publishers, `/tf` con 4 y nodos con el mismo nombre
(`WARNING: ... nodes in the graph that share an exact name`). Sin namespaces todos
los `create` son iguales, asi que lo de despues de `create` se arranca enseguida.

Comprobar con la simulacion corriendo:

```bash
ros2 topic list | grep /r1/                           # scan, odom, tf, map (con SLAM)...
ros2 node list                                        # /r0/wall_follower, /r1/slam_toolbox...
ros2 topic echo --once /r1/ground_truth/pose          # x ~ offset de r1 + posicion en su laberinto
gz topic -l | grep r1/                                # lado Gazebo: /r1/lidar, /r1/odom...
# tf2_echo escucha /tf: remapearlo al del robot
ros2 run tf2_ros tf2_echo odom base_link --ros-args -r /tf:=/r0/tf -r /tf_static:=/r0/tf_static
# RViz de un robot: lo mismo
rviz2 --ros-args -r /tf:=/r0/tf -r /tf_static:=/r0/tf_static -p use_sim_time:=true
```

Coste: cada robot con `frontier_explorer` lleva su slam_toolbox y su Nav2 completo.
Con dos, Nav2 tarda mas en activarse. Mientras no esta activo, Nav2 rechaza los goals
(`UNKNOWN`) y el explorador los reintenta en el siguiente tick; solo descarta una
frontera si Nav2 lo intento y no llego (`ABORTED`).

## 12. Carrera (race.launch.py)

```bash
ros2 launch fuga_bringup race.launch.py n:=3 seed:=7 agent:=wall_follower,pledge,frontier_explorer
ros2 topic echo /race_status
ros2 lifecycle get /arbiter
ros2 launch fuga_bringup race.launch.py n:=2 width:=3 height:=3 headless:=true bag:=false  # prueba rapida
```

`multi.launch.py` (seccion 11) mas el arbitro. Argumentos propios: `timeout` (600 s),
`start_timeout` (60 s), `bag` (`true`), `results` (CSV, vacio = no escribe) y
`exit_on_finish` (`false`: sigue abierto al terminar, Ctrl+C).

**Mensajes** (`fuga_interfaces`):
- `RobotResult`: `name`, `algorithm`, `state` (`WAITING`, `RUNNING`, `EXIT`,
  `TIMEOUT`, `NO_START`), `time_s`, `path_length_m`, `rank` y `coverage`. Al
  cambiar un mensaje hay que recompilar todos los paquetes que lo usan
  (`--packages-above fuga_interfaces`): si no, el que quedo con el layout viejo
  revienta al recibirlo (`free(): invalid pointer`).
- `RaceStatus`: `header`, `state` (`WAITING`, `RUNNING`, `FINISHED`) y
  `RobotResult[] robots`, en el orden del parametro `robots`.
- Paquete solo de interfaces: `rosidl_generate_interfaces` en el CMake y
  `<member_of_group>rosidl_interface_packages</member_of_group>` en el
  `package.xml` (sin el, compila pero no genera nada). Desde otro paquete C++:
  `find_package(fuga_interfaces)` y `${fuga_interfaces_TARGETS}` en
  `target_link_libraries`.
- No hay `srv/StartRace`: dar la salida es activar el arbitro.

**Arbitro** (`arbiter_node`, en `fuga_eval`). *Lifecycle node*, como el juez:
- Parametros: cinco listas con un elemento por robot, en el mismo orden
  (`robots`, `algorithms`, `meta_files`, `offsets_x`, `offsets_y`), y los mismos
  `timeout`, `start_timeout`... que el juez. `race.launch.py` las rellena con los
  `compute_offsets()` de `multi.launch.py`.
- `configure`: comprueba que las listas tengan el mismo tamano, lee el `meta.yaml`
  de cada robot y crea un `Judge` por robot.
- `activate`: la salida. Una suscripcion a `/<robot>/ground_truth/pose` por robot;
  la lambda captura el indice (`[this, i]`) para saber de quien es cada pose. A cada
  pose le resta el offset del robot (coordenadas del mundo -> de su laberinto).
- Publica `/race_status` y `/race_markers` solo cuando algo cambia (un robot empieza
  a moverse o termina), no con cada pose. QoS `transient_local`: quien se suscribe
  tarde (RViz, un agente, `ros2 topic echo`) recibe el ultimo. Para verlo con echo
  hace falta `--qos-durability transient_local`.

**Clasificacion** (`rank()` en `ranking.hpp`, sin ROS, con gtest): solo se clasifican
los `exit`, por tiempo; si empatan en tiempo, gana el recorrido mas corto; si empatan
en los dos, comparten puesto y se salta el siguiente (1, 1, 3). `timeout`,
`no_start` y los que siguen corriendo tienen puesto 0. El tiempo cuenta desde que
cada robot empieza a moverse, asi que uno que aun corre puede acabar por delante de
uno ya clasificado: los puestos son definitivos solo cuando terminan todos.

**La salida.** Activar el arbitro no para a los robots: sin mas, los agentes
arrancan en cuanto se lanzan y pueden salir antes de que el arbitro escuche.
- `FugaAgent` (la base de los tres agentes) tiene el parametro `wait_for_start`. Con
  `true`, `step()` no hace nada hasta que `/race_status` llega con `RUNNING`. Se
  suscribe con `transient_local` y topic absoluto (los agentes estan en `/r<i>`, el
  arbitro en la raiz). Una vez dada, la salida no se quita: si el agente dejara de
  llamar a `step()`, el DiffDrive seguiria aplicando el ultimo `cmd_vel`.
- `race.launch.py` lanza el arbitro sin `autostart`. Lo configura cuando arranca
  su proceso (`OnProcessStart` + `ChangeState`) y lo activa cuando estan las dos
  cosas: el arbitro en `inactive` (su linea "Arbitro configurado"; `transition_event` se puede perder al arrancar) y todos los procesos
  `fuga_agents` arrancados (`OnProcessStart` con una funcion como `target_action`,
  que cuenta). Si luego se desactiva para pausar, no se reactiva solo.
- `wait_for_start` se fuerza con `SetLaunchConfiguration` antes de los argumentos de
  `multi`: `DeclareLaunchArgument` solo pone su valor por defecto si no hay ninguno.
- SLAM, Nav2 y el detector si arrancan antes de la salida: el explorador sale con
  Nav2 ya activo. Aun asi tarda en moverse, por eso `start_timeout` es 60 s.
- Los agentes no reciben la salida en el mismo instante: hasta ~3 s de diferencia
  con 3 robots (descubrimiento DDS de la suscripcion). No cambia la clasificacion,
  porque cada uno se cronometra desde que se mueve.

**RViz** (`fuga_bringup/rviz/race.rviz`): un `MarkerArray` de textos
(`TEXT_VIEW_FACING`) encima de cada laberinto y un titulo. Van en el frame `world`
de Gazebo, que nadie publica en TF: como es el *Fixed Frame* de la vista, RViz no
necesita TF para dibujarlos. La pantalla usa `Durability: Transient Local`. Textos
sin tildes: la fuente de RViz puede no tenerlas.

**rosbag2.** `ros2 bag record -o <folder>/bags/race_<fecha>` con `/clock`,
`/race_status`, `/race_markers` y `/r<i>/ground_truth/pose`; sin sensores, para que
el bag no sea enorme (45 s de carrera: ~40 000 mensajes, casi todos `/clock`). Se
cierra bien con Ctrl+C. Revisar y reproducir:

```bash
ros2 bag info /tmp/maze_multi/bags/race_<fecha>
ros2 bag play /tmp/maze_multi/bags/race_<fecha> -r 4
ros2 topic echo /race_status fuga_interfaces/msg/RaceStatus   # con el tipo: aun no hay publisher
rviz2 -d $(ros2 pkg prefix fuga_bringup)/share/fuga_bringup/rviz/race.rviz
```

## 13. Benchmark (benchmark.py)

```bash
ros2 run fuga_bringup benchmark.py --seeds 17 --difficulties 10,5,0 \
    --agents wall_follower,pledge,frontier_explorer,graph_explorer,policy_agent \
    --step 0.005 --out docs/benchmark/races.csv
ros2 run fuga_bringup plot_benchmark.py docs/benchmark/races.csv   # -> races.md y races.png
```

- Una carrera por (semilla, dificultad) con `race.launch.py headless:=true bag:=false
  exit_on_finish:=true results:=<csv>`. Semillas desde 1: con `seed:=0` maze2world
  elige una al azar *para cada robot* y cada uno corre en un laberinto distinto.
- El arbitro escribe una fila por robot al terminar (`results_file`; cabecera en
  `race_csv_header()`) y, con `exit_when_finished`, sale con un timer de 0 s; el
  `OnProcessExit` del arbitro cierra todo el launch.
- Reanudable: salta las combinaciones que ya tienen filas en el CSV. Una carrera
  colgada (limite de reloj: 180 s + 4 x timeout) se mata con todo su grupo de
  procesos (`start_new_session=True` + `os.killpg`) y se repite al reanudar.
- **Duracion:** con 5 robots, una carrera que agota los 300 s tardo 769 s reales con el
  paso de fisica por defecto (0.001) y 490 s con `--step 0.005 --rtf 3`. No mezclar
  pasos en un mismo CSV.
- **Maniobra de salida** (`plan_exit()`): el piloto descubrio que, viendo el tag desde
  la celda de al lado, el robot iba en diagonal contra el marco; las ruedas patinaban y
  por odometria se creia fuera. Ahora solo se salta el punto de delante si esta alineado.
- **Cobertura** (`CellCoverage`, `coverage.hpp`): fraccion de celdas de 1 m en las
  que ha estado el robot, con la pose real de Gazebo. Va en `RobotResult.coverage`.
- **Memoria:** una carrera de 3 robots con SLAM y Nav2 usa ~3 GB y Gazebo varios
  nucleos. No entrenar ni compilar a la vez: con poca CPU el rtf cae y con poca RAM
  WSL se cae entero.
- **CI** (`.github/workflows/ci.yml`): `ros-tooling/setup-ros` + `action-ros-ci`
  en un contenedor `ubuntu:noble`, compila y pasa los tests de todos los paquetes.
  Sin ONNX Runtime, `fuga_agents` compila sin `policy_agent`.
- **Dockerfile:** `FROM ros:jazzy`, `rosdep install` con solo los `package.xml`
  (capa cacheable), compila y pasa los tests al construir la imagen.

## 14. Agente que aprende (tools/fuga_rl + policy_agent)

Explicacion larga en `docs/09_agente_que_aprende.md`. Resumen:

- `tools/fuga_rl` es un proyecto Python con `uv` (`COLCON_IGNORE`: colcon no lo ve).
  Torch de CPU (indice `pytorch-cpu` en `pyproject.toml`). Con ROS sourced, el
  `PYTHONPATH` mete plugins de pytest de ROS: `addopts` los desactiva.
- Entorno `FugaMazeEnv` (gymnasium): 36 rayos (cada 10 grados desde -pi, hasta 4 m),
  sin y cos del yaw relativo al inicio, 5 acciones discretas (v, w) cada 0,1 s.
  Rayos por pasos de 2 cm sobre la rejilla del PGM; choque = el centro cae en los
  muros dilatados con el radio del robot (0,15 m); al chocar se desliza por el muro.
- Contrato con C++ (`policy_observation.hpp`): `N_RAYS`, `MAX_RANGE`, `DT` y
  `ACTIONS` escritos en los dos lados. El C++ coge el rayo del scan mas cercano a
  cada angulo; el lidar va de -pi a pi con 360 muestras (los extremos coinciden),
  asi que no se puede envolver con modulo n.
- `policy_agent` hereda de `FugaAgent` (espera la salida y hace la maniobra del tag).
  `PolicyModel` (ONNX Runtime) guarda `(h, c)` entre pasos. Timer con el reloj del
  nodo: con `use_sim_time` va en tiempo simulado.
- ONNX Runtime: tarball oficial en `~/.local/onnxruntime` (su `onnxruntimeConfig.cmake`
  apunta a carpetas que no existen: se usa `find_path`/`find_library`).
  `INSTALL_RPATH_USE_LINK_PATH` para que el binario instalado lo encuentre.
- `torch.onnx.export(..., dynamo=False)`: el exportador antiguo da un aviso de
  obsoleto pero exporta la LSTM sin problemas.

### graph_explorer (sin red, sin SLAM)

- Explora las celdas de 1 m con `/scan` y `/odom`: `CellGraph` (lados abiertos y
  celdas visitadas) y `GraphDriver` (a la celda sin visitar mas cercana). Logica pura
  en `graph_driver.cpp`, copia de `tools/fuga_rl/fuga_rl/driver.py`.
- Si se cambia un lado, cambiar el otro y regenerar el episodio del test de paridad,
  desde `tools/fuga_rl`:
  `uv run python -m fuga_rl.driver --parity ../../src/fuga_agents/test/driver_parity.txt`
- Corrige la deriva en cada paso ajustando los rayos a la rejilla de muros (minimos
  cuadrados con Eigen). Solo corrige dentro de la celda: si el error pasa de media
  celda, se pierde.
- Supone celdas de 1 m, salir centrado en la celda y con yaw 0 (como hace spawn).

## 15. Pendiente

- `package.xml`: rellenar `<description>` en `fuga_description`, `fuga_agents`,
  `fuga_slam` y `fuga_eval`, y `<license>` en `maze_export` (siguen con TODO).
- Tests gtest de `fuga_eval_lib`: hay `test_judge.cpp`, `test_ranking.cpp` y
  `test_map_capture.cpp`, `test_coverage.cpp` y `test_csv.cpp`; faltan `PathLength`
  y `meta`.
- Tamano de celda (1 m) duplicado: `kCell` en `maze_export/export.hpp`, el `+ 0.5`
  con que `bringup.launch.py` pasa de `start_x`/`start_y` a la posicion del spawn y
  `CELL` en `multi.launch.py`. Si cambia, tocar los tres (o que los launch lo lean
  de un sitio comun).
- Diagnosticar la deriva de la odometria (seccion 8).
- RViz: un `.rviz` para cuando no hay SLAM, con Fixed Frame `odom`.
- Nav2: `fuga_nav` (parametros en `config/nav2_params.yaml`, copia de los de
  `nav2_bringup` con radio 0.16 m y `min_height` 0.05 en `collision_monitor`).
  Falta ajustar velocidades y costmaps a las celdas de 1 m. Clientes de
  `NavigateToPose` en Python (`fuga_py_navigate_to_pose`) y C++
  (`fuga_cpp_navigate_to_pose`, N5), ver seccion 10.
- Carrera (seccion 12): en RViz, ademas de los textos, los laberintos y los robots; nombres cortos de agente
  (`wall`, `explorer`); vista en RViz de un robot con SLAM dentro de la carrera.
- `frontier_explorer`: si Nav2 no llega a activarse nunca, reintenta el mismo goal
  cada tick sin rendirse.
- `base_footprint` (en el suelo, hijo de `base_link`) existe porque
  `collision_monitor` y `docking_server` de Nav2 lo usan por defecto. Sin el,
  `collision_monitor` no deja pasar ninguna velocidad a `/cmd_vel`.
- No instalado aun: `robot_localization` (fusionar IMU + odometria). Al usarlo:
  `exec_depend` en el package.xml y `rosdep install`.
