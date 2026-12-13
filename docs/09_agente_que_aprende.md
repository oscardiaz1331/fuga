# N9 · El agente que aprende (y cómo funciona gymnasium)

Este documento tiene dos partes. La primera explica **gymnasium**, PPO y la
memoria LSTM desde cero, con nuestro código como ejemplo. La segunda cuenta qué
se ha construido en N9, cómo usarlo y qué ha salido.

Código: `tools/fuga_rl/` (Python, entorno con `uv`) y `src/fuga_agents/`
(`policy_agent` en C++ con ONNX Runtime).

---

## Parte 1 · Aprender gymnasium con este proyecto

### 1.1 La idea: un agente, un entorno y un bucle

El aprendizaje por refuerzo (RL) es siempre el mismo bucle:

```text
           acción a_t
  agente ─────────────▶ entorno
     ▲                    │
     └────────────────────┘
   observación o_{t+1}, recompensa r_{t+1}
```

El agente no sabe nada del laberinto. Solo prueba acciones, recibe recompensas
y ajusta su **política** (la función que va de observación a acción) para
conseguir más recompensa a la larga.

**Gymnasium** (el sucesor de OpenAI Gym) no entrena nada: es solo el
**contrato** de cómo se escribe un entorno. Como todos los entornos cumplen el
mismo contrato, cualquier librería de algoritmos (Stable-Baselines3, RLlib,
CleanRL…) puede entrenar en cualquier entorno.

### 1.2 El contrato: `reset()` y `step()`

Un entorno es una clase que hereda de `gymnasium.Env` y define cuatro cosas:

```python
class FugaMazeEnv(gym.Env):
    def __init__(self, ...):
        self.observation_space = spaces.Box(-1.0, 1.0, (38,), np.float32)
        self.action_space = spaces.Discrete(5)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)          # siembra self.np_random
        ...                               # elige laberinto, coloca el robot
        return observation, info

    def step(self, action):
        ...                               # mueve el robot DT segundos
        return observation, reward, terminated, truncated, info
```

- **`observation_space`** dice qué forma tienen las observaciones. `Box` es un
  vector de reales con límites; aquí son 38 números entre −1 y 1.
- **`action_space`** dice qué acciones existen. `Discrete(5)` son los enteros
  0…4. Hay también `Box` para acciones continuas (p. ej. v y ω reales).
- **`reset()`** empieza un episodio (un intento de escapar) y devuelve la
  primera observación.
- **`step(a)`** aplica una acción y devuelve cinco cosas:
  - `observation`: lo que el agente ve ahora.
  - `reward`: un número; el agente quiere que la suma sea grande.
  - `terminated`: el episodio ha acabado por algo del propio problema (aquí:
    ha salido del laberinto).
  - `truncated`: se ha cortado por tiempo (aquí: `max_steps`). La diferencia
    importa: si se corta por tiempo, el algoritmo sabe que «el futuro seguía»
    y no lo trata como un final.
  - `info`: un diccionario libre para métricas. Lo usamos para `is_success`,
    tiempo, recorrido y cobertura al final del episodio.

El bucle que escribe cualquiera que use un entorno:

```python
env = FugaMazeEnv(load_pool('mazes/train'))
obs, info = env.reset(seed=0)
done = False
while not done:
    action = env.action_space.sample()            # agente aleatorio
    obs, reward, terminated, truncated, info = env.step(action)
    done = terminated or truncated
print(info)   # {'is_success': False, 'time': ..., 'coverage': ...}
```

Pruébalo en una consola (`uv run python`) y mira `env.render()`: devuelve una
imagen RGB (muros en negro, camino en azul, robot en rojo) que puedes guardar
con `PIL.Image.fromarray(env.render()).save('ep.png')`.

### 1.3 Aleatoriedad reproducible: `np_random`

`super().reset(seed=seed)` crea `self.np_random`, un generador de numpy. Todo lo
aleatorio del entorno (qué laberinto, el ruido, el deslizamiento) sale de ahí.
Con la misma semilla, el mismo episodio: imprescindible para depurar y para
evaluar siempre en las mismas condiciones.

### 1.4 Wrappers y entornos vectorizados

- Un **wrapper** envuelve un entorno y cambia o añade algo sin tocarlo. En
  `train.py` usamos `Monitor`, de Stable-Baselines3, que apunta la recompensa
  y la duración de cada episodio (y `is_success`) para el log.
- Un **VecEnv** junta N copias del entorno y las avanza a la vez: `step()`
  recibe N acciones y devuelve N observaciones. El algoritmo recoge así más
  experiencia por cada pasada de la red. Usamos `DummyVecEnv` (las 16 copias en
  el mismo proceso). `SubprocVecEnv` usaría un proceso por copia, pero con 8 GB
  de RAM no compensa: el cuello de botella es entrenar la LSTM, no simular.
- Cuando un episodio de un VecEnv acaba, **se reinicia solo**. Por eso no
  verás `reset()` en el código de entrenamiento.

### 1.5 PPO en una página

Stable-Baselines3 trae los algoritmos. Usamos **PPO** (Proximal Policy
Optimization), el caballo de batalla del RL moderno. Tiene dos redes (o dos
cabezas):

- **Actor (política) π(a | o):** da una probabilidad para cada acción. Para
  actuar se muestrea (al entrenar, para explorar) o se coge la más probable
  (`deterministic=True`, al evaluar y en el robot).
- **Crítico (valor) V(o):** estima cuánta recompensa futura queda desde aquí.
  Solo sirve para entrenar; el robot no lo usa.

Cada iteración:

1. **Rollout:** juega `n_steps` pasos en cada uno de los `n_envs` entornos
   (16 × 64 = 1024 pasos) con la política actual y lo guarda todo.
2. **Ventaja (GAE):** para cada paso calcula si la acción salió *mejor o peor
   de lo esperado*: recompensa obtenida + valor del siguiente estado − valor
   estimado. `gamma` (0,995) descuenta el futuro: a 10 Hz, mira unos 200 pasos
   (20 s) por delante. `gae_lambda` (0,95) suaviza esa estimación.
3. **Actualización:** sube la probabilidad de las acciones con ventaja
   positiva y baja la de las negativas, durante `n_epochs` pasadas sobre esos
   datos en lotes de `batch_size`. El truco de PPO es el **clipping**: no deja
   que la política cambie demasiado de golpe (ratio limitado a 1 ± 0,2), así
   no se estropea lo aprendido con un lote malo.
4. `ent_coef` (0,01) premia un poco la **entropía**: que no se obsesione pronto
   con una acción y siga explorando.

En el log de entrenamiento (`runs_train.log`) mira sobre todo:

| Línea | Qué dice |
| --- | --- |
| `rollout/ep_rew_mean` | recompensa media por episodio: debe subir |
| `rollout/success_rate` | fracción de episodios que salen del laberinto |
| `rollout/ep_len_mean` | pasos por episodio: baja si sale antes |
| `train/entropy_loss` | va hacia 0 cuando la política se vuelve más segura |
| `train/explained_variance` | qué tal predice el crítico: cerca de 1 es bueno |

### 1.6 Por qué una LSTM: la memoria

Con solo los rayos del lidar, la política es **reactiva**: ve un pasillo y
decide, sin recordar por dónde ha pasado. Lo mejor que puede aprender así es
algo como la mano en la pared. Eso falla en laberintos con islas: da vueltas
alrededor de una isla para siempre (lo ves en el benchmark de N8 con
dificultad < 10).

Para recordar le damos una **LSTM**, una red recurrente con un estado interno
`(h, c)` que se actualiza en cada paso:

```text
(obs_t, h_{t-1}, c_{t-1})  ──LSTM──▶  (h_t, c_t)  ──MLP──▶  logits de las 5 acciones
```

El estado es la memoria: un vector de 64 números que la red aprende a usar
(p. ej. «ya he girado mucho a la izquierda», «este pasillo ya lo he visto»).
Por eso la observación incluye el **yaw relativo al inicio** (como el
contador de giros de Pledge): con eso y la memoria puede saber hacia dónde va.

**RecurrentPPO** (de `sb3-contrib`) es PPO con LSTM. Tres cosas cambian:

- `predict()` recibe y devuelve el estado: `action, state = model.predict(obs,
  state=state, episode_start=start)`. Al principio de cada episodio el estado
  vuelve a cero (`episode_start=True`).
- Para entrenar, la LSTM se recorre hacia atrás en el tiempo (BPTT) sobre
  secuencias de `n_steps`. Por eso `n_steps` cuesta caro: con 256 cada
  actualización tardaba 14 s; con 64 tarda 0,4 s (unas 10 veces más rápido en
  total), sin perder la memoria larga, porque el estado se sigue pasando de
  un trozo al siguiente.
- Hay dos LSTM, una del actor y otra del crítico. Al robot solo le hace falta
  la del actor.

### 1.7 La recompensa es el diseño

El agente optimiza exactamente lo que le pagas, no lo que querías. Nuestra
recompensa (en `env.py`):

| Evento | Recompensa | Para qué |
| --- | --- | --- |
| cada paso (0,1 s) | −0,01 | prisa: salir antes vale más |
| chocar con un muro | −0,05 | no empujar paredes |
| entrar en una celda nueva | +0,5 | explorar en vez de dar vueltas en el sitio |
| salir del laberinto | +10 + 0,5 × celdas sin visitar | el objetivo; salir nunca paga menos que seguir explorando |

El bonus de celda es **reward shaping**: una pista intermedia. Sin ella, al
principio casi ningún episodio sale y no hay señal de la que aprender.

Lo que pasó de verdad, como ejemplo de por qué esto es diseño: la primera
versión pagaba −0,2 por choque y +0,1 por celda. A los 500k pasos la política
**giraba en el sitio el 100 % del tiempo**: no chocaba nunca y solo pagaba el
−0,01 por paso. Moverse era arriesgado (choques) y poco rentable (celdas
baratas), así que el óptimo local era quedarse quieto. Se vio con un
histograma de acciones del checkpoint, no en la curva de recompensa, que
parecía «estable». Con −0,05 y +0,5 se mueve.

¿Y por qué la salida paga las celdas que faltan? Con +0,5 por celda, un
laberinto de 7×7 da hasta 24,5 explorando entero, más que los +10 de salir: la
política aprendería a esquivar la puerta para seguir cobrando. Pagando al
salir todo lo que quedaba por cobrar, salir siempre es lo mejor.

### 1.8 Del simulador 2D a Gazebo: aleatorización

El entorno 2D es mucho más simple que Gazebo: rayos perfectos, muros
perfectos y un robot que obedece sin inercia. Si la política solo ha visto
ese mundo, en Gazebo falla (el famoso *sim-to-real gap*, aquí *sim-to-sim*).
La defensa es **aleatorizar** en cada episodio lo que no controlamos
(`Randomization` en `env.py`):

- ruido gaussiano en los rayos (desviación nueva en cada episodio, hasta 2 cm)
  y rayos perdidos (2 %), que leen el máximo;
- muros más gruesos, de 0 a 2 píxeles más (pasillos de hasta 0,2 m más estrechos);
- deslizamiento: v y ω multiplicados por (1 + ruido del 10 %);
- orientación inicial al azar.

Si la política funciona en todas esas variantes, Gazebo es «una más».

---

## Parte 2 · Qué hay en N9

### 2.1 Piezas

| Pieza | Dónde | Qué hace |
| --- | --- | --- |
| Laberintos | `fuga_rl/maze.py` | carga `maze.pgm` + `meta.yaml` de maze2world; `generate_pool()` crea los pools de entrenamiento (semillas 1000…1399) y de test (1…100), de 3×3 a 7×7 y dificultad 0…10 |
| Entorno | `fuga_rl/env.py` | `FugaMazeEnv`: 36 rayos (uno cada 10°, hasta 4 m), yaw, 5 acciones a 10 Hz, choques con deslizamiento por el muro, salida = 0,2 m fuera del borde (como el juez) |
| Entrenamiento | `fuga_rl/train.py` | RecurrentPPO, LSTM de 64, 16 entornos |
| Evaluación | `fuga_rl/evaluate.py` | un episodio determinista por laberinto de test, tabla por dificultad |
| Export | `fuga_rl/export_onnx.py` | ONNX del actor + fichero de paridad |
| Tests Python | `tests/test_env.py` | rayos, choques, salida, truncado, yaw |
| Observación C++ | `fuga_agents/policy_observation.*` | `/scan` → los mismos 36 rayos que el entorno; gtest |
| Modelo C++ | `fuga_agents/policy_model.*` | ONNX Runtime, guarda `(h, c)` entre pasos |
| Nodo | `fuga_agents/policy_agent.*` | cada 0,1 s (tiempo simulado): scan + yaw → acción → `/cmd_vel` |
| Paridad | `test/test_policy_parity.cpp` | C++ frente a los logits de PyTorch, tolerancia 1e-4 |

La «observación» y la «tabla de acciones» están escritas dos veces, en
`env.py` y en `policy_observation.hpp`. Es un contrato: si cambias una, cambia
la otra. `PolicyModel` comprueba al cargar que el tamaño de la observación y
el número de acciones del `.onnx` coinciden, para que un desajuste falle al
arrancar y no a mitad de carrera.

### 2.2 El modelo ONNX

ONNX es un formato estándar de redes. `export_onnx.py` saca solo el **actor**
y lo exporta como **un paso**:

```text
entradas:  obs (1, 38)   h (1, 1, 64)   c (1, 1, 64)
salidas:   logits (1, 5) h_out (1, 1, 64) c_out (1, 1, 64)
```

`policy_agent` empieza con `h = c = 0` y en cada paso vuelve a meter
`h_out`/`c_out`: el bucle recurrente lo hace el nodo, no el grafo. La acción
es el índice del logit mayor (lo mismo que `deterministic=True`).

**Paridad:** `export_onnx.py` conduce un episodio real con el modelo PyTorch y
guarda 200 observaciones con sus logits en `policy_parity.txt`. Comprueba
ONNX Runtime en Python y el gtest `test_policy_parity` comprueba ONNX Runtime
en C++, arrastrando el estado por toda la secuencia: error máximo < 1e-4.

### 2.3 Cómo usarlo

```bash
# Entorno Python (una vez)
cd tools/fuga_rl && uv sync

# Laberintos (necesita el workspace compilado y sourced, usa maze2world)
source ../../install/setup.bash
uv run python -m fuga_rl.maze --out mazes

# Tests del entorno
uv run pytest

# Entrenar (~30 min en CPU), evaluar en laberintos no vistos y exportar
uv run python -m fuga_rl.train --steps 3000000 --out runs/ppo_lstm
uv run python -m fuga_rl.evaluate runs/ppo_lstm/model.zip
uv run python -m fuga_rl.export_onnx runs/ppo_lstm/model.zip

# C++: ONNX Runtime no está en apt ni en rosdep; tarball oficial en ~/.local
#   gh release download v1.32.0 -R microsoft/onnxruntime -p onnxruntime-linux-x64-1.32.0.tgz
#   tar xzf onnxruntime-linux-x64-1.32.0.tgz -C ~/.local
#   ln -s ~/.local/onnxruntime-linux-x64-1.32.0 ~/.local/onnxruntime
colcon build --packages-select fuga_agents     # sin ONNX Runtime compila sin policy_agent
ros2 launch fuga_bringup bringup.launch.py agent:=policy_agent
```

Nota de memoria: con 8 GB, no entrenes, compiles y lances Gazebo a la vez. Y
compila con `MAKEFLAGS=-j2 colcon build --parallel-workers 1`: cada `g++` con
rclcpp usa casi 1 GB.

### 2.4 Resultados

Entrenamiento: 3 M pasos (unos 30 min en CPU, ~1800 pasos/s con 16 entornos).
Al final, el 67 % de los episodios de entrenamiento acaban en la salida.

**Laberintos 2D no vistos** (pool `test`, semillas 1–100, de 3×3 a 7×7), con
`python -m fuga_rl.evaluate runs/ppo_lstm/model.zip`:

| Dificultad | Laberintos | Éxito | Tiempo (s) | Recorrido / óptimo | Celdas |
| --- | --- | --- | --- | --- | --- |
| 10 | 16 | 62 % | 28.7 | 1.17 | 30 % |
| 7 | 22 | 41 % | 20.6 | 1.00 | 24 % |
| 5 | 17 | 53 % | 17.4 | 1.29 | 29 % |
| 3 | 24 | 46 % | 19.3 | 1.36 | 27 % |
| 0 | 21 | 57 % | 19.7 | 1.12 | 29 % |
| todas | 100 | **51 %** | 21.1 | 1.19 | 28 % |

Con `--randomized` (ruido, pasillos de otro ancho, deslizamiento) también
sale el **51 %**, aunque tarda más (31,4 s de media). La aleatorización
cumple su función: la política no depende de un mundo perfecto.

Cómo leerlo: cuando sale, lo hace casi por el camino corto (1,2 veces el
óptimo). Cuando no sale, se queda dando vueltas en una zona hasta agotar el
tiempo. Es una política "rápida pero sin método". El seguidor de pared es lo
contrario: lento pero seguro en laberintos perfectos.

**Paridad:** PyTorch frente a ONNX Runtime en Python, error máximo 1,2e-6 en
143 pasos de un episodio real. `test_policy_parity` en C++ repite esos pasos
con el estado oculto encadenado y exige menos de 1e-4: pasa.

**En Gazebo** (prueba de humo, 4×4, dificultad 10): en la semilla 1 sale en
19,0 s, por delante del seguidor de pared (20,9 s). En la semilla 2 se queda
sin tiempo (200 s) y el seguidor de pared sale en 49 s. La política entrenada
en 2D funciona en el simulador 3D sin reentrenar. La comparación completa
está en el benchmark de N8 ([08_benchmark.md](08_benchmark.md)).

### 2.5 Desviaciones respecto al plan

- **ONNX Runtime en CPU, no CUDA.** La máquina tiene CUDA 13 pero no cuDNN, que
  el proveedor CUDA de ONNX Runtime necesita. Para una LSTM de 64 unidades la
  CPU tarda microsegundos; está marcado como `shortcut:` en `policy_model.cpp`.
- **Acciones discretas.** 5 combinaciones de (v, ω) en vez de velocidades
  continuas: es más fácil de aprender y de comprobar en C++ (argmax).

### 2.6 Para aprender rompiéndolo

El bucle de siempre: cambia una cosa, entrena poco (300k pasos, ~3 min) y mira
`success_rate`.

1. **Quita la memoria:** en `train.py` cambia `RecurrentPPO`/`MlpLstmPolicy` por
   `PPO`/`MlpPolicy` (de `stable_baselines3`). ¿Cae el éxito en dificultad 0
   (islas)?
2. **Quita el bonus de celdas** en `env.py`. ¿Aprende igual de rápido?
3. **Quita la aleatorización** (`FugaMazeEnv(mazes, NO_RANDOMIZATION)` en
   `make_env`) y evalúa con `--randomized`. Eso es el *sim-to-sim gap* en
   pequeño.
4. **Cambia `gamma` a 0,9** (mira solo 1 s por delante). ¿Sigue encontrando la
   salida en laberintos grandes?
5. **Rompe el contrato:** cambia `MAX_RANGE` en `env.py` sin tocar el C++,
   exporta y compila. ¿Qué test lo detecta? (pista: ninguno, y por eso hay que
   cambiar los dos lados a la vez).
