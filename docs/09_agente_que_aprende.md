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
        self.observation_space = spaces.Box(-1.0, 1.0, (42,), np.float32)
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
  vector de reales con límites; aquí son 42 números entre −1 y 1: 36 rayos, el
  seno y el coseno del yaw y 4 marcas de Trémaux (sección 1.11).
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
  actuar se muestrea según esas probabilidades o se coge la más probable
  (`deterministic=True`). Al entrenar siempre se muestrea, para explorar. En el
  robot también muestreamos, porque funciona mucho mejor (sección 1.10).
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
| querer avanzar y no moverse (encajado) | −0,3 | no quedarse empujando un muro (v2, sección 1.9) |
| estar a menos de 0,25 m de un muro | −1 por metro de menos | ir por el centro del pasillo (v2) |
| entrar en una celda nueva | +0,5 | explorar en vez de dar vueltas en el sitio |
| acercarse a la frontera del grafo | +0,5 por metro (y −0,5 al alejarse) | seguir la indicación del grafo (v8, sección 1.13) |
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

### 1.9 Lo que el 2D no ve: encajarse contra un muro (v2)

Al verla en Gazebo, la primera política (v1) se quedaba **encajada contra las
paredes**: en 600 s recorría menos de 3 m. La causa estaba en el entorno 2D:

- en 2D el robot es un círculo que, al chocar, **se desliza** a lo largo del
  muro, y chocar solo costaba −0,05. Rozar paredes le salía casi gratis;
- en Gazebo el cuerpo es una caja de 0,25 × 0,16 m con rozamiento, y una
  esquina engancha.

v2 añade dos términos a la recompensa: −0,3 si quiere avanzar y avanza menos
de la mitad de lo ordenado, y una penalización por acercarse a menos de
0,25 m de un muro. Dos ideas de diseño:

- **Castigar la cercanía, no premiar el centro.** Un premio positivo en cada
  paso por ir centrado podría pagar más que salir: la política se quedaría
  en un pasillo largo cobrando (*reward farming*). Los términos de shaping
  deben ser ≤ 0, o de la forma γΦ(s') − Φ(s) (shaping basado en potencial,
  que no cambia la política óptima).
- **La recompensa puede usar información privilegiada.** La distancia al
  muro se mide con rayos sin ruido: la política no los ve, solo los usa el
  entrenamiento para puntuar.

El resultado enseña algo importante. En 2D, v2 es **peor** que v1 (61 % frente
a 73 % en validación), pero en Gazebo es **mejor** (6 de 10 laberintos frente a
3 de 10): el 2D no puede medir el problema que arregla, porque allí nadie se
encaja. **La métrica del simulador de entrenamiento no basta: hay que medir
donde se despliega.**

### 1.10 Muestrear en vez de coger la acción más probable

Una política estocástica (que muestrea) no es solo una herramienta para
explorar al entrenar. En validación, con los mismos modelos:

| Modelo | Más probable (argmax) | Muestreando |
| --- | --- | --- |
| v1 | 53 % | 73 % |
| v2 | 38 % | 61 % |

Con el argmax, la política se mete en bucles deterministas: misma situación,
misma acción, para siempre. El azar los rompe. Por eso `policy_agent`
muestrea de softmax(logits) (`policy::sample`, con `std::discrete_distribution`);
`stochastic:=false` vuelve al argmax.

### 1.11 Memoria dada en vez de aprendida: marcas de Trémaux (v3)

La LSTM tiene que aprender **qué** recordar en 64 números, y falla en lo
importante: sin posición, dos cruces iguales dan **la misma observación**
(mismos rayos, mismo yaw). Ni una LSTM ni una red con atención pueden saber
«ya estuve aquí» si nada en la entrada distingue «aquí» de «allí».

La idea: en un pasillo no hay nada que decidir; la información está en los
cruces, en por dónde se salió ya. Es el algoritmo de **Trémaux**: marca cada
paso por un lado de una celda y no vuelvas a entrar por un lado con dos marcas.
v3 se lo **da hecho** en la observación:

- La celda sale de la posición respecto al centro de la celda de salida,
  redondeada a celdas de 1 m. En Gazebo es justo lo que da `/odom`, sin mapa,
  porque el robot aparece con yaw 0 (los ejes de odom son los del laberinto).
- Al cruzar de una celda a la vecina, se marca ese lado en las dos celdas.
- La observación lleva 4 números más: las marcas de los lados delante,
  izquierda, detrás y derecha de la celda actual (0, 0,5 o 1 con 2 o más).

Es memoria explícita, como el «mapa egocéntrico» del plan de N9. Está escrita
dos veces, `TremauxMarks` en `env.py` y en `policy_observation.cpp`, y el test
de paridad lo comprueba: el fichero de paridad lleva la pose de cada paso, y el
C++ reconstruye a partir de ella el yaw y las marcas y los compara con la
observación de Python.

Resultado en validación (muestreando): **87 %**, frente al 73 % de v1. Ha sido
la mejora más grande.

Límite conocido: en 2D no hay deriva de odometría. En Gazebo la odometría
deriva, y con celdas de 1 m aguanta errores de hasta 0,5 m. Está marcado como
`shortcut:` en `env.py`.

### 1.12 Cómo saber si está aprendiendo

En RL, la «loss» no sirve: los datos los genera la propia política, así que el
examen cambia cada vez que mejora. En v2 la loss saltaba entre 0,04 y 4,3 sin
relación con el éxito. Lo que se mira:

- **Curvas frente a pasos:** `success_rate` (la tarea), `ep_len_mean` y
  `ep_rew_mean`. Esta última solo es comparable con la misma recompensa: v1
  acabó en +4 y v2 en −7, y eso no dice cuál es mejor.
- **Salud de PPO:** `entropy_loss` (si cae a ~0 muy pronto, colapsa a una
  sola acción, como el «girar en el sitio»), `approx_kl` y `clip_fraction`
  (cuánto cambia la política por actualización) y `explained_variance` (si el
  crítico predice algo; cerca de 1 es bueno).
- **Tres grupos de laberintos:** `train` (1000–1399) para entrenar, `val`
  (2000–2099) para **elegir el checkpoint** y `test` (1–100) para la nota
  final, que se mira una sola vez. Elegir mirando el test sería hacer trampa.
- **Los checkpoints importan:** el éxito oscila. v2 llegó al 83 % a 1,5M y
  bajó al 53 % a 1,8M; en validación, su mejor checkpoint fue el de 2,5M, no
  el último.
- **Varias semillas:** RL es muy ruidoso. Aquí hay una semilla por versión, así
  que las diferencias pequeñas son orientativas.

### 1.13 Dar el plan hecho: un grafo de celdas (v5–v8)

Las marcas de v3 dicen por dónde se ha pasado en la celda **actual**. No dicen
dónde queda algo sin explorar tres cruces más atrás. La pregunta de v5: si un
grafo del laberinto le da esa respuesta ya calculada, ¿sale más veces?

`CellGraph` (en `env.py`) es el explorador de fronteras de N5 reducido a una
rejilla de celdas:

1. **Leer.** Cerca del centro de una celda, mira el rayo hacia cada uno de sus
   cuatro lados. Si pasa 0,3 m del borde, ese lado está abierto.
2. **Buscar.** Una búsqueda en anchura recorre las celdas visitadas por sus
   lados abiertos hasta la primera celda nunca visitada: la frontera.
3. **Decir solo el primer paso.** La observación lleva 4 números más (delante,
   izquierda, detrás, derecha): un 1 en el lado por el que empieza ese camino.
   Cuatro ceros significan «no lo sé»: aún no ha leído esta celda o no queda
   nada por explorar.

Cada versión cambia una pieza:

| Versión | Red | Qué cambia |
| --- | --- | --- |
| v5 | LSTM | v3 + la indicación del grafo en la observación |
| v6 | atención | v4 + la indicación del grafo en la observación |
| v7 | atención | v6 leyendo la celda a 0,35 m de su centro, no a 0,25 m |
| v8 | atención | v7 + recompensa por acercarse a la frontera |

**El radio de lectura (v7).** Desde una puerta, los rayos rozan las esquinas y
la lectura parpadea, así que solo se lee cerca del centro. Si la zona es
demasiado pequeña, el robot cruza la celda sin leerla y se queda sin
indicación.

**La recompensa por potencial (v8).** Es la forma γΦ(s') − Φ(s) de la sección
1.9, con Φ = −0,5 × metros hasta la frontera. Acercarse paga y alejarse cobra
lo mismo, así que dar vueltas no renta. Al llegar a la frontera aparece otra
más lejos, Φ baja de golpe y se devuelve lo cobrado: la suma del episodio
depende casi solo del punto de partida. Por eso no cambia cuál es la mejor
política, solo lo fácil que es encontrarla. Para que se cumpla, γ tiene que ser
el mismo que usa PPO (`GAMMA` en `env.py`).

Si ayuda o no, en la sección 2.4.

---

## Parte 2 · Qué hay en N9

### 2.1 Piezas

| Pieza | Dónde | Qué hace |
| --- | --- | --- |
| Laberintos | `fuga_rl/maze.py` | carga `maze.pgm` + `meta.yaml` de maze2world; `generate_pool()` crea los pools de entrenamiento (semillas 1000…1399), validación (2000…2099) y test (1…100), de 3×3 a 7×7 y dificultad 0…10, y `hard` (3000…3129), de 8×8 a 12×12 con todos los generadores y salas. Para entrenar con ese estilo sin tocar `hard`: `big_train` (4000…4399) y `big_val` (5000…5099), de 3×3 a 12×12. No están en git: salen idénticos de sus semillas |
| Entorno | `fuga_rl/env.py` | `FugaMazeEnv`: 36 rayos (uno cada 10°, hasta 4 m), yaw, marcas de Trémaux, `CellGraph` (sección 1.13), 5 acciones a 10 Hz, choques con deslizamiento por el muro, salida = 0,2 m fuera del borde (como el juez) |
| Entrenamiento | `fuga_rl/train.py` | RecurrentPPO, LSTM de 64, 16 entornos; `--attention`: v4 (sección 2.4) |
| Atención (v4) | `fuga_rl/attention.py` | ventana de 32 observaciones (`FrameStackObservation`) y transformer como `BaseFeaturesExtractor` |
| Evaluación | `fuga_rl/evaluate.py` | un episodio por laberinto, tabla por dificultad; `--stochastic`, `--randomized`; la red sale del `config.json` del run |
| Sonda del grafo | `fuga_rl/graph_probe.py` | ¿usa la red la indicación de `CellGraph`? La falsea, cuenta cuánto la obedece y la compara con un conductor que la sigue siempre (sección 2.4) |
| Conductor en C++ | `fuga_agents/graph_driver.*`, `graph_explorer.*` | el mismo conductor como agente de ROS; `test_graph_driver` repite un episodio grabado en Python |
| Conductor | `fuga_rl/driver.py` | sale de todos los laberintos 2D sin red: `CellGraph`, odometría de ruedas y corrección con los muros (sección 2.4) |
| Export | `fuga_rl/export_onnx.py` | ONNX del actor + fichero de paridad (pose, observación y logits por paso) |
| Tests Python | `tests/test_env.py`, `test_export.py`, `test_attention.py` | rayos, choques, atasco, cercanía, marcas, salida, truncado, yaw, export, ventana |
| Observación C++ | `fuga_agents/policy_observation.*` | `/scan` → los mismos 36 rayos; `TremauxMarks`; `sample()`; gtest |
| Modelo C++ | `fuga_agents/policy_model.*` | ONNX Runtime, guarda `(h, c)` entre pasos |
| Nodo | `fuga_agents/policy_agent.*` | cada 0,1 s (tiempo simulado): scan + odom (yaw, x, y) → marcas → acción muestreada → `/cmd_vel` |
| Paridad | `test/test_policy_parity.cpp` | C++ frente a PyTorch: logits (tolerancia 1e-4), yaw y marcas reconstruidos desde la pose |

La «observación» y la «tabla de acciones» están escritas dos veces, en
`env.py` y en `policy_observation.hpp`. Es un contrato: si cambias una, cambia
la otra. `PolicyModel` comprueba al cargar que el tamaño de la observación y
el número de acciones del `.onnx` coinciden, para que un desajuste falle al
arrancar y no a mitad de carrera.

### 2.2 El modelo ONNX

ONNX es un formato estándar de redes. `export_onnx.py` saca solo el **actor**
y lo exporta como **un paso**:

```text
entradas:  obs (1, 42)   h (1, 1, 64)   c (1, 1, 64)
salidas:   logits (1, 5) h_out (1, 1, 64) c_out (1, 1, 64)
```

`policy_agent` empieza con `h = c = 0` y en cada paso vuelve a meter
`h_out`/`c_out`: el bucle recurrente lo hace el nodo, no el grafo. La acción
se muestrea de softmax(logits), como al entrenar (sección 1.10). Con
`stochastic:=false` es el índice del logit mayor (`deterministic=True`).

**Paridad:** `export_onnx.py` conduce un episodio real con el modelo PyTorch y
guarda hasta 200 pasos en `policy_parity.txt`: la pose, la observación y los
logits de cada uno. Comprueba ONNX Runtime en Python, y el gtest
`test_policy_parity` comprueba ONNX Runtime en C++ arrastrando el estado por
toda la secuencia (error máximo < 1e-4). Además reconstruye desde la pose el
yaw y las marcas de Trémaux y exige que coincidan con los de Python. Lo que
no compara son los rayos: el C++ los saca de un `/scan` de 360 muestras, y eso
lo cubren los gtest de `make_observation`.

### 2.3 Cómo usarlo

```bash
# Entorno Python (una vez)
cd tools/fuga_rl && uv sync

# Laberintos (necesita el workspace compilado y sourced, usa maze2world)
source ../../install/setup.bash
uv run python -m fuga_rl.maze --out mazes

# Tests del entorno
uv run pytest

# Entrenar (~30 min en CPU, checkpoints cada 500k pasos)
# v3, la que exporta export_onnx; las demás versiones, en el docstring de train.py
uv run python -m fuga_rl.train --features marks --rewards stuck wall \
  --steps 3000000 --out runs/ppo_lstm
# Elegir checkpoint en validación (muestreando, como en el robot)...
for m in runs/ppo_lstm/ckpt_*_steps.zip; do
  echo "$m $(uv run python -m fuga_rl.evaluate $m --mazes mazes/val --stochastic | grep todas)"
done
# ...y solo el elegido: nota final en test, y exportar
uv run python -m fuga_rl.evaluate runs/ppo_lstm/ckpt_2500000_steps.zip --stochastic
uv run python -m fuga_rl.export_onnx runs/ppo_lstm/ckpt_2500000_steps.zip

# C++: ONNX Runtime no está en apt ni en rosdep; tarball oficial en ~/.local
#   gh release download v1.32.0 -R microsoft/onnxruntime -p onnxruntime-linux-x64-1.32.0.tgz
#   tar xzf onnxruntime-linux-x64-1.32.0.tgz -C ~/.local
#   ln -s ~/.local/onnxruntime-linux-x64-1.32.0 ~/.local/onnxruntime
colcon build --packages-select fuga_agents     # sin ONNX Runtime compila sin policy_agent
ros2 launch fuga_bringup bringup.launch.py agent:=policy_agent
```

Con GPU (solo merece la pena para v4): PyTorch con CUDA va en su propio
entorno, para no tocar el de CPU que usan la CI y `uv run`:

```bash
UV_PROJECT_ENVIRONMENT=.venv-cuda uv run --group cuda --no-group cpu \
  python -m fuga_rl.train --features marks --rewards stuck wall --attention --out runs/attn
uv run python -m fuga_rl.evaluate runs/attn/model.zip --mazes mazes/val --stochastic
```

Seguimiento con MLflow (opcional): si `MLFLOW_TRACKING_URI` está definida,
`train`, `evaluate` y `export_onnx` registran en ese servidor; si no, nada
cambia. Cada entrenamiento es un run con su configuración como parámetros y las
curvas que imprime SB3 (`rollout/ep_rew_mean`, `rollout/success_rate`,
`train/*`); cada evaluación, un run hijo con las columnas de `results.csv`; y
cada export, una versión nueva de `policy_agent` en el registro de modelos,
enlazada al run que la entrenó. El enlace es `mlflow_run_id` en `config.json`.

```bash
# Todo desde tools/fuga_rl: uv run usa el entorno de la carpeta actual.
# Terminal 1, el servidor (no devuelve el control; datos en mlflow.db y mlartifacts/)
# Sin los procesos para LLM, que aquí no se usan y ocupan unos 2 GB
MLFLOW_SERVER_ENABLE_JOB_EXECUTION=false \
  uv run mlflow server --backend-store-uri sqlite:///mlflow.db --port 5000 --workers 1
# Terminal 2, donde se entrena o evalúa (export solo vale en esta terminal)
export MLFLOW_TRACKING_URI=http://localhost:5000   # web en http://localhost:5000
# Una vez: los runs de antes de MLflow (curvas de su train.log) y results.csv
uv run python -m fuga_rl.import_history
```

Nota de memoria: con 8 GB, no entrenes, compiles y lances Gazebo a la vez. Y
compila con `MAKEFLAGS=-j2 colcon build --parallel-workers 1`: cada `g++` con
rclcpp usa casi 1 GB.

### 2.4 Resultados

Cada versión cambia una sola cosa respecto a otra anterior, se entrena 3 M pasos
(unos 30 min en CPU, ~1800 pasos/s con 16 entornos) y se elige su checkpoint en
validación.

| Versión | Cambio | Validación, argmax | Validación, muestreando | Test, muestreando | Gazebo 5×5 (10 laberintos) |
| --- | --- | --- | --- | --- | --- |
| v1 | LSTM, recompensa original | 53 % | 73 % | — (51 % con argmax) | 3 salen (encajado contra muros) |
| v2 | + castigo por atasco y por cercanía | 38 % | 61 % | — | 6 salen (1 `no_start`) |
| v3 | + marcas de Trémaux en la observación | — | 87 % (2,5M) | **83 %** | sin medir |
| v4 | la LSTM de v3 cambiada por atención | — | 90 % (3M) | **89 %** | sin desplegar |
| v5 | v3 + grafo de celdas | — | 75 % (1M) | — | sin desplegar |
| v6 | v4 + grafo de celdas | — | 76 % (1,5M) | — | sin desplegar |
| v7 | v6 leyendo la celda a 0,35 m del centro | — | 90 % (2,5M) | — | sin desplegar |
| v8 | v7 + recompensa hacia la frontera | — | 88 % (2,5M) | — | sin desplegar |

Checkpoints de v3 en validación (muestreando): 1M 85 %, 1,5M 68 %, 2M 70 %,
**2,5M 87 %**, 3M 84 %. El modelo en `src/fuga_agents/models/` es v3 a 2,5M.

Checkpoints de v4 en validación (muestreando): 1M 60 %, 1,5M 85 %, 2M 76 %,
2,5M 84 %, **3M 90 %**.

**v3 frente a v4.** En validación empatan (90 % frente a 87 %: 3 laberintos de
100, dentro del ruido). Se decidió **desplegar v3** antes de mirar el test,
por coste: ya funciona en C++ con su paridad, y v4 necesitaría otro ONNX con
la ventana de 32 observaciones como entrada. El test se miró después, una
vez por modelo y solo como nota: v4 89 %, v3 83 %. Las dos diferencias
apuntan a v4, así que probablemente es algo mejor, pero con una sola semilla
por versión no es concluyente. Por dificultad se reparten: v4 falla más en
los laberintos perfectos (dificultad 10: 69 % frente a 75 %) y v3 en los
intermedios (7 y 5: 73–76 % frente a 94–95 %).

**v4, atención en vez de LSTM.** Misma observación, recompensa y ajustes de
PPO que v3: solo cambia la red. Mira las últimas 32 observaciones (3,2 s) con 2
capas de transformer, sin estado oculto; la memoria larga la dan las marcas.
La entrena `train.py --attention` con el `PPO` de SB3 (sb3-contrib no trae
atención), así que las dos usan el mismo código de entrenamiento. Resultado:
empata con v3 en validación (tabla de arriba).

Dos lecciones por el camino:

- **Los valores por defecto también son parte del experimento.** El primer v4
  iba al 6 % a 1M pasos, con el crítico sin aprender (`explained_variance`
  ≈ 0). La causa: RecurrentPPO usa una LSTM para el actor y otra para el
  crítico (`shared_lstm=False`), pero el PPO de SB3 **comparte** el extractor
  (`share_features_extractor=True`). Con un transformer compartido, el
  gradiente del crítico (errores al cuadrado sobre retornos de ±50) domina
  sobre el del actor, y el recorte del gradiente total (`max_grad_norm=0.5`)
  deja casi a cero la parte del actor. Resultado: el actor no mejora, los
  retornos no dicen nada y el crítico no tiene qué aprender. Con
  `share_features_extractor=False`: 28 % a 258k pasos. SB3 comparte por
  defecto porque su extractor normal (`FlattenExtractor`) no tiene pesos;
  con uno que aprende, ese valor deja de ser inocente.
- **CPU o GPU depende de la red.** Velocidad de entrenamiento de v4:

  | Dónde | Pasos/s |
  | --- | --- |
  | CPU, 2 hilos (lo que usan v1–v3) | 263 |
  | CPU, 8 hilos (`--threads 8`) | 369 |
  | GPU RTX 3060 Ti (`.venv-cuda`, sección 2.3) | ~1000 |

  Para la LSTM pequeña de v1–v3, la GPU no ayuda: cada paso decide con un
  lote de solo 16 y pesa más lanzar el cálculo que hacerlo. Con dos
  transformers sobre 32 pasos, la actualización sí es trabajo de GPU.

#### v5–v8: el grafo no ayuda

Checkpoints en validación (muestreando):

| Versión | 1M | 1,5M | 2M | 2,5M | 3M |
| --- | --- | --- | --- | --- | --- |
| v5 | **75 %** | 71 % | 56 % | 74 % | 69 % |
| v6 | 6 % | **76 %** | 70 % | 72 % | 62 % |
| v7 | 32 % | 72 % | 81 % | **90 %** | 89 % |
| v8 | 32 % | 58 % | 79 % | **88 %** | 83 % |

En validación, v5 y v6 quedan por debajo de v3 y v4; v7 y v8 solo los
igualan. Como ahí ya casi todo sale, se comparan también en `hard`: 124
laberintos de 8×8 a 12×12, más grandes que los de entrenamiento. Cada modelo
se evalúa dos veces, con distinta semilla al muestrear las acciones:

| Conductor | `hard`, 1.ª vez | `hard`, 2.ª vez |
| --- | --- | --- |
| v3 (LSTM + marcas) | 52 % | 51 % |
| v4 (atención + marcas) | 53 % | 55 % |
| v7 (atención + marcas + grafo) | 41 % | 43 % |
| v8 (v7 + recompensa hacia la frontera) | 42 % | 40 % |
| obedecer siempre al grafo, sin red | **100 %** | — |

La última fila es un conductor escrito a mano: gira hacia el lado que dice el
grafo y avanza hasta el centro de la celda siguiente. También saca el 100 % en
validación. Juega con ventaja (posición exacta, sin ruido ni deriva), pero
demuestra que **la indicación es buena**. El problema es lo que la red hace con
ella.

**¿La usa la red?** Con el modelo ya entrenado, se falsea la indicación y se
mira si cambia el éxito:

| Modelo y laberintos | Indicación real | A cero | Al revés |
| --- | --- | --- | --- |
| v6, validación | 72 % | 70 % | 60 % |
| v7, validación | 88 % | 86 % | 78 % |
| v8, validación | 90 % | 85 % | 73 % |
| v7, `hard` | 43 % | 46 % | 36 % |
| v8, `hard` | 40 % | 40 % | 23 % |

- **Al revés, empeora** (v8 es el que más cae): la red sí la mira.
- **A cero, casi no cambia:** tenerla no hace que salga más veces que con los
  rayos y las marcas.

¿Y la obedece? Cuando la indicación manda volver sobre celdas ya
visitadas, que es justo lo que los rayos no enseñan, en `hard` la siguen v7 el
54 % de las veces y v8 el 55 %. v3 y v4, que **no la reciben**, van por ese
mismo lado el 52 % y el 50 %. Al ponérsela a cero, v7 pasa del 55 % al 52 % en
`hard`. En validación sí se nota (del 80 % al 63 %): en laberintos pequeños le
hace algo de caso, pero ahí no la necesita para salir.

**El radio de lectura sí era un problema**, aunque arreglarlo no basta. En
validación, el 36 % de las veces v6 salía de una celda sin indicación; v7, el
5 %. Pero v7 sin indicación sigue en el 86 %, así que su mejora sobre v6 no
viene de usarla al conducir. Con una semilla por versión, parte puede ser azar
del entrenamiento.

**Por qué no aprende a obedecer.** Esto son hipótesis, sin comprobar:

- En los laberintos de entrenamiento (hasta 7×7), rayos y marcas ya bastan
  para salir cerca del 90 % de las veces. Queda poca recompensa por ganar
  obedeciendo, y PPO aprende de esa diferencia.
- Tres de cada cuatro veces (en validación) la indicación señala una celda
  nueva contigua, algo que los rayos ya enseñan. Solo añade información al
  volver atrás: una de cada cinco veces ahí, una de cada tres en `hard`.

**Conclusión: se queda v3 y el grafo no se porta a C++.** La condición era ganar
a v3, y no lo hace. Las lecciones:

- **Dar una entrada útil no es enseñar a usarla.** Antes de culpar a la
  entrada, mide qué saca un conductor que la sigue al pie de la letra.
- **Falsear una entrada** en un modelo entrenado dice en minutos si la usa, sin
  reentrenar.
- **Si la respuesta se puede calcular, quizá no haga falta aprenderla.** Una
  búsqueda en anchura con un control sencillo gana en validación a las ocho
  políticas. Es el reparto de N5: el explorador decide adónde ir y otro se ocupa de llegar.

Límites: una sola semilla de entrenamiento por versión, y todo en 2D. El
entrenamiento de v5 se cortó y se reanudó desde el checkpoint de 500k. El pool
`test` no se ha mirado con v5–v8, porque ninguna era candidata a desplegarse.

Para repetir estas medidas (desde `tools/fuga_rl`; `--mazes mazes/hard` para
`hard`, `--seed 11` para la segunda vez y la indicación falseada):

```bash
uv run python -m fuga_rl.graph_probe --driver     # obedecer siempre, sin red
uv run python -m fuga_rl.graph_probe runs/attn_graph_r035_v7/ckpt_2500000_steps.zip \
  --hint reverse --seed 11                        # o zero, o real
# v3 y v4 no tienen grafo: se miden con el radio de v7
uv run python -m fuga_rl.graph_probe runs/attn/ckpt_3000000_steps.zip --read-radius 0.35
```

#### v9–v11: entrenar con laberintos grandes empeora

La idea: si las redes fallan en `hard`, que entrenen con laberintos así. El pool
`big_train` mezcla de 3×3 a 12×12, con todos los generadores y salas; el
checkpoint se elige en `big_val`.

| Versión | Receta | Pasos |
| --- | --- | --- |
| v9 | v4 en `big_train`, desde cero | 3M |
| v10 | v7 (con grafo) en `big_train`, desde cero | 3M |
| v11 | seguir desde v4, ya entrenada con pequeños, en `big_train` | 3M + 3M |

Éxito de cada checkpoint en `big_val` (pasos en `big_train`):

| Versión | 0,5M | 1M | 1,5M | 2M | 2,5M | 3M |
| --- | --- | --- | --- | --- | --- | --- |
| v9 | 7 % | 20 % | 28 % | 43 % | 51 % | **56 %** |
| v10 | 28 % | 20 % | 33 % | **42 %** | 39 % | 40 % |
| v11 | **66 %** | 46 % | 53 % | 39 % | 58 % | 31 % |

El mejor de cada una, frente a v3 y v4:

| Versión | `val` | `big_val` | `hard` (dos semillas) |
| --- | --- | --- | --- |
| v3 | 87 % | 74 % | 52 / 51 % |
| v4 | **90 %** | **74 %** | **53 / 55 %** |
| v9 | 72 % | 56 % | 36 / 35 % |
| v10 | 56 % | 42 % | 14 / 16 % |
| v11 | 76 % | 66 % | 35 / 38 % |

- **No es solo que al principio no encuentre la salida.** Era la explicación
  fácil para v9, pero v11 ya sabía encontrarla y también empeoró.
- **El grafo sigue sin ayudar:** con la indicación a cero, v10 saca el mismo 16 %.
- **Hipótesis, sin comprobar:** el entrenamiento se llena de robots perdidos. Un
  episodio fallido dura de media unos 3500 pasos en `big_train`, frente a 1700 en
  `train`: unos dos tercios de los pasos de v11 salen de episodios fallidos.

Límites: un entrenamiento por versión, y `big_train` cambia a la vez el tamaño,
los generadores y las salas, así que no se sabe cuál de los tres pesa más.

#### Un conductor que sale siempre

Objetivo: escapar de **todos** los laberintos, no del 50 %. Dar más tiempo a
las redes no basta: con el límite de pasos multiplicado por 5, en `hard` v3 pasa
del 49 % al 57 % y v4 del 50 % al 60 %. Se quedan dando vueltas.

El grafo sí da esa garantía: si cada tramo lleva a una celda nueva y hay un
número finito de celdas, al final aparece la salida. El conductor de la tabla de
arriba conocía su posición exacta, así que `fuga_rl/driver.py` usa solo lo que
hay en Gazebo: los rayos y una odometría de ruedas, que deriva y **sigue sumando
aunque el robot empuje un muro**. Al quitarle la ventaja salieron tres fallos:

| Fallo | Qué pasaba | Arreglo |
| --- | --- | --- |
| Hueco falso | un rayo perdido dibuja una abertura y el robot empuja el muro para siempre | volver a leer el lado mientras va hacia él |
| Indecisión | entre dos celdas, 1 cm de corrección cambia la celda y el destino: gira a un lado y a otro sin avanzar | decidir solo en el centro de la celda y mantener el destino |
| Deriva | el grafo apunta las paredes en la celda equivocada | ajustar la posición en cada paso: los muros están en una rejilla de 1 m (mínimos cuadrados sobre x, y, yaw y grosor del muro) |

Resultado con el límite de tiempo multiplicado por 5, en los seis pools (1202
laberintos):

| Condición | Salen |
| --- | --- |
| Sin ruido | **1202 de 1202** |
| Con el ruido de entrenamiento | **1202 de 1202** |
| Con ruido y hasta un 5 % de error en las ruedas | **1202 de 1202** |

En `hard`, con ruido y ese 5 %, quitar la corrección con los muros lo deja en 64
de 124. Con ella aguanta incluso un 20 % de error (124 de 124).

El precio es el tiempo: 313 s de media en `hard` y 7,3 veces el camino óptimo,
porque siempre va a la frontera más cercana. Con el límite normal salen 119 de
124. Ahí es donde una red podría ayudar: eligiendo **a qué** frontera ir, no cómo
moverse.

**En Gazebo**, portado a C++ (`graph_explorer`): 13 laberintos de `hard`, uno por
generador, sin SLAM, sin Nav2 y sin detector de tags. **Salen los 13**:

| Laberinto | Gazebo | El mismo en 2D | Deriva máxima de `/odom` |
| --- | --- | --- | --- |
| `aldous_broder` 9×12 | 584 s | 569 s | 11,6 m y 74° |
| `binary_tree` 9×12, salas | 210 s | 204 s | 0,9 m y 14° |
| `cellular_automaton` 9×9, salas | 49 s | 49 s | 0,3 m y 5° |
| `dfs` 12×12 | 264 s | 257 s | 1,4 m y 11° |
| `ellers` 10×10 | 579 s | 564 s | 3,0 m y 36° |
| `growing_tree` 11×11, salas | 489 s | 479 s | 2,9 m y 34° |
| `houston` 12×9 | 643 s | 628 s | 2,4 m y 38° |
| `hunt_and_kill` 12×9 | 503 s | 492 s | 2,1 m y 22° |
| `kruskal` 9×11, salas | 232 s | 226 s | 2,2 m y 32° |
| `prim` 12×12, salas | 797 s | 778 s | 3,1 m y 20° |
| `recursive_division` 11×8 | 164 s | 161 s | 2,5 m y 30° |
| `sidewinder` 10×9 | 32 s | 33 s | 0,3 m y 8° |
| `wilson` 9×11, salas | 479 s | 467 s | 3,5 m y 19° |

- **El 2D predice Gazebo** con un error de alrededor del 3 % en el tiempo.
- **La odometría sola no valdría:** con más de media celda de deriva, el robot
  apunta las paredes en la celda de al lado. Con los muros no se perdió nunca.
- `wilson` hubo que lanzarlo dos veces: la primera, la carrera no llegó a empezar
  por un fallo de `race.launch.py`, ya corregido (`knowledge.md`, sección 12).

Límites: supone muros en una rejilla de celdas de 1 m y que el robot empieza
centrado y con yaw conocido. Es una carrera por laberinto.

```bash
uv run python -m fuga_rl.driver --mazes mazes/hard --limit 5 --randomized --odom-error 0.05
# --no-snap: sin la corrección con los muros
```

#### v1 en detalle

Al final del entrenamiento, el 67 % de los episodios acaban en la salida.

**Laberintos 2D no vistos** (pool `test`, semillas 1–100, de 3×3 a 7×7), con
`python -m fuga_rl.evaluate runs/ppo_lstm/model.zip`, con argmax:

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
  continuas: es más fácil de aprender y de comprobar en C++.
- **Memoria en parte dada, no aprendida.** v3 recibe las marcas de Trémaux
  hechas (sección 1.11). El plan lo permitía («GRU/LSTM o mapa
  egocéntrico»), y es la mejora más grande.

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
4. **Quita las marcas:** en `TremauxMarks.features` devuelve `[0, 0, 0, 0]`.
   Reentrena y evalúa en validación: ¿cuánto del 87 % se debe a ellas?
5. **En Gazebo, sin azar:** `ros2 run fuga_agents fuga_agents policy_agent
   --ros-args -p use_sim_time:=true -p stochastic:=false`, con el resto
   lanzado aparte por `bringup` con `agent:=none`. ¿Se queda en bucles?
6. **Cambia `gamma` a 0,9** (mira solo 1 s por delante). ¿Sigue encontrando la
   salida en laberintos grandes?
7. **Rompe el contrato:** cambia `MAX_RANGE` en `env.py` sin tocar el C++,
   exporta y compila. ¿Qué test lo detecta? (pista: ninguno, y por eso hay que
   cambiar los dos lados a la vez).
8. **Haz que obedecer al grafo importe:** entrena v7 en laberintos de 8×8 a
   12×12 (con semillas que no sean las de `hard`) y repite la prueba de poner la
   indicación a cero. ¿Ahora sí la echa de menos?
