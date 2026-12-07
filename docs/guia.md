# Guía de los archivos del proyecto

Hay **dos lados** (el operador con el Omni y el robot) y **un canal** que los une. Casi todos los
archivos pertenecen a una de esas tres partes.

Para compilar y ejecutar, ver el [README del paquete](../src/kinova_teleop/README.md).

## 1. Las carpetas

| Carpeta | Qué es |
|---|---|
| `docs/` | El enunciado y esta guía |
| `src/kinova_teleop/` | **El código del proyecto.** Es lo único que se edita |
| `build/`, `install/`, `log/` | Las crea `colcon build`. No se editan ni se suben |

Dentro de `src/kinova_teleop/`:

| Carpeta o archivo | Qué es |
|---|---|
| `kinova_teleop/` | El código Python |
| `launch/` | Los «botones de encendido»: arrancan varios programas a la vez |
| `config/` | Los números ajustables, sin tocar código |
| `rviz/` | Qué se ve en RViz |
| `test/` | Comprobaciones automáticas de las cuentas |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | Archivos que pide ROS para instalar el paquete |

`kinova_teleop` sale dos veces porque ROS lo pide así: la carpeta de fuera es el paquete y la de
dentro, el código.

## 2. Los programas que funcionan a la vez

```
   LADO DEL OPERADOR              CANAL               LADO DEL ROBOT

Omni ─► operator_node ─ consigna ─► delay_node ─► robot_node ─► Gazebo
Omni ◄─ operator_node ◄─ fuerza ─── delay_node ◄─ robot_node ◄─ Gazebo
             ▲
             ▼
          gui_node
```

- **`operator_node.py`**: lee el lápiz y los botones, calcula adónde debe ir el robot (la
  **consigna**) y devuelve la fuerza al Omni. Si el Omni está sin calibrar o hay dos drivers
  abiertos, bloquea el movimiento.
- **`delay_node.py`**: es un cartero. Recoge los mensajes y los entrega tarde, o pierde alguno,
  según lo que se le pida.
- **`robot_node.py`**: lleva el robot hacia la consigna, limpia la señal del sensor de fuerza y
  frena si aprieta demasiado. Si deja de recibir consignas durante 0,4 s, para el robot.
- **`gui_node.py`**: la ventana con los datos y los controles. No mueve el robot: pasa los ajustes
  a los otros nodos.

## 3. Los archivos de apoyo

- **`core.py`**: las matemáticas: copiar el movimiento, calcular la fuerza y compensar el retardo.
  Los nodos reciben datos, llaman a `core.py` y envían el resultado. No usa ROS, así que se puede
  probar sin robot ni Omni.
- **`world.py`**: la lista de objetos (mesa, pared, dos cubos y esfera), con tamaño, posición y masa.
- **`common.py`**: conversiones de mensajes, postura inicial del robot y ruta de la calibración.
- **`calibrate_omni.py`** y **`test_force.py`**: herramientas que se lanzan aparte, para calibrar los
  ejes y para probar la fuerza del Omni.

## 4. Cómo arranca

- **`robot.launch.py`**: abre Gazebo, coloca el robot y los objetos, y lanza `robot_node`.
- **`operator.launch.py`**: abre el driver del Omni, `operator_node`, `delay_node`, la interfaz y
  RViz. Lee primero `teleop.yaml` (parámetros) y después `omni_axes.yaml` (calibración), que manda si
  se repite un valor.

Son dos para poder lanzar cada uno en un ordenador.

## 5. Ejemplo: mover el lápiz 2 cm y tocar la mesa

1. `operator_node` ve el botón delantero pulsado y mueve la consigna 5 cm (2 × 2,5 de escala).
2. `delay_node` la entrega, con retardo si se ha puesto.
3. `robot_node` mueve el robot hacia ella hasta que choca con la mesa.
4. El sensor mide, por ejemplo, 20 N. `robot_node` los filtra y los envía de vuelta.
5. `operator_node` los reduce y en la mano se notan unos 1,5 N.

## 6. Dónde cambiar cada cosa

| Qué cambiar | Archivo |
|---|---|
| Escala, fuerza, peso o retardo inicial | `config/teleop.yaml` |
| Objetos de la escena | `world.py` |
| Aspecto de la ventana | `gui_node.py` |
| Velocidad máxima o límite de fuerza del robot | `robot_node.py`, al principio |
| La forma de copiar el movimiento | `core.py`, clase `ClutchMapper` |
| La fuerza que se nota | `core.py`, clase `HapticRenderer` |

Orden recomendado para leer el código: `world.py` (muy corto), `delay_node.py`, `robot_node.py`,
`operator_node.py` y, al final, `core.py`.
