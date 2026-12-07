# kinova_teleop — Práctica 4

El extremo del Kinova Gen3 **replica el movimiento del lápiz del PHANTOM Omni** (posición y
orientación) mientras se mantiene pulsado el botón delantero (`/arm/front`).

Explicación completa desde cero: https://claude.ai/artifact/DxFE5VPnY7ETXz9WNpFKzj

## Arquitectura

```
 PC OPERADOR                                              PC ROBOT
 Omni ─ operator_node ─ /op/target ─┐                ┌─ /teleop/target ─ robot_node ─ /tool_twist_vel
          │    ▲                    ├─ delay_node ───┤                    ▲   │       gen3_ft_sim
 gui_node / RViz └─ /op/ee_force … ─┘  (retardo)     └─ /remote/* ────────┘   └ /wrist_ft, TF ─ Gazebo
```

## Compilar (dentro del contenedor)

```bash
# en el PC, antes: con el Omni conectado (/dev/ttyACM0)
xhost +local:docker
docker compose up -d kinova-phantom
docker exec -it kinova-phantom_container bash

cd /alumno/Phantom/Practica4
colcon build --packages-select kinova_teleop --symlink-install
source install/setup.bash        # en cada terminal nueva
```

## Ejecutar

1. Preparar el Omni y **meter el lápiz en el tintero** (sin calibrar, la teleoperación se bloquea):
   * USB: `chmod 777 /dev/ttyACM0`
   * Ethernet: red en «solo enlace local»; la primera vez, emparejar con
     `/teleoperacion/phantom/Touch_Setup`
2. Calibrar (una vez; se guarda en `Practica4/omni_axes.yaml`, fuera del contenedor):
   tres movimientos (delante, izquierda, arriba) y un giro del lápiz sobre sí mismo.
   ```bash
   ros2 run sensable_phantom sensable_phantom        # terminal A
   ros2 run kinova_teleop calibrate_omni             # terminal B; al acabar, cerrar A
   ```
> **Solo puede haber un driver del Omni.** `operator.launch.py` ya lanza el suyo: cierra antes el de
> la calibración (o usa `driver:=false`). Con dos, la posición salta entre ambos y todo vibra.

3. Robot y 4. operador, cada uno en su terminal. Elegir **una** fila (Gazebo y RViz a la vez es
   demasiado para el PC):

   | | 3. Robot | 4. Operador |
   |---|---|---|
   | Solo RViz (opción 2) | `ros2 launch kinova_teleop robot.launch.py headless:=true` | `ros2 launch kinova_teleop operator.launch.py` |
   | Solo Gazebo (opción 1) | `ros2 launch kinova_teleop robot.launch.py` | `ros2 launch kinova_teleop operator.launch.py rviz:=false` |

5. Esperar al mensaje `Tara del sensor … Listo` y a que la interfaz salga de «Sin comunicación».

**Dos ordenadores (punto extra):** mismo `export ROS_DOMAIN_ID=<n>` en ambos, red del host y misma
red local. El paso 3 se lanza en uno y el 4 en el otro. (No probado con dos máquinas.)

Prueba de la fuerza del Omni (solo con el driver, sin `operator.launch.py`):
`ros2 run kinova_teleop test_force`

## Manejo

| Acción | Cómo |
|---|---|
| Mover el robot | mantener botón delantero (`/arm/front`) y mover el lápiz |
| Recolocar el lápiz sin mover el robot | soltar, recolocar, volver a pulsar |
| Abrir / cerrar pinza | botón trasero (`/arm/back`) o la interfaz |
| Volver a la posición inicial | botón de la interfaz (con el delantero suelto) |
| Escala, fuerza, peso, retardo, jitter, pérdidas, compensación | interfaz |

Para coger un cubo: girar la muñeca hasta que la pinza apunte hacia abajo, bajar sobre él, cerrar.

## Decisiones de diseño (para la memoria)

* **Un único modo posición→posición con embrague.** El Omni tiene un espacio de trabajo mucho menor
  que el robot: se escala (2.5x) y se re-ancla con el botón, como al levantar un ratón. Un solo modo
  mueve y gira a la vez, sin cambiar de modo.
* **Giro relativo al lápiz:** al pulsar se alinea la dirección del lápiz con la de la pinza;
  el giro se copia respecto a esa dirección (barrer con la horquilla = barrer la pinza).
* **Lazo de posición en el lado remoto.** Se envían poses, no velocidades: un mensaje retrasado o
  perdido no acumula deriva. Sin consignas durante 0.4 s el robot se detiene.
* **Control:** `v = Kp·e_p + C·F_ext`, `w = Ko·e_o`. El término de admitancia hace el contacto
  elástico (≈ Kp/C = 1500 N/m; `compliance`, también ajustable en marcha). Entre 28 y 40 N se anula progresivamente el avance contra el contacto.
* **Sensor de fuerza:** se resta el peso de la muñeca y la pinza (tara al arrancar) y se pasa a ejes
  de la base. No se compensan fuerzas de inercia ni se muestran pares (el Omni solo realimenta 3 ejes).
* **Filtro del sensor (lado robot):** mediana de las muestras de cada ciclo y paso bajo de 2º orden
  a 2 Hz. Más bajo = señal más limpia pero más retraso. Se ajusta en marcha:
  `ros2 param set /kinova_robot_node force_cutoff_hz 1.0`
* **Háptica:** zona muerta, filtro, limitador de pendiente y saturación a 2.5 N; fuerza nula con el
  botón suelto o sin datos.
* **Peso del objeto:** con la pinza cerrada, la fuerza hacia abajo va por un canal propio sin zona
  muerta (`weight_gain` = 1, máximo 1.5 N). Solo probado con test unitario.
* **Retardo:** `delay_node` simula retardo, jitter y pérdidas. El controlador compensa midiendo el
  tiempo de ida y vuelta (RTT): baja la ganancia de fuerza, añade amortiguamiento proporcional al
  retardo, aplica un observador de pasividad que retira la fuerza que inyectaría energía y amplía la
  separación permitida entre consigna y robot. La consigna (esfera amarilla) se ve sin retardo y sirve
  de predicción. Es una heurística práctica: no es una demostración formal de estabilidad.

## Pruebas

`python3 -m pytest -q src/kinova_teleop/test`
