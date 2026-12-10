# Práctica 4 — Interfaz de teleoperación

Teleoperación de un Kinova Gen3 (7 GDL, pinza Robotiq 2F-140) simulado en Gazebo con un
PHANTOM Omni/Touch, con realimentación de fuerza y retardo simulable.

- `src/kinova_teleop/`: paquete de ROS 2. Instalación, uso y decisiones de diseño en su
  [README](src/kinova_teleop/README.md).
- `src/kinova_teleop/config/`: parámetros (`teleop.yaml`) y calibración de los ejes del Omni
  (`omni_axes.yaml`); se cargan al arrancar.
- `docs/`: enunciado de la práctica y [guía de los archivos](docs/guia.md).

Necesita el contenedor `kinova-phantom` de la asignatura, que incluye `gen3_ft_sim` (simulación y
controlador cartesiano) y `sensable_phantom` (driver del Omni). No están en este repositorio.

## Arranque rápido

Desde esta carpeta, en el PC (fuera del contenedor). Cada orden en su propia terminal:

```bash
./teleop.sh robot               # lado del robot (Gazebo); sin ventana: ./teleop.sh robot sin-ventana
./teleop.sh operador            # lado del operador (Omni e interfaz); con RViz: ./teleop.sh operador rviz:=true
./teleop.sh                     # terminal libre en el contenedor, ya preparada
```

El script enciende el contenedor si está apagado, ejecuta `xhost` y prepara cada terminal: carga
ROS y el paquete, fija `ROS_DOMAIN_ID=42` y da permisos al Omni por USB. Dentro, `compilar`
recompila el paquete. Con `./teleop.sh estado` se comprueban el contenedor y la red.

**Dos PCs unidos por cable:** la primera vez, `./teleop.sh red 1` en uno y `./teleop.sh red 2` en el
otro (IPs fijas 192.168.10.1 y .2). Después el script detecta solo la IP del otro PC.
El contenedor debe existir (se crea una vez con `docker compose up -d kinova-phantom`) y tener
montada esta carpeta.
