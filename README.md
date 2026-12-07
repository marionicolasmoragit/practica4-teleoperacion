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
