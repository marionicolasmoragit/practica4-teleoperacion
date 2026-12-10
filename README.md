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

## Poner en marcha un PC nuevo

Una sola vez por PC. Después basta con el [arranque rápido](#arranque-rápido).

**1. Instalar Docker y Git** (Ubuntu):

```bash
sudo apt install docker.io docker-compose-v2 git
sudo usermod -aG docker $USER      # usar docker sin sudo; cerrar sesión y volver a entrar
```

**2. Cargar la imagen.** Copiar `kinova-phantom.tar` (6 GB, en un USB) y cargarla:

```bash
docker load -i kinova-phantom.tar
docker images                      # debe aparecer kinova-phantom
```

**3. Descargar el repositorio** (es público, no hace falta cuenta):

```bash
mkdir -p ~/Teleoperacion && cd ~/Teleoperacion
git clone https://github.com/marionicolasmoragit/practica4-teleoperacion.git Practica4
```

Para subir cambios desde ese PC sí hace falta iniciar sesión con una cuenta con permiso de escritura
(`gh auth login`).

**4. Crear el contenedor.** Si el PC ya tiene el `docker-compose.yml` de la asignatura, basta con que
`volumes` incluya la carpeta del paso 3. Si no, crear un `docker-compose.yml` en `~/Teleoperacion`:

```yaml
services:
  kinova-phantom:
    image: kinova-phantom
    container_name: kinova-phantom_container
    stdin_open: true
    tty: true
    privileged: true          # acceso al Omni por USB
    network_mode: host        # imprescindible para comunicar dos PCs
    shm_size: '1g'
    environment:
      - DISPLAY=${DISPLAY}
    volumes:
      - /tmp/.X11-unix:/tmp/.X11-unix:rw
      - /run/udev:/run/udev:rw
      - .:/alumno               # la carpeta que contiene Practica4
    # Solo con tarjeta NVIDIA y nvidia-container-toolkit instalado:
    # deploy:
    #   resources:
    #     reservations:
    #       devices: [{driver: nvidia, count: all, capabilities: [gpu]}]
```

```bash
cd ~/Teleoperacion && docker compose up -d kinova-phantom
```

Si sale `The container name ... is already in use`, el contenedor ya existe: no hace falta crearlo.

**5. Compilar:**

```bash
cd ~/Teleoperacion/Practica4
./teleop.sh compilar
```

**6. Solo en el PC con el Omni.** Prepararlo con el lápiz en el tintero:

* USB: no hace falta nada; `teleop.sh` da los permisos.
* Ethernet: red cableada en «solo enlace local» y, la primera vez, emparejar con
  `/teleoperacion/phantom/Touch_Setup` dentro del contenedor.

La calibración de ejes del repositorio (`config/omni_axes.yaml`) sirve para el mismo modelo de Omni.
Si el lápiz mueve el robot en direcciones cambiadas, recalibrar en dos terminales `./teleop.sh`:
`ros2 run sensable_phantom sensable_phantom` y `ros2 run kinova_teleop calibrate_omni`.

**7. Solo con dos PCs.** Unirlos con un cable Ethernet y dar a cada uno su IP:

```bash
./teleop.sh red 1        # en un PC
./teleop.sh red 2        # en el otro
./teleop.sh estado       # debe decir «Otro PC: ... responde»
```

Si el Omni va por Ethernet, ese puerto está ocupado: el cable entre PCs necesita otro puerto
(por ejemplo, un adaptador USB-Ethernet; indicar su interfaz: `./teleop.sh red 1 <interfaz>`).

**8. Probar.** Lanzar `./teleop.sh robot` y `./teleop.sh operador`, cada uno en su terminal (o en su
PC). Funciona si el robot escribe `Tara del sensor … Listo` y la interfaz deja de mostrar
«Sin comunicación». Si parpadea, ver la frecuencia en otra terminal `./teleop.sh` con
`ros2 topic hz /remote/ee_pose` (debe rondar 50): si es baja, ese PC no da abasto y conviene
`./teleop.sh robot sin-ventana`.
