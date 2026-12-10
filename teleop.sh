#!/usr/bin/env bash
# Arranque cómodo de la práctica en cualquier PC. Se ejecuta en el PC, FUERA del contenedor.
#
#   ./teleop.sh                 abre una terminal en el contenedor, ya preparada
#   ./teleop.sh robot [sin-ventana]   lanza el lado del robot (Gazebo)
#   ./teleop.sh operador [args]       lanza el lado del operador (Omni, interfaz, RViz)
#   ./teleop.sh compilar        compila el paquete
#   ./teleop.sh estado          muestra contenedor, red y si se ve el otro PC
#   ./teleop.sh red 1|2 [interfaz]    pone la IP del cable entre dos PCs (una sola vez por PC)
#   ./teleop.sh parar           apaga el contenedor
#
# Ajustes (opcionales) como variables: TELEOP_CONTAINER, ROS_DOMAIN_ID, TELEOP_PEER.
set -euo pipefail

CONTAINER=${TELEOP_CONTAINER:-kinova-phantom_container}
DOMAIN=${ROS_DOMAIN_ID:-42}
NET=192.168.10                 # red del cable directo entre los dos PCs
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)

die() { echo "Error: $*" >&2; exit 1; }

# IP del otro PC: si este tiene 192.168.10.1, el otro es .2, y al revés
peer() {
    if [ -n "${TELEOP_PEER:-}" ]; then echo "$TELEOP_PEER"; return; fi
    local mine
    mine=$(ip -4 -o addr show | awk '{print $4}' | cut -d/ -f1 | grep "^$NET\." | head -1 || true)
    case "$mine" in
        "$NET.1") echo "$NET.2" ;;
        "$NET.2") echo "$NET.1" ;;
    esac
}

# Ruta de esta carpeta vista desde dentro del contenedor (según sus volúmenes)
container_path() {
    local best_src="" best_dst="" src dst
    while IFS='|' read -r src dst; do
        [ -n "$src" ] || continue
        src=$(readlink -f "$src" 2>/dev/null || echo "$src")
        case "$HERE/" in
            "$src"/*) [ ${#src} -gt ${#best_src} ] && best_src=$src && best_dst=$dst ;;
        esac
    done < <(docker inspect -f '{{range .Mounts}}{{.Source}}|{{.Destination}}{{println}}{{end}}' "$CONTAINER")
    [ -n "$best_src" ] || die "el contenedor $CONTAINER no tiene montada la carpeta $HERE.
Revisa 'volumes' en su docker-compose.yml."
    echo "$best_dst${HERE#"$best_src"}"
}

start_container() {
    docker inspect "$CONTAINER" >/dev/null 2>&1 || die "no existe el contenedor $CONTAINER.
Créalo una vez desde la carpeta de su docker-compose.yml:  docker compose up -d kinova-phantom"
    if [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER")" != true ]; then
        echo "Encendiendo $CONTAINER..."
        docker start "$CONTAINER" >/dev/null
    fi
    xhost +local:docker >/dev/null 2>&1 || echo "Aviso: xhost falló; Gazebo/RViz podrían no abrir ventana."
}

# Ejecuta en el contenedor con el entorno preparado. Sin argumentos: terminal interactiva.
run_in() {
    start_container
    local ws p tty=(-i)
    ws=$(container_path)
    p=$(peer)
    [ -t 0 ] && [ -t 1 ] && tty=(-it)
    local env=(-e "DISPLAY=${DISPLAY:-:0}" -e "TELEOP_WS=$ws" -e "ROS_DOMAIN_ID=$DOMAIN")
    [ -n "$p" ] && env+=(-e "ROS_STATIC_PEERS=$p")
    if [ $# -eq 0 ]; then
        exec docker exec "${tty[@]}" "${env[@]}" "$CONTAINER" bash --rcfile "$ws/scripts/entorno.bash" -i
    fi
    exec docker exec "${tty[@]}" "${env[@]}" "$CONTAINER" \
        bash -ic "source '$ws/scripts/entorno.bash' >/dev/null && $(printf '%q ' "$@")"
}

case "${1:-}" in
    "") run_in ;;
    robot)
        shift
        if [ "${1:-}" = sin-ventana ]; then shift; set -- headless:=true "$@"; fi
        run_in ros2 launch kinova_teleop robot.launch.py "$@" ;;
    operador)
        shift
        run_in ros2 launch kinova_teleop operator.launch.py "$@" ;;
    compilar) run_in compilar ;;
    parar) docker stop "$CONTAINER" ;;
    estado)
        echo "Contenedor: $(docker inspect -f '{{.State.Status}}' "$CONTAINER" 2>/dev/null || echo 'no existe')"
        echo "ROS_DOMAIN_ID: $DOMAIN"
        echo "IPs de este PC:"; ip -4 -br addr | grep -v '^lo' | sed 's/^/  /'
        p=$(peer)
        if [ -z "$p" ]; then
            echo "Otro PC: ninguno (modo un solo PC). Para dos PCs: ./teleop.sh red 1|2"
        elif ping -c 2 -W 1 "$p" >/dev/null 2>&1; then
            echo "Otro PC: $p responde ✔"
        else
            echo "Otro PC: $p NO responde ✘ (¿cable, IP del otro PC, encendido?)"
        fi ;;
    red)
        n=${2:-}; [ "$n" = 1 ] || [ "$n" = 2 ] || die "uso: ./teleop.sh red 1|2 [interfaz]   (1 en un PC, 2 en el otro)"
        dev=${3:-$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="ethernet"{print $1; exit}')}
        [ -n "$dev" ] || die "no encuentro ninguna interfaz Ethernet; pásala a mano: ./teleop.sh red $n <interfaz>"
        nmcli con delete ros-link >/dev/null 2>&1 || true
        nmcli con add type ethernet ifname "$dev" con-name ros-link \
            ipv4.method manual ipv4.addresses "$NET.$n/24" ipv6.method ignore >/dev/null
        nmcli con up ros-link >/dev/null || echo "Aviso: no se pudo activar ahora (¿cable conectado?). Se activará al enchufarlo."
        echo "Este PC queda como $NET.$n en $dev. El otro PC: ./teleop.sh red $((3 - n))" ;;
    -h|--help|ayuda) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//' ;;
    *) die "orden desconocida: $1  (./teleop.sh ayuda)" ;;
esac
