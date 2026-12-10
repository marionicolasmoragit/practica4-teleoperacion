# Entorno de cada terminal DENTRO del contenedor. Lo carga teleop.sh; no hace falta tocarlo.
# Variables que llegan desde teleop.sh: TELEOP_WS, ROS_DOMAIN_ID y, con dos PCs, ROS_STATIC_PEERS.

# Lo de siempre de la imagen (ROS, driver del Omni, Kinova, gen3_ft_sim)
[ -f ~/.bashrc ] && source ~/.bashrc

cd "$TELEOP_WS" || return
if [ -f install/setup.bash ]; then
    source install/setup.bash
else
    echo "Aviso: el paquete no está compilado. Ejecuta: compilar"
fi

# Omni por USB: dar permisos al puerto si está conectado
[ -e /dev/ttyACM0 ] && chmod 777 /dev/ttyACM0 2>/dev/null

compilar() {
    (cd "$TELEOP_WS" && colcon build --packages-select kinova_teleop --symlink-install) &&
        source "$TELEOP_WS/install/setup.bash"
}

PS1="\[\e[1;32m\](teleop d${ROS_DOMAIN_ID}${ROS_STATIC_PEERS:+ ↔ $ROS_STATIC_PEERS})\[\e[0m\] $PS1"
echo "Teleop listo · ROS_DOMAIN_ID=$ROS_DOMAIN_ID · ${ROS_STATIC_PEERS:+otro PC: }${ROS_STATIC_PEERS:-un solo PC}"
