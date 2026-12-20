#!/usr/bin/env bash
# Kontener ARM_05 dzialajacy w tle, bez okna Gazebo. Symulacje uruchamia sie w nim przez:
#   ros2 launch cube_search simulation_headless.launch.py
# Renderuje na karcie NVIDIA, a gdy jej nie ma (lub przy GPU=mesa) na Intel/AMD przez /dev/dri.
# Siec jest odizolowana od hosta, wiec nie miesza sie z innymi systemami ROS w sieci lokalnej.
set -euo pipefail

IMAGE=${IMAGE:-arm/lab05}
CONTAINER=${CONTAINER:-ARM_05}

if docker container inspect "$CONTAINER" >/dev/null 2>&1; then
    echo "Kontener $CONTAINER juz istnieje: docker start $CONTAINER" >&2
    exit 1
fi

if [ "${GPU:-nvidia}" = nvidia ] && nvidia-smi >/dev/null 2>&1; then
    GPU_ARGS=(--gpus all --env NVIDIA_DRIVER_CAPABILITIES=all)
else
    GPU_ARGS=()
    for node in /dev/dri/card* /dev/dri/renderD*; do
        # Mesa nie obsluzy karty NVIDIA (0x10de), a Gazebo wybiera pierwsza widoczna karte
        vendor=$(cat "/sys/class/drm/$(basename "$node")/device/vendor" 2>/dev/null || true)
        if [ -e "$node" ] && [ "$vendor" != 0x10de ]; then GPU_ARGS+=(--device "$node"); fi
    done
fi

docker run -d --init --name "$CONTAINER" "${GPU_ARGS[@]}" \
    --shm-size 2g \
    --env ROS_DOMAIN_ID=67 \
    --env ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    --env GZ_IP=127.0.0.1 \
    "$IMAGE" sleep infinity
