#!/usr/bin/env bash
# Krok 0 filmu: jeden kompletny przebieg w kontenerze (symulacja, wyszukiwanie, ewaluacja, zapis).
#   docker cp tools/demo ARM_05:/root/demo
#   docker exec ARM_05 /root/demo/run.sh <katalog wyjsciowy> <ziarno> [opcje search_client]
set -eo pipefail

OUT=$1; SEED=$2; shift 2
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash
source /arm_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle
GROUND_TRUTH=~/.ros/arm05_sim/logs/latest.txt
rm -f "$GROUND_TRUTH" ~/.ros/cube_search/last_run.npz

PIDS=()
start() {  # start <nazwa logu> <polecenie...>; osobna grupa procesow, zeby dalo sie ja zamknac
    local log="$OUT/$1.log"; shift
    setsid "$@" >"$log" 2>&1 &
    PIDS+=($!)
}
stop_all() {
    for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    (sleep 20; for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done) &
    local killer=$!
    for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
    kill "$killer" 2>/dev/null || true
    PIDS=()
}
trap stop_all EXIT

wait_for() {  # wait_for <opis> <limit s> <polecenie sprawdzajace>
    local end=$((SECONDS + $2))
    until eval "$3"; do
        if ((SECONDS > end)); then echo "Brak: $1" >&2; exit 1; fi
        sleep 0.5
    done
    echo "gotowe: $1"
}

start sim ros2 launch cube_search simulation_headless.launch.py aruco_seed:="$SEED"
wait_for 'Nav2 i AMCL' 180 '[ "$(grep -c "Managed nodes are active" "$OUT/sim.log")" -ge 2 ]'
wait_for '5 kostek' 120 '[ "$(grep -c Aruco "$GROUND_TRUTH" 2>/dev/null)" = 5 ]'
cp "$GROUND_TRUTH" "$OUT/ground_truth.txt"

start search ros2 launch cube_search cube_search.launch.py
start evaluation ros2 launch cube_search evaluation.launch.py
start record python3 "$HERE/record_run.py" "$OUT"
RECORDER=$!
wait_for 'serwer akcji' 60 'grep -q "search_cubes gotowy" "$OUT/search.log"'
wait_for 'ewaluacja' 60 'grep -q "Ewaluacja ->" "$OUT/evaluation.log"'
wait_for 'zapis' 60 'grep -q "Zapis przebiegu" "$OUT/record.log"'

PYTHONUNBUFFERED=1 ros2 run cube_search search_client "$@" | tee "$OUT/action.log"
wait "$RECORDER" || true
cp ~/.ros/cube_search/last_run.npz "$OUT/"
stop_all
cp ~/.ros/cube_search/eval/*.csv "$OUT/"
