#!/usr/bin/env bash
# Buduje obraz z ROS 2 Jazzy, Gazebo, Nav2, TurtleBot3 i arm05_sim.
set -euo pipefail

docker build -t "${IMAGE:-arm/lab05}" "$(dirname "$0")"
