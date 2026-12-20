# Running it

You need Linux and Docker. A GPU makes the simulated camera much faster: NVIDIA (with the
[container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)) or Intel.
AMD should work through the same Mesa path as Intel, but is untested.

## 1. Image and container

```bash
docker/build.sh           # ROS 2 Jazzy, Gazebo Harmonic, Nav2, TurtleBot3, arm05_sim
docker/run_headless.sh    # starts the container ARM_05 in the background
./deploy.sh --test        # copies the packages, builds them, runs the unit tests
```

`run_headless.sh` works without a display. To watch the search in the Gazebo window on an NVIDIA card, start the container with
`docker/run_nvidia.sh` instead, which replaces an existing `ARM_05` container.

## 2. Search

Open three terminals with `docker exec -it ARM_05 bash` (after `run_nvidia.sh`, also run `export ROS_DOMAIN_ID=67` in each):

```bash
ros2 launch cube_search simulation_headless.launch.py aruco_seed:=16   # simulation, Nav2, AMCL, cubes
ros2 launch cube_search cube_search.launch.py                          # detector, search server, explore_lite
ros2 run cube_search search_client                                     # sends the goal, prints the result
```

With the Gazebo window, replace the first command with `ros2 launch arm05_sim world.launch.py`. Without `aruco_seed` the cubes land
somewhere else every time.

Client options:

| Option | Default | Meaning |
|---|---|---|
| `--expected N` | 5 | stop after N confirmed cubes; 0 searches until the coverage goal |
| `--coverage X` | 0.95 | share of the floor to see |
| `--timeout S` | 1800 | limit in simulated seconds |

In RViz, add `/cube_search/coverage_map` (Map), `/cube_search/cubes` (MarkerArray) and `/cube_search/debug_image` (Image).

## 3. Measure the errors

Start this next to the search, before the client:

```bash
ros2 launch cube_search evaluation.launch.py    # writes ~/.ros/cube_search/eval/*.csv
```

Then draw the charts (needs numpy and matplotlib):

```bash
python3 tools/plot_eval.py results/3_full_coverage errors
python3 tools/plot_cube_error.py results/3_full_coverage cube_error
```

## 4. Make the demo video

[`tools/demo`](../tools/demo) runs a complete search, records it, replays it in Gazebo with a moving camera and adds the overlays.

```bash
docker cp tools/demo ARM_05:/root/demo
docker exec ARM_05 /root/demo/run.sh /root/run 16          # full search, also saves logs and measurements
docker exec ARM_05 bash -c 'source /arm_ws/install/setup.bash && python3 /root/demo/render_replay.py /root/run hero'
docker cp ARM_05:/root/run run
python3 tools/demo/make_video.py run hero --webp hero.webp --mp4 hero.mp4
```

Use `full` instead of `hero` for the longer video. The last step runs on the host and needs ffmpeg, numpy, scipy, opencv, pillow and pyyaml.

What the video shows:

- **Recorded in the run:** the robot's true path and wheel angles, the camera images, lidar points, detections and the coverage they produce.
- **Rendered afterwards:** the moving camera view. It uses the same Gazebo world, with the walls cut down from 2.5 m to 0.45 m to show the inside.
- **Drawn on top:** the lighting of the floor, view cone, path and labels. A label appears when the cube is confirmed, at the position the robot
  reported at the end.
