<div align="center">

# Autonomous cube search with a TurtleBot3

**The robot knows the map, but not where the cubes are. It keeps driving until its camera has seen enough of the floor to find them all.**

[![tests](https://github.com/WojtekCie/autonomous-cube-search/actions/workflows/tests.yml/badge.svg)](https://github.com/WojtekCie/autonomous-cube-search/actions/workflows/tests.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Nav2](https://img.shields.io/badge/Nav2-navigation-2E7D6B)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
[![License: MIT](https://img.shields.io/badge/License-MIT-555)](LICENSE)

<img src="docs/media/hero.webp" width="100%" alt="A TurtleBot3 turns in place, then drives through an apartment. The floor lights up where its camera has looked, and five cubes are labelled as they are found.">

<sub>A recorded simulation run, sped up. The floor lights up where the robot's camera has looked. Green: the camera's current view. Red dots: lidar.<br>
Simulation: <a href="https://github.com/kamilmlodzikowski/arm05_sim">arm05_sim</a> by Kamil Młodzikowski.</sub>

[Full video (MP4, 8 MB)](https://github.com/WojtekCie/autonomous-cube-search/raw/main/docs/media/demo.mp4) · [How it works](docs/architecture.md) · [Results](docs/results.md) · [Run it](docs/running.md)

</div>

Five 9 cm cubes with ArUco markers are placed at random in a simulated 25 × 14 m apartment. The robot has to find them on its own and
report the ID and position of each one.

The cubes are lower than the lidar's scanning plane, so **the lidar never sees them**. The usual way to explore, driving until the lidar map is complete,
would miss them. This project explores until the *camera* has covered the floor.

| Cubes found | Mean position error | Time per search | Floor seen |
|:---:|:---:|:---:|:---:|
| **5 of 5** in each of the 4 recorded runs | **12–18 cm** | **5.6–8.2 min** simulated | **80–95%** |

## How it works

```mermaid
flowchart LR
    cam(["Camera image,<br>robot pose"]) --> det["<b>aruco_detector</b><br>finds markers"]
    det --> srv["<b>cube_search_server</b><br>tracks seen floor<br>and cubes"]
    srv --> exp["<b>explore_lite</b><br>picks unseen floor"]
    exp --> nav["<b>Nav2</b><br>drives there"]
    nav -. new view .-> cam
    nav ~~~ pad1[" "] ~~~ pad2[" "]

    classDef own fill:#1b8070,stroke:#1b8070,color:#ffffff
    class det,srv own
    classDef empty fill:none,stroke:none
    class pad1,pad2 empty
```

<sub>Green: nodes written for this project.</sub>

1. **Track what the camera has seen.** Rays cast through the map mark every patch of floor inside the camera's view, up to 3.5 m away and
   not hidden behind a wall.
2. **Turn that into exploration.** Unseen floor is published as *unknown* space. explore_lite, an off-the-shelf frontier explorer, then
   drives the robot toward it through Nav2, with no changes to its code.
3. **Look around.** The robot makes a full turn at the start and again at targets it reaches.
4. **Locate the cubes.** Each marker's pose comes from `solvePnP` and is moved to the map frame using the robot's pose at the moment the image was taken.
5. **Combine detections.** A cube counts as found after at least 3 consistent detections, which filters out misread markers.

The search runs as a ROS 2 action, `/search_cubes`, with live progress, cancelling and several stop conditions.

## Results

Each run compares the reported cube positions with the true ones from Gazebo.

| Run | Stopped because | Found | Simulated time | Floor seen | Error: mean / max |
|---|---|:---:|:---:|:---:|:---:|
| [1](results/1_five_cubes/action.log) | all 5 cubes found | 5/5 | 335 s | 80.6% | 12.0 / 21.2 cm |
| [2](results/2_stalled/action.log) | stuck at a wall, no progress for 120 s | 5/5 | 388 s | 80.0% | 18.1 / 51.0 cm |
| [3](results/3_full_coverage/action.log) | 95% of the floor seen | 5/5 | 494 s | 95.0% | 12.1 / 23.6 cm |
| [4](results/4_demo/action.log) (in the video) | all 5 cubes found | 5/5 | 420 s | 87.8% | 11.6 / 27.9 cm |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/errors_dark.svg">
  <img src="docs/media/errors_light.svg" width="100%" alt="Left: robot position error over time, with odometry only and with AMCL. Right: cube position error against distance from the camera.">
</picture>

<sub>Run 3, measured against the robot's true pose in Gazebo.</sub>

- **Most of the close-range error comes from localization.** Within 2 m the camera alone is off by 1.6 cm (median), but the reported position by 8.7 cm.
- **AMCL matters.** It cuts the robot's mean position error from 25 cm to 10 cm.
- **Distance hurts.** Beyond 3 m the marker covers few pixels and the distance estimate gets worse.

**Limits.** This was tested only in simulation, in one apartment. The robot can get stuck near walls, as in run 2, and has no recovery beyond what Nav2 offers.
The next steps would be triangulating cubes from several views and driving closer to check each one. [More in the results](docs/results.md).

## Run it

You need Linux and Docker. The simulation runs without a display, on an NVIDIA or Intel GPU. AMD should work too, but is untested.

```bash
git clone https://github.com/WojtekCie/autonomous-cube-search.git
cd autonomous-cube-search

docker/build.sh           # ROS 2 Jazzy, Gazebo, Nav2, TurtleBot3
docker/run_headless.sh    # starts the container
./deploy.sh --test        # builds the packages and runs the unit tests
```

Then, in three terminals opened with `docker exec -it ARM_05 bash`:

```bash
ros2 launch cube_search simulation_headless.launch.py aruco_seed:=16
ros2 launch cube_search cube_search.launch.py
ros2 run cube_search search_client
```

[docs/running.md](docs/running.md) covers the Gazebo window, client options, error measurement and making the video.

## Repository

```
src/cube_search/              ROS 2 nodes, launch files, unit tests
src/cube_search_interfaces/   SearchCubes action and messages
docker/                       image and container scripts
results/                      logs and measurements of the four runs
tools/                        charts and the demo video
docs/                         architecture, results, guide, original lab report (in Polish)
```

## Credits

**Simulation: [Kamil Młodzikowski](https://github.com/kamilmlodzikowski)**, author of
[arm05_sim](https://github.com/kamilmlodzikowski/arm05_sim). This project runs in that simulation: the apartment world, its map,
the ArUco cubes and their random placement, and the launch and Nav2 configuration all come from it. The Docker image downloads it
from the author's repository.

**Course materials.** This project started as an assignment in a university course on autonomous mobile robots.
`docker/Dockerfile` and `docker/run_nvidia.sh` are based on its [LabARM](https://github.com/kamilmlodzikowski/LabARM) materials by
Kamil Młodzikowski and [Michał Nowicki](https://github.com/MichalNowicki/LabARM).

**Open-source packages.** [Nav2](https://nav2.org) plans and drives, [explore_lite](https://github.com/robo-friends/m-explore-ros2)
picks exploration targets, and the robot model is ROBOTIS's [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3_simulations).

**Written for this project:** the cube detector, the camera coverage map, the search server and client, the error measurements and
the video tools. The [MIT license](LICENSE) covers this part only, not the work of the authors above.
