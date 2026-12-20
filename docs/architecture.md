# How it works in detail

## Data flow

| Node | Reads | Writes |
|---|---|---|
| `aruco_detector` | `/camera/image_raw`, `/camera/camera_info`, `/odom`, TF | `/cube_search/detections`, `/cube_search/debug_image` |
| `cube_search_server` | `/map`, `/cube_search/detections`, `/odom`, TF, Nav2 and explore_lite status | `/search_cubes` (action), `/cube_search/coverage_map`, `/cube_search/cubes`, `/explore/resume`, `/cmd_vel` while scanning |
| `search_client` | `/search_cubes` feedback and result | a results table, compared with the true cube positions |
| `pose_error_logger` | Gazebo poses, `/odom`, TF, detections | `pose_errors.csv`, `detections.csv` |

Exploration and driving come from [explore_lite](https://github.com/robo-friends/m-explore-ros2) and
[Nav2](https://nav2.org). The nodes above are this project's own code, in [`src/cube_search`](../src/cube_search).

## The coverage map

[`coverage.py`](../src/cube_search/cube_search/coverage.py) keeps a grid aligned with `/map`. For every processed camera frame it
casts rays across a 45° cone, 3.5 m long, and marks the cells they cross before hitting a wall.

The grid is published as an occupancy map in which a free cell that has not been seen is *unknown*. explore_lite looks for
borders between free and unknown space, so it drives the robot to the nearest part of the floor the camera has not seen,
without any change to its code.

- The cone is narrower than the camera's real 59° field of view, which leaves a margin at the edges of the image.
- Coverage counts only cells at least 0.3 m from obstacles, in the part of the map the robot can reach.
- The map file's unknown grey area is masked out. `map_server` publishes it as free space, which would add the outside of the
  building to the search.

## A search, step by step

1. The goal resets the coverage map and the cube estimates.
2. The robot turns 360° in place at 0.6 rad/s.
3. explore_lite picks a target on the coverage map and Nav2 drives there. After each target the robot reaches, exploration pauses
   for another full turn, if it has moved at least 1 m since the last one.
4. The search ends when the expected number of cubes is confirmed, coverage reaches the goal (95% by default), no targets are
   left, coverage has not grown for 120 s, or time runs out.

## From pixels to a position on the map

```
T_map_cube = T_map_odom (AMCL) · T_odom_base (/odom) · T_base_camera (URDF) · T_camera_marker (solvePnP) · half a cube inwards
```

- `/odom` is interpolated to the image's timestamp. While the robot turns, a delay of 0.1 s would shift a cube 3 m away by 18 cm.
- The marker's black square is 7.01 cm wide, not the 9 cm of the cube's face. Using 9 cm would overestimate distances by 28%.
- The cube stands on the floor, so the marker's normal is projected onto the horizontal plane. This removes the tilt ambiguity
  of `solvePnP`.

## Combining detections

[`tracker.py`](../src/cube_search/cube_search/tracker.py) keeps the detections of each marker ID and drops those that are not at floor
height or are farther than 4.5 m. The estimate is an average weighted by 1/distance², over the detections within 25 cm of the
median. A cube is confirmed after 3 consistent detections, which filters out single misread markers.

## Interface

[`SearchCubes.action`](../src/cube_search_interfaces/action/SearchCubes.action):

| | Field | Meaning |
|---|---|---|
| Goal | `expected_cubes` | stop after this many confirmed cubes (0 = search until the coverage goal) |
| | `coverage_goal` | share of the floor to see, 0–1 |
| | `timeout` | limit in simulated seconds (0 = none) |
| Feedback | `state`, `coverage`, `found_ids` | progress, about once per second |
| Result | `cubes[]` | ID, position in `map`, number of detections and their spread |
| | `success`, `message`, `coverage`, `elapsed` | how the search ended |

All parameters are in [`params.yaml`](../src/cube_search/config/params.yaml).
