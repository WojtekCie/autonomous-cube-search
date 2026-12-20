# Results

All numbers come from the simulation. The logs and measurements are in [`results/`](../results); times are simulated seconds.

## The four runs

| Run | Goal | Found | Time | Floor seen | Mean error | Largest error |
|---|---|:---:|:---:|:---:|:---:|:---:|
| [1_five_cubes](../results/1_five_cubes) | 5 cubes | 5/5 | 335 s | 80.6% | 12.0 cm | 21.2 cm |
| [2_stalled](../results/2_stalled) | 95% of the floor | 5/5 | 388 s | 80.0% | 18.1 cm | 51.0 cm |
| [3_full_coverage](../results/3_full_coverage) | 95% of the floor | 5/5 | 494 s | 95.0% | 12.1 cm | 23.6 cm |
| [4_demo](../results/4_demo) | 5 cubes | 5/5 | 420 s | 87.8% | 11.6 cm | 27.9 cm |

- Runs 1 and 2 use the same cube layout; runs 3 and 4 each have their own.
- In run 2 the robot got stuck at a wall. The search ended after 120 s without new floor seen, at 80% instead of 95%.
- In run 3 two wrong IDs (5 and 1023) were read. Neither reached the 3 detections needed to count as a cube.
- Run 4 was the first complete run with its layout. An earlier start was cancelled at 12% coverage, before any cube was found, because
  Gazebo was rendering on the CPU. The layout (seed 16) was chosen before any run: of seeds 1–20 it spreads the cubes the most.

## Where the error comes from

`pose_error_logger` compares the robot's position and every detection with the true poses from Gazebo.

| Robot position error | Run 3: mean | Run 3: max | Run 4: mean | Run 4: max |
|---|:---:|:---:|:---:|:---:|
| Odometry only | 24.7 cm | 49.5 cm | 24.6 cm | 64.6 cm |
| Odometry + AMCL | 9.5 cm | 29.9 cm | 8.3 cm | 35.7 cm |

| Median error of a single detection, by distance | Run 3: camera alone | Run 3: as reported | Run 4: camera alone | Run 4: as reported |
|---|:---:|:---:|:---:|:---:|
| under 2 m | 1.6 cm | 8.7 cm | 2.5 cm | 7.1 cm |
| 2–3 m | 5.6 cm | 11.6 cm | 5.5 cm | 15.2 cm |
| 3–4.5 m | 14.5 cm | 30.0 cm | 23.5 cm | 28.5 cm |
| over 4.5 m (ignored by the search) | 25.8 cm | 41.0 cm | 41.7 cm | 52.1 cm |

"Camera alone" recalculates the same detection with the robot's true pose, which removes the localization error.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="media/cube_error_dark.svg">
  <img src="media/cube_error_light.svg" width="80%" alt="Cube position error of single detections in run 3 against the distance from the camera">
</picture>

- Nearly all of the camera's error is along the line of sight. The median sideways error is about 0.5 cm.
- The tables leave out detections off by more than 1 m, which are misread markers: 8 in run 3, 7 in run 4.

## What would improve it

- Triangulate each cube from several views instead of relying on the distance from one image.
- Use a smaller window when refining marker corners, and ignore detections beyond about 3 m.
- Drive closer to each cube to confirm it.
- Detect being stuck and recover from it.

The original lab report, in Polish, has more detail: [raport.pdf](report/raport.pdf).
