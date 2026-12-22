---
venue: ICRA
year: 2026
repo: snakehaihai__PERAL_robot_design
url: https://github.com/snakehaihai/PERAL_robot_design
commit: 85b1ce2
paper: "PERAL: Perception-Aware Motion Control for Passive LiDAR Excitation in Spherical Robots"
languages: C++, Python, C
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/run_demo.sh, docker/evaluate.py, docker/tracking_error.py, docker/map_metrics.py, docker/closed_loop.py, docker/record_lio.py, docker/fetch_data.sh
base_image: ros:humble-perception
gpu_required: "no"
data: "bundled: odometry of the 25 cm robot (figure-8, oval, circle); downloaded: figure-8 bags, odometry and maps of PERAL (16 cm) and the Mecanum robot from the authors' public Google Drive, 578 MB"
demo: "tracking error of the bundled recordings against Figs. 3 and 4; the repo's FAST-LIO on the authors' figure-8 bags; floor coverage of the maps (own metric); both acados MPC controllers in closed loop with an own kinematic simulator"
run_command: "docker build -t osrr/snakehaihai__peral_robot_design:demo . && bash docker/fetch_data.sh <data> && docker run --rm -v <data>:/data:ro osrr/snakehaihai__peral_robot_design:demo"
result: partial
result_detail: "Figs. 3 and 4 (PERAL curves) reproduced from the bundled recordings: mean error fig-8 0.050 m, oval 0.021, circle 0.026 (digitised from the figures: 0.052/0.021/0.026), peaks 0.118/0.092/0.054 m (0.119/0.092/0.054). Table I gives 0.10 m, about twice the mean of the Fig. 3 curve. Floor coverage within 3 m (own metric, authors' maps): PERAL 63%, Mecanum 0%, but the Mecanum LiDAR is about 0.65 m high and PERAL's 0.13 m. FAST-LIO runs on both bags, 0.040-0.046 m and 0.080 m from the recorded odometry. Demo 4 of 6 checks, RESULT: FAIL (platform order in the 2026 runs, FAST-LIO limit of 0.05 m). Map completeness 96% vs 63% not testable: no Leica scan published"
fixes: "Livox-SDK2 built for livox_ros_driver2; acados at the pinned commit without examples; both controllers generate a library of the same name, so LD_LIBRARY_PATH is set per controller; closed-loop plant written because odometry_simulator.py ignores cmd_vel; RViz off; own map recorder"
image_size: 4.3 GB
build_minutes: 10
work_minutes: 75
date: "2026-12-23"
---

## Summary

Partial. The repository is mainly the design of two spherical robots (16 and 25 cm), plus ROS 2
code and recordings. The recordings bundled for the 25 cm robot are the data of the PERAL curves
in Figs. 3 and 4: the errors computed from them match the published curves. The repo's FAST-LIO and
both MPC controllers build and run. Map completeness and the baselines of Table I cannot be
checked: the Leica scan and the baseline runs of Fig. 3 are not published.

## Repository

- `haloball_16cm/haloball`, `haloball_25cm/haloball`: two colcon workspaces (FAST-LIO, Livox
  driver, bringup, one acados MPC controller each).
- `haloball_25cm/csv data collected`: odometry on figure-8, oval, circle (the bag, circle, starts 2025-09-09).
- README link to a public Drive folder, recorded in March 2026: PERAL 16 cm, Mecanum and Go2.
- Two pull requests, both closed or merged, no issues. The second branch (`copilot/design-robot-hardware-bom`)
  belongs to the merged pull request.

What of the paper is in the code:

| Paper | Published? |
| --- | --- |
| Oscillation superimposed on the commands (abstract, contributions) | Not found in either controller, the simulator or the firmware `main.cpp`. The paper's Sec. III has no formula for it either; the excitation is the passive rocking of the shell |
| PID tracking controller at 100 Hz (Sec. III-E) | No. The repo has MPC controllers at 10 Hz |
| Tracking of PERAL, Figs. 3 and 4 | Yes, recordings |
| Tracking of Mecanum and quadruped, Fig. 3 | No (the 2026 runs are others) |
| Map completeness against a Leica scan | No scan, no script |
| Firmware | `main.cpp` only: its headers (`pid_controller.h`, `motor_control.h`, `config.h`, ...) are missing. `.gitignore` contains `lib/`, the PlatformIO folder for them; is that the reason? |

## Steps

1. Read the paper (arXiv 2509.14915v1, the only version; the IEEE version was not read), code and Drive listing.
2. Digitised the error curves of Figs. 3 and 4 from the images in the PDF.
   Their means do not agree with Table I and the text:

   | Fig. 3, figure-8 | mean of the curve | Table I |
   | --- | --- | --- |
   | PERAL | 0.052 m | 0.10 m |
   | Mecanum | 0.10 m | 0.137 m |
   | Quadruped | 0.10 m | 0.172 m |

   The legend hides part of the Mecanum and quadruped curves near the top, so these two are slightly low.
3. Pass criterion, written before the first evaluation. Error = distance to the
   nearest point of the repo's reference curve, no alignment.
   - C1 bundled recordings: mean within 0.015 m and peak within 0.03 m of Figs. 3 and 4.
   - C2 figure-8 mean at most 0.10 m (Table I).
   - C3 2026 figure-8 runs: PERAL has the lowest mean error of the platforms.
   - C4 FAST-LIO on both bags within 0.05 m (mean) of the recorded odometry.
   - C5 (own metric) floor coverage within 3 m: PERAL above Mecanum.
   - C6 (own simulation) both controllers, three curves: mean at most 0.10 m.
4. Image: ROS 2 Humble, Livox-SDK2, acados at the commit of `setup_acados.sh`. Built with `-j2`, run with `--cpus=2`.
   Both controllers generate `libacados_ocp_solver_haloball.so`; in one workspace the wrong one could
   be loaded, so the demo sets the path for each. (Upstream keeps them in two workspaces.)
5. `odometry_simulator.py` publishes a fixed motion and ignores `/cmd_vel`. Wrote `closed_loop.py`: the
   model of the controller itself, with and without 10% gain error and 0.2 s lag.
6. Two corrections of my own evaluation, neither changes the text of the criterion:
   - Floor plane, before the first demo run: the first version counted points and fitted the wall scan lines of the
     Mecanum map (coverage 7%). It now counts occupied cells: sensor 0.65 m high, coverage 0%.
   - C6, after run 1: the code also required 2.5 m of path, which was not in the criterion. The 16 cm
     controller is slow and had covered 2.2-2.5 m of the circle in 45 s, so run 1 printed FAIL although all
     means were below 0.04 m, except the 25 cm oval at 0.07 m. It now runs 130 s and must cover 90% of the curve.
7. Runs 1 and 2 at the normal bag rate, run 3 at half rate (FAST-LIO only), run 4 without bags.

## Result

Bundled recordings against the paper's figures:

| Curve | Mean, whole file | Mean, moving | Paper figure | Peak | Paper figure |
| --- | --- | --- | --- | --- | --- |
| figure-8 (Fig. 3) | 0.0498 m | 0.0532 m | 0.052 m | 0.1175 m | 0.119 m |
| oval (Fig. 4) | 0.0206 m | 0.0342 m | 0.021 m | 0.0924 m | 0.092 m |
| circle (Fig. 4) | 0.0256 m | 0.0266 m | 0.026 m | 0.0540 m | 0.054 m |

The oval curve of Fig. 4 includes about 40% of samples with the robot at rest at the end; the error
while moving is 0.034 m. The curves are smaller than the text says (circle R = 0.5 m, not 1 m; oval
1 x 2 m, not 2 x 4 m), and the mean speeds are 0.17-0.19 m/s, not 0.4-0.6 m/s.

FAST-LIO and maps (figure-8 bags of March 2026):

| | PERAL 16 cm | Mecanum |
| --- | --- | --- |
| Distance to recorded odometry, runs 1 / 2 / 3 | 0.0457 / 0.0397 / 0.0410 m | 0.0798 / 0.0800 / 0.0798 m |
| Error to the repo's figure-8 | 0.209 m | 0.189 m |
| Floor coverage, authors' map | 63.0% | 0.0% |
| Floor coverage, our maps, runs 1 / 2 / 3 | 44 / 49 / 51% | 1.9 / 2.2 / 3.1% |
| Same number of scans at rest -> in motion (median) | 12.7 -> 21.7, 9.8 -> 22.8, 8.9 -> 26.4% | about 1% both |
| Mean / maximum tilt in the recorded odometry | 14.4 / 43 deg | 1.9 / 5.3 deg |

- C3 fails: both robots drove a larger figure-8 (about 3 m long, the repo's is 2 m), so this
  error does not measure tracking. The reference they followed is not published.
- C4 fails for the Mecanum robot: 0.065 m of the difference in x and 0.046 m in y are constant; without
  them 0.018 m remain. Different initialisation? Not confirmed.
- C5: PERAL sees the floor around it and the Mecanum robot does not. This is not only excitation: the
  Mecanum LiDAR is about 0.65 m above the floor, PERAL's 0.13 m. The comparison at rest and in motion
  avoids this and shows about twice the coverage in motion, but the robot also changes place.
  In our blurred Mecanum maps the fitted floor is wrong (0.34-0.39 m), so their 2-3% are not real floor.
- The authors' 2 m runs give the same picture: 35% (PERAL) and 0% (Mecanum).

Closed loop, own simulator (run 2): 16 cm controller 0.001-0.004 m, 25 cm controller 0.018-0.070 m,
11084 solves, 0.39 ms on average, 1.4 ms at most. This shows that the controllers work, not the paper's accuracy.

```
[demo] C1 recordings match Figs. 3 and 4: PASS
[demo] C2 figure-8 mean <= 0.10 m (Table I): PASS
[demo] C3 PERAL below Mecanum in the 2026 runs: FAIL
[demo] C4 FAST-LIO within 0.05 m of the recorded odometry: FAIL
[demo] C5 floor coverage PERAL > Mecanum (own metric): PASS
[demo] C6 closed loop mean <= 0.10 m: PASS
[demo] 4 of 6 checks passed
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/snakehaihai__PERAL_robot_design.git
cd snakehaihai__PERAL_robot_design
docker build -t osrr/snakehaihai__peral_robot_design:demo .
bash docker/fetch_data.sh <data>     # 578 MB, optional
docker run --rm -v <data>:/data:ro osrr/snakehaihai__peral_robot_design:demo
```

About 22 minutes on 2 CPUs. Without the data only C1, C2 and C6 are evaluated (`RESULT: PASS (without the bags: C3-C5 not
evaluated)`). `BAG_RATE=0.5` slows the bags; `DEMO_OUT` keeps the files.

## Limitations / notes

- Not tested: map completeness, the quadruped, slope, human detection, power, cost, weight.
- The figure means were digitised from raster images; the peaks agree within 2 mm.
- `nmpc_acados_node` sometimes aborts when it is stopped (guard condition after shutdown), seen once, after the goal was reached.
- `nmpc_acados` advances the reference one point per 0.1 s cycle but spaces the horizon at 0.2 s, so it plans at
  half the speed at which the reference moves. Intended?

## Reviewer note (2026-12-23)

- Result `partial` confirmed. What the published material allows to check is the tracking of PERAL in Figs. 3 and 4, and it matches. The main claim, map completeness of 96 % against 63 %, and the comparison of tracking with the other two platforms cannot be checked.
- The tracking errors were recomputed from the three bundled CSV files with a separate script (whole file, distance to the curves of `trajectory_publisher.cpp`): mean 0.050, 0.021 and 0.026 m, maximum 0.117, 0.092 and 0.053 m for the figure-8, oval and circle. They agree with the table and with the digitised figures.
- The extent of the recordings confirms the size of the curves: the circle spans 1.1 m (R = 0.5 m) and the oval 2.0 x 1.0 m.
- Table I of the paper gives 0.10 m for PERAL, and the mean of the Fig. 3 curve is 0.05 m. Table I may average other runs or use another definition; the paper does not say.
- The firmware headers are missing in both versions: the `include` folders hold only a README, and no `pid_controller.h`, `motor_control.h`, `encoder.h` or `config.h` is tracked.
- The floor coverage is our own metric and says little about map completeness: the LiDAR heights of the two robots differ by 0.5 m.
