---
venue: ICRA
year: 2023
repo: jianzhuozhuTHU__MPC-D-CBF
url: https://github.com/jianzhuozhuTHU/MPC-D-CBF
commit: 1b355cc
paper: Dynamic Control Barrier Function-based Model Predictive Control to Safety-Critical Obstacle-Avoidance of Mobile Robot
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/patches/km_nan_guard.sh, docker/osrr_demo/ (package.xml, CMakeLists.txt, launch/demo.launch, scripts/monitor.py)
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (Gazebo world with 8 cylinders)
demo: "Headless Gazebo: Jackal with HDL-32E drives (-10,0)->(9,0) among 8 cylinders (4 moving) using the paper's lidar/ellipse/KF pipeline and MPC-D-CBF planner; monitor checks goal reach and clearance"
run_command: docker build --progress=plain -t osrr/jianzhuozhuthu__mpc-d-cbf:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=92 osrr/jianzhuozhuthu__mpc-d-cbf:demo
result: success
result_detail: final image 6/6 runs PASS; goal (9,0) reached in 21.1-23.1 s sim time, 0 collisions, closest robot-cylinder center distance 0.83-1.10 m (cyl r=0.25 m), up to 6 obstacles tracked at ~10 Hz, 11-24 infeasible MPC solves per run (fallback)
fixes: build-time NaN guard in KM.hpp distance matrix (Hungarian step5 infinite loop froze local_map_pub in ~1/3 of runs, once leaving the robot stuck); added missing apt deps (velodyne, hector plugins, grid_map, rviz_visual_tools, CGAL, Jackal accessory description packages); pip casadi; chmod +x env_run (not executable in git); headless launch without rviz; demo monitor package
image_size: 4.9 GB
build_minutes: 5
work_minutes: 110
date: "2026-12-11"
---

## Summary

MPC-D-CBF is a ROS 1 (Noetic) + Gazebo simulation of a Clearpath Jackal avoiding static and moving
cylinders with an MPC (CasADi/IPOPT) that uses discrete-time dynamic CBF constraints on Kalman-predicted
obstacle ellipses obtained from a simulated 3D lidar. The repo had no Docker files and no run
instructions (README only links to the paper/videos). A Noetic desktop-full image was built, the full
pipeline (Gazebo, lidar, local map + DBSCAN + ellipse fitting, KF prediction, MPC-D-CBF planner, controller)
was run headless, and a monitor node verified the robot reaches the goal without touching any cylinder.
Before the fix described below, about 1 run in 3 froze the obstacle tracker, and in one of those runs the
robot stalled at x=-1.5. That was traced (gdb) to an infinite loop in the vendored Hungarian solver, and a
build-time NaN guard fixed it. With the fixed image, 6 of 6 consecutive runs passed with healthy tracking.
CPU only.

## Repository

- Packages: `scene` (world, launch, cylinder mover, ground-truth TF), vendored modified `jackal`
  (HDL-32E lidar on `/velodyne_points`), `local_map` (lidar -> grid_map -> DBSCAN -> ellipses, C++/PCL/CGAL),
  `obs_param` (Kalman tracking/prediction), `global_path_publisher`, `local_planner` (Python:
  `local_planner.py` = the MPC-D-CBF, `controller.py`).
- Upstream workflow (inferred): `roslaunch scene dynamic.launch` then `roslaunch local_planner local_planner.launch`.
- No tests, no Docker files.

## Steps

1. Read launch files and sources; identified deps from CMakeLists/package.xml and URDF includes.
2. Wrote `Dockerfile` on `osrf/ros:noetic-desktop-full` (Gazebo 11 included), refreshing the ROS apt key,
   installing velodyne description/gazebo plugins, hector gazebo plugins, gazebo_ros_control, diff_drive/joint_state
   controllers, twist_mux, interactive_marker_twist_server, grid_map, rviz_visual_tools, pcl_ros, CGAL; `pip install casadi==3.6.3`.
   `catkin_make` built all packages on the first try (~20 s).
3. Added `docker/osrr_demo` catkin package: `demo.launch` = `dynamic.launch` minus rviz and teleop, plus the
   planner and controller and a `monitor.py` node (required=true) that watches `/gazebo/model_states`,
   `/local_plan`, `/obs_predict_pub`, prints per-cylinder minimum distance and `[demo] RESULT`.
4. Run 1: `PermissionError: [Errno 13] Permission denied: .../jackal_description/scripts/env_run` - the file is
   not executable in git; fixed by `chmod +x` in the Dockerfile.
5. Run 2: `error: resource not found: sick_tim` while processing `accessories.urdf.xacro`; added
   `ros-noetic-sick-tim lms1xx pointgrey-camera-description flir-camera-description cpr-onav-description`.
6. Run 3: PASS. Added obstacle-tracking statistics to the monitor (PASS also requires at least one tracked
   obstacle, so a broken perception chain cannot pass trivially) and repeated the run 3 more times.
   A `ROSInterruptException` traceback from `controller.py` at shutdown is benign.
7. Repeated runs showed an intermittent problem. In some runs only ~35-110 `/obs_predict_pub` messages
   arrived in 20 s instead of ~225, and in one run the robot stopped at (-1.50,-0.02) between cylinder 7 and
   cylinder 4 (which had also stopped). That run had 1613 infeasible solves and hit the 150 s timeout, giving
   `RESULT: FAIL`. `rostopic` showed that `/local_map_pub/for_obs_track` had stopped and `local_map_pub` was
   busy (state R, and it needed SIGTERM at shutdown). `gdb` on a frozen run showed the main thread stuck in
   `HungarianAlgorithm::step5 <- assignmentoptimal <- Solve <- KMAlgorithm::tracking <- main`.
   It never finishes, which is the known behaviour of this Hungarian code when it gets a non-finite cost
   (a degenerate cluster gives a NaN ellipse centre).
8. Fix: `docker/patches/km_nan_guard.sh` runs at image build on the in-image copy (the upstream file is unchanged).
   It replaces non-finite entries of the KM distance matrix with 1e6. After rebuilding, 6 of 6 runs passed,
   each with 223-246 obstacle-prediction messages (healthy tracking, ~10 Hz).

## Result

Final image, run 2 of 6:

```
[demo] t=5.0s robot=(-5.99, -0.37) plans=78 min_center_dist=1.214
[demo] t=10.0s robot=(-1.57, -0.21) plans=152 min_center_dist=1.066
[demo] t=15.0s robot=(2.74, 0.08) plans=234 min_center_dist=1.066
[demo] t=20.0s robot=(7.63, 0.00) plans=334 min_center_dist=1.066
[demo] ---- summary ----
[demo] final robot position: (8.703, 0.001), goal (9.0, 0.0)
[demo] MPC plans published: 376, path length 19.27 m
[demo] goal reached after 21.6 s of sim time (from first plan)
[demo] obstacle predictions received: 230 msgs, max tracked obstacles 6, histogram {0: 1, 2: 44, 3: 27, 4: 99, 5: 58, 6: 1}
[demo] cylinder_4: min center dist 1.214 m (clearance to side 0.749 m) robot@(0.20,0.33) cyl@(0.66,-0.80) ok
[demo] cylinder_5: min center dist 1.156 m (clearance to side 0.691 m) robot@(-5.66,-0.32) cyl@(-5.00,0.63) ok
[demo] cylinder_7: min center dist 1.066 m (clearance to side 0.601 m) robot@(-1.62,-0.18) cyl@(-1.20,0.80) ok
[demo] goal_reached=True collisions=0
[demo] RESULT: PASS
[demo] infeasible MPC solves logged: 14
```

Six runs with the final (patched) image:

| run | goal time (sim s) | closest cylinder center dist | obstacle-prediction msgs | infeasible solves | result |
|---|---|---|---|---|---|
| 1 | 23.1 | 0.833 m | 246 | 24 | PASS |
| 2 | 21.6 | 1.066 m | 230 | 14 | PASS |
| 3 | 21.5 | 1.053 m | 227 | 11 | PASS |
| 4 | 21.5 | 1.098 m | 227 | 11 | PASS |
| 5 | 21.1 | 1.060 m | 223 | 14 | PASS |
| 6 | 21.4 | 0.994 m | 227 | 15 | PASS |

Before the patch, 10 of 11 runs passed. In 4 of those 11 the tracker froze early (34-110 messages), and in one
the robot got stuck and the run failed.
The robot leaves the straight path (|y| up to ~0.4 m) to pass the moving cylinder 5, which crosses the path
at 0.9 m/s, and the static cylinder 7. This matches the paper's video.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jianzhuozhuTHU__MPC-D-CBF.git
cd jianzhuozhuTHU__MPC-D-CBF
docker build --progress=plain -t osrr/jianzhuozhuthu__mpc-d-cbf:demo .
docker run --rm -e ROS_DOMAIN_ID=92 osrr/jianzhuozhuthu__mpc-d-cbf:demo     # prints [demo] RESULT: PASS|FAIL
```

With an X11 display the original GUI workflow (rviz) can be started as shown in the Dockerfile header.

## Limitations / notes

- Only the bundled simulation scenario exists in the repo; the paper's comparisons (MPC-DC, MPC-CBF baselines,
  real Jackal/Scout experiments) are not included, so only the qualitative behaviour was reproduced.
- Collision is judged geometrically from Gazebo model poses (center distance < 0.25 m cylinder radius + 0.215 m
  Jackal half width), not from contact sensors.
- Upstream bug (relevant for a PR): `local_map/include/KM.hpp` can pass NaN costs to
  `third_party/Hungarian.hpp`, which then loops forever. The guard is applied only inside the image.
- Results vary run to run (Gazebo/ROS timing, CPU lidar, 10-25 infeasible IPOPT solves where the planner reuses
  the shifted previous solution); no ablation without the CBF constraints was run.
- Harmless `No p gain specified for pid` messages come from gazebo_ros_control.
- The Python controller raises `ROSInterruptException` at shutdown (benign).
