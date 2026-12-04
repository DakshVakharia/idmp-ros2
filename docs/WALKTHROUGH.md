# ROS 2 port: file-by-file walkthrough

Target: ROS 2 Humble. Nothing is committed or pushed. Your original `~/IDMP` is untouched.

| Path | What it is |
|---|---|
| `~/IDMP_ros2` (branch `ros2`) | Port of IDMP, based on `408c6ac` |
| `~/Simulation_ros2` (branch `ros2`) | Port of your MuJoCo workcell, based on `main` `f687977` |
| `~/idmp_ws` | colcon workspace; `src/` holds symlinks to the two repos |

## Data flow in the simulation

```
mujoco_ros_cell.py -> depth image -> depth_to_cloud.py -> /camera/depth/points
  -> cloud_filter -> /points_filt -> idmp -> /gp_pcl + query_dist_field
mujoco_ros_cell.py -> /joint_states -> robot_state_publisher -> arm TF + RViz model
```

## 1. IDMP_ros2

### C++

| File | Change |
|---|---|
| `src/IDMP_main.cpp` | Rewritten against `rclcpp`. The node is a class derived from `rclcpp::Node`. Parameters are declared, and numbers may be written as integers or decimals. The cloud, camera info and service callbacks have separate callback groups on a 4-thread executor. `pcl_ros` is replaced by `pcl_conversions`, `tf2_eigen` and PCL transforms. Camera info now takes the mutex. Trailing whitespace was also removed. |
| `include/IDMP/IDMP_main.h` | Matching class declaration and ROS 2 includes. |
| `src/IDMP/IDMP.cpp` | ROS 2 logging. The "no camera info yet" check now runs before the temporary map is built; the frame is still dropped. |
| `include/IDMP/IDMP.h` | One include renamed. |
| `src/cloud_filter_node.cpp` | **New.** Crop box and voxel grid, replacing the ROS 1 filter chains. It does not remove the robot body. |

The mapping and GP code (`gp.cpp`, `octree.cpp`, `kdtree/`) is unchanged.

### Interface and build

| File | Change |
|---|---|
| `srv/GetDistanceGradient.srv` | `time stamp` became `builtin_interfaces/Time stamp`. |
| `CMakeLists.txt` | catkin to `ament_cmake`, C++17, builds `idmp` and `cloud_filter`. The exact OpenCV 4.2 requirement is gone. `tools/` is no longer built or installed. |
| `package.xml` | ROS 2 dependencies, format 3. |

### Config

| File | Change |
|---|---|
| `config/params_{ball,cow,live,realsense}.yaml` | ROS 2 parameter layout. `idmp_caminfo_topic` is split into `idmp_caminfo_topics` and `idmp_camera_frames`. |
| `config/filter_{realsense,kinect,zed}.yaml` | **New.** Settings for `cloud_filter`. |
| `config/{realsense,kinect,zed}FilterChain.yaml` | Removed. The Kinect and ZED robot body filter settings went with them (still in git history). |

### Launch

| File | Change |
|---|---|
| `launch/run.launch.py` | Generic launch with `params_file` and `use_sim_time`. Bag playback and cloud merging are not ported. |
| `launch/run_dynamic_ball.launch.py` | IDMP and RViz. |
| `launch/run_cow_and_lady.launch.py` | Filter, IDMP and RViz. The camera info publisher it needs is not ported. |
| `launch/realsense.launch.py` | Driver, filter, IDMP. The visual preset setting is not ported. |
| `launch/zed.launch.py` | Driver, filter, IDMP. ArUco tag publishing is not ported. |
| `launch/kinect.launch.py` | Replaces `kinect_UR5e.launch`, without the UR driver or robot filter. |
| `launch/*.launch` (8 files) | Removed. `kinv1` and `vscode_debug` have no replacement. |

The camera launch files have not been run against real drivers.

## 2. Simulation_ros2

### Scripts

| File | Change |
|---|---|
| `scripts/mujoco_ros_cell.py` | ROS node rewritten with `rclpy`. The arm holds its home pose (jog interface not ported). For speed: no shadows, reflections or anti-aliasing in the camera render, and RGB only when subscribed. |
| `scripts/depth_to_cloud.py` | **New.** Depth image to point cloud, replacing `depth_image_proc`. |

`scene.py`, `depth_noise.py`, `mujoco_rgbd_node.py` and `mujoco_robot_sim.py` are unchanged. The standalone node in `mujoco_robot_sim.py` is still ROS 1.

### Launch and config

| File | Change |
|---|---|
| `launch/idmp_demo.launch.py` | **New.** Starts the whole system, including `robot_state_publisher`. |
| `launch/sim.launch`, `launch/idmp_demo.launch` | Removed. |
| `config/idmp_params.yaml` | ROS 2 layout. The unused `idmp_obs_skip`, `idmp_env_pcd` and `idmp_min_env_points` entries were dropped. |
| `config/idmp_filter.yaml` | **New**, replaces `idmp_filter_chain.yaml` with the same crop and 2 cm voxel values. |
| `config/sim.rviz` | **New.** Map, filtered cloud, TF, robot model, camera panel (off). |
| `config/fastdds.xml` | **New.** Larger shared-memory buffer so images and clouds are dropped less. |

### Robot model

| File | Change |
|---|---|
| `urdf/workcell.urdf.xacro` | **New.** UR5e from `ur_description` plus the Hand-E gripper. |
| `urdf/robotiq_hande.urdf.xacro` | Copied from your semantic-classification repo; Gazebo tags removed, mesh paths changed. |
| `meshes/hande/` | Copied gripper meshes with an Apache-2.0 `NOTICE`. |

### Build and run

| File | Change |
|---|---|
| `CMakeLists.txt` | **New.** Installs scripts, assets, launch, config, URDF and meshes. |
| `package.xml` | catkin to `ament_cmake`. |
| `run_sim.sh` | **New.** Sources ROS and the workspace, then launches. |
| `.venv/` | Local MuJoCo 3.12.0 and NumPy 1.26; ignored by git. |

## Run and stop

```bash
cd ~/idmp_ws && source /opt/ros/humble/setup.bash && colcon build
~/Simulation_ros2/run_sim.sh
pkill -INT -f "ros2 launch mujoco_sim"
```

## What was tested

- IDMP with a synthetic flat wall: distances matched in static, dynamic and fusion modes.
- Simulation: whole chain ran; about 7 Hz map updates (target 15) and 58 Hz joint states (target 125), measured before the robot model was added.
- Robot model: tool flange within 8 mm of the MuJoCo flange.
- Not tested: real cameras, datasets, moving obstacles.

## Open items

- Robot self-filter, so the arm is currently mapped as an obstacle.
- RMP2 controller and jog interface.
- `tools/`, READMEs and the IDMP RViz config are still ROS 1.
- Commits and new GitHub repositories (keep IDMP's GPL-3.0 license and author credits).
