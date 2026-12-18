# Run the simulation on Ubuntu 24.04

Use a fresh terminal without other robot overlays. Install [Jazzy Desktop](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) first. Use a simple folder path without spaces. The repository root is itself a colcon workspace.

~~~bash
sudo apt update
sudo apt install git python3-colcon-common-extensions ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-ros2-control ros-jazzy-moveit
bash scripts/build.sh
~~~

The build script checks the files and clones the pinned attachment plugin into an ignored directory. Its CMake project needs gz-sim8 development files. If CMake cannot find them, check the Harmonic installation and gz-sim vendor environment. With the [Gazebo Harmonic OSRF repository](https://gazebosim.org/docs/harmonic/install_ubuntu/) configured, the development package is libgz-sim8-dev. Avoid mixing different Gazebo releases. Stop on any build error. Check that four packages finish.

## Start in order

Open each terminal in the same repository root. Leave T1–T4 running. Wait for each stated result. The helper sources Jazzy and the local install in every terminal. It selects ROS domain 42, localhost discovery and a user-specific Gazebo partition. Keep physical drivers off.

| Terminal | Command | Expected result |
|---|---|---|
| T1 | bash scripts/sim.sh world | Gazebo opens the empty world. Check the clock advances. |
| T2 | bash scripts/sim.sh clock | Gazebo time flows to ROS. |
| T3 | bash scripts/sim.sh description | Robot state publisher starts. |
| T4 | bash scripts/sim.sh spawn | Arm at z = 0.05 m, three controllers and one block. Run once. |
| T4 | bash scripts/sim.sh plan | After spawn returns, MoveIt and RViz open. |
| T5 | bash scripts/sim.sh status | Three active controllers, one move_action server, attach and detach services and advancing time. |
| T5 | bash scripts/sim.sh demo | Check the block is free and the scene clear. Type YES only then. |

Watch for the block lifting at stage 7, crossing at 8 and separating at 10. After stage 12, compare the printed pose with Gazebo. Repeat just the demo command after a clean finish.

## If something stops

- Missing meshes or controller YAML — launch using the helper. It generates .run/arm.sdf with the local path on each world start.
- No controller manager — inspect T1 for gz_ros2_control errors, check T3 and resume physics. Do not spawn a second arm.
- No attach service — check the build and T1 for libruntime_link_attacher.so. Start the supplied world.
- Multiple planning servers — close other MoveIt demos and restart one planning launch.
- Interrupted transfer — the block may still be attached. Stop demo and launch processes with Ctrl+C, close the world and start again from T1.
- Clean shutdown — after completion stop T4, T3, T2 and T1 with Ctrl+C. Save the final coordinates before closing T5.
