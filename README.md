# Braccio pick and place in ROS 2

<img align="right" width="210" src="docs/braccio.png" alt="Orange Arduino Braccio arm with open fingers">

**Can an arm carry a block across its workspace twice without restarting the world?**

This classroom project moves a 25 × 25 × 80 mm cuboid from A to B. The next cycle parks the arm, resets the block at A and repeats. Watch the block in Gazebo and compare it with the collision object in RViz.

**Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2 · Python**

Model rendering by Jonathan Balzer. [Credits](CREDITS.md)
<br clear="all">

![Park, approach A, close and attach, lift and carry, release at B, retreat](docs/cycle.png)

## What makes the block follow the gripper?

Closing the fingers sends a trajectory. A Gazebo plugin then temporarily fixes the block to link5. MoveIt receives a separate attached collision object computed from the tool transform. The arm travels directly between the two lift poses. After release and retreat, the program reads the final block pose and updates the planning scene.

This is a fixed-joint grasp with approximate collision geometry. The initial approach omits the block from the MoveIt world. The demo cannot validate grip force, contact or hardware clearance. **Use simulation only.** Keep hardware drivers and bridges stopped.

## Run the experiment

The original lab simulation completed the transfer. A fresh-machine Gazebo run of this portable version remains to be verified. The GitHub workflow checks source files only.

1. Clone this repository using **Code → HTTPS** and open its root in a terminal.
2. Follow [installation and startup](docs/RUN.md).
3. For a quick check with Python 3.10+ and Bash, run the following without starting ROS.

~~~bash
python3 scripts/check.py
~~~

## Explore the code

| Where | What to look for |
|---|---|
| [Demo](pick_place/braccio_final_demo.py) | Five joint targets in radians and 12 stages in run() |
| [World](pick_place/empty_pick_place.sdf) | Physics, ground and attachment services |
| [Block](pick_place/cuboid_A_dynamic.sdf) | Mass and collision geometry in SI units |
| [Controllers](src/braccio_gazebo/config/controllers.yaml) | Five arm joints and a separate gripper joint |
| [MoveIt launch](src/braccio_moveit_config/launch/braccio_gazebo_moveit.launch.py) | Planning server, simulated time and RViz |

## Try a repeatability test

Run three cycles. Record the final X, Y, Z and yaw printed after each release. Compute the largest minus smallest X in metres and multiply by 1,000 for the spread in millimetres. Does a small spread prove that B is accurate? Compare against an independently specified target to find out.

Report issues with the failing stage number, controller status and relevant error text. Remove private paths and account details from logs.
