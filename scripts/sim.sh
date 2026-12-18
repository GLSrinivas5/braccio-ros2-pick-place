#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="braccio_sim_$(id -u)"
export GZ_SIM_RESOURCE_PATH="$PWD/src:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$(ros2 pkg prefix runtime_link_attacher)/lib:$(ros2 pkg prefix gz_ros2_control)/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
case "$1" in
  world)
    mkdir -p .run
    python3 - <<'PY'
from pathlib import Path
from xml.sax.saxutils import escape
p = Path('src/braccio_gazebo')
s = (p/'urdf/braccio_control_anchored.sdf').read_text()
Path('.run/arm.sdf').write_text(s.replace('@CONTROLLERS@', escape(str((p/'config/controllers.yaml').resolve()))))
PY
    exec gz sim -r "$PWD/pick_place/empty_pick_place.sdf" ;;
  clock) exec ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' ;;
  description) exec ros2 launch braccio_gazebo description.launch.py ;;
  spawn)
    ros2 run ros_gz_sim create -world empty -file "$PWD/.run/arm.sdf" -name braccio -z 0.05
    for name in joint_state_broadcaster arm_controller gripper_controller; do
      ros2 run controller_manager spawner "$name" --controller-manager-timeout 60
    done
    ros2 run ros_gz_sim create -world empty -file "$PWD/pick_place/cuboid_A_dynamic.sdf" -name pickup_cuboid_A -x 0.119027 -y -0.129545 -z 0.04 -Y -0.794 ;;
  plan) exec ros2 launch braccio_moveit_config braccio_gazebo_moveit.launch.py ;;
  status)
    ros2 control list_controllers
    ros2 action info /move_action
    ros2 service list | grep runtime_link_attacher
    timeout 10 ros2 topic echo /clock --once ;;
  demo)
    if ros2 node list | grep -E 'braccio_(unified_bridge|trajectory_adapter)'; then echo 'Hardware node detected. Stop.'; exit 1; fi
    gz model -m pickup_cuboid_A --pose
    exec python3 pick_place/braccio_final_demo.py --execute ;;
  *) echo 'Use world, clock, description, spawn, plan, status or demo'; exit 2 ;;
esac
