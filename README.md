# romi_bot
Differential drive land rover

ROS 2 Jazzy workspace in `romi_bot_ws`; its packages go in `romi_bot_ws/src`.

## Development container

Everything here is built and run in the ROS 2 Jazzy container of
[ros2_docker_env](https://github.com/winston-bowen/ros2_docker_env), which has
ROS 2, Gazebo, nav2, ros2_control and the other packages these launches use:

    docker pull ghcr.io/winston-bowen/ros2_docker_env:desktop_jazzy

Run it as its README shows (display, GPU and this repository mounted), and
build inside it.

## Building

From `romi_bot_ws`, and again after any change:

    colcon build
    source install/setup.bash

## The whole simulation, one launch

    # Gazebo, driving, EKF, AMCL in small_house's map and RViz; nav2 30 s in
    ros2 launch romi_bot_bringup simulation_and_navigation.launch.py cameras:=false

    # without nav2; use_slam:=true makes a map with slam_toolbox instead of AMCL
    ros2 launch romi_bot_bringup simulated_robot.launch.py cameras:=false

Send goals with RViz's 2D Goal Pose once nav2 is up (about 40 s in). Drive with a
gamepad, or the keyboard in a terminal of its own (below). `gui:=false` runs
Gazebo without its window; `real_time_factor:=3` asks it to run faster.
Sourcing `install/setup.bash` selects Cyclone DDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`,
unless it is already set): with Fast DDS, nav2's bringup intermittently stalled
("failed to send response to /<server>/change_state", or the lifecycle manager
losing AMCL). Start every terminal, RViz included, from a sourced shell so all
of them use the same one.

The sections below start the same pieces one by one.

## Driving the simulated robot

Three terminals in `romi_bot_ws`, each with `install/setup.bash` sourced:

    # 1. Gazebo's small_house with the robot; cameras:=false runs it faster
    ros2 launch romi_bot_description gazebo.launch.py cameras:=false

    # 2. once the robot is in Gazebo: the wheel controller, the joystick, the mux and the EKF
    ros2 launch romi_bot_controller controller.launch.py
    ros2 launch romi_bot_controller teleop.launch.py use_sim_time:=true
    # robot_localization's EKF: odom -> base_footprint from the wheels and the IMU
    ros2 launch romi_bot_localization local_localization.launch.py use_sim_time:=true

    # 3. the keyboard (it reads the terminal it runs in)
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=key_vel

With a gamepad, hold button 4 (left bumper) and use the left stick to go
forward and back and the right stick to turn. The joystick wins over the
keyboard, and both over navigation (`twist_mux`).

The model alone, with sliders for the wheels: `ros2 launch romi_bot_description display.launch.py`.

## Yahboom's ROSMASTER X3 Plus

`rosmaster_x3_plus_description` is the X3 Plus as built here: Yahboom's mecanum
base and arm, with a Nuwa-HP60C depth camera on the wrist, an RPLIDAR A1 on the
middle deck, a Jetson Orin Nano Super in its case, a 4S battery and RGB lights.
`meshes/SOURCES.md` lists each part's source and what is estimated.

`robot:=rosmaster_x3_plus` picks it instead of the Romi (`robot:=romi_bot`, the
default) in every simulation launch above, for example:

    ros2 launch romi_bot_bringup simulation_and_navigation.launch.py robot:=rosmaster_x3_plus cameras:=false

Its four mecanum wheels drive through ros2_control's `mecanum_drive_controller`
(`romi_bot_controller/config/rosmaster_x3_plus_controllers.yaml`), which takes
velocities on `/rosmaster_x3_plus_controller/reference`, sideways included, and
publishes `/rosmaster_x3_plus_controller/odometry`; the keyboard moves it
sideways with Shift and the usual keys, the joystick with the left stick's
sideways push.
Its other settings, chosen by `robot` in the launches:

- the EKF also fuses its sideways speed (`romi_bot_localization/config/ekf_rosmaster_x3_plus.yaml`);
- AMCL uses its omnidirectional motion model, and nav2 its 0.2 m radius (`ROBOT_PARAMETERS` in
  `global_localization.launch.py` and `navigation.launch.py`);
- its lidar, on the middle deck under the top one, sees parts of the robot behind it:
  `laser_filters` drops points within the robot (`rosmaster_x3_plus_description/config/scan_filter.yaml`),
  from `/scan_unfiltered` to `/scan`.

In the simulation it has its IMU, lidar and Nuwa-HP60C depth camera (with
`cameras:=true`): colour on `/camera/color/image_raw` and depth on
`/camera/depth/image_raw` and `/camera/depth/points`, 640×480 at 20 frames per
second. Its arm's five joints are held by ros2_control's `arm_controller`
(a `joint_trajectory_controller`, started by `controller.launch.py`); the arm
starts straight up, where the camera sees the ceiling, and its gripper is rigid
in the simulation. To swing it into the pose it rests in on the robot, gripper
and camera forward:

    ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "{joint_names: [arm_joint1, arm_joint2, arm_joint3, arm_joint4, arm_joint5], points: [{positions: [0.0, 1.2, -1.0, -1.4, 0.0], time_from_start: {sec: 3}}]}"

Its gripper is ros2_control's `gripper_controller` (control_msgs `GripperCommand`
on `/gripper_controller/gripper_cmd`: `grip_joint` 0 closed, -1.54 open, 59 mm
between the fingers); in Gazebo the fingers follow `grip_joint` as its mimic
joints. A parcel (`rosmaster_x3_plus_description/models/parcel`, a 30 mm cube)
is held by a joint Gazebo makes from the hand to it on `std_msgs/Empty` on
`/gripper/attach`, and drops on `/gripper/detach`; it starts attached, so detach
it once it is spawned when testing the gripper manually.

MoveIt plans the arm (`rosmaster_x3_plus_moveit_config`: the `arm` group up to
`grasp_link`, between the fingers, pick_ik for its five joints, and the named
poses `up` and `rest`), and runs its plans on `arm_controller`:

    ros2 launch rosmaster_x3_plus_moveit_config move_group.launch.py rviz:=true

Pointing straight down, the arm reaches about 0.26 m ahead of `base_footprint`
near the floor, less higher up.

To run a parcel delivery in the X3 Plus simulation, start these launches in two
terminals with this workspace sourced:

    ros2 launch romi_bot_bringup simulation_and_navigation.launch.py robot:=rosmaster_x3_plus
    ros2 launch romi_bot_supervision supervision.launch.py robot:=rosmaster_x3_plus token:=411

Open http://localhost:8765/?token=411, press **Connect**, choose a destination
such as **Main St**, then press **Start Delivery**. Supervision starts MoveIt.
The robot goes to **Delivery Hub**, where Gazebo positions the cube 24 cm in
front of the base. It picks up the cube, drives with its arm in the carry pose,
and sets it down at the destination before reporting delivery. This simulation
uses a known pickup pose. The wrist camera supplies the operator's alert photos.

## Making a map

With the robot driving as above, start slam_toolbox and RViz:

    ros2 launch romi_bot_mapping slam.launch.py use_sim_time:=true
    ros2 run rviz2 rviz2 -d install/romi_bot_description/share/romi_bot_description/rviz/slam.rviz --ros-args -p use_sim_time:=true

Drive through every room, then save the map into the package (rebuild to install it):

    ros2 run nav2_map_server map_saver_cli -f src/romi_bot_mapping/maps/<name>/map --ros-args -p use_sim_time:=true

`maps/small_house` is the map of Gazebo's small_house, carried over from `ros_romi_bot`.

## Finding the robot in a map

With the robot driving as above (and no slam_toolbox), start map_server and AMCL in `small_house`'s map, and RViz:

    ros2 launch romi_bot_localization global_localization.launch.py use_sim_time:=true
    ros2 run rviz2 rviz2 -d install/romi_bot_description/share/romi_bot_description/rviz/mapping.rviz --ros-args -p use_sim_time:=true

`map_name:=<folder of romi_bot_mapping/maps>` picks another map, `amcl_config:=` another parameters file.
AMCL starts at the map's origin, where Gazebo spawns the robot; elsewhere, set the pose with RViz's 2D Pose Estimate.

## Navigating

With the robot found in its map as above, start nav2 and send goals with RViz's Nav2 Goal:

    ros2 launch romi_bot_navigation navigation.launch.py use_sim_time:=true
    ros2 run rviz2 rviz2 -d install/romi_bot_description/share/romi_bot_description/rviz/navigation.rviz --ros-args -p use_sim_time:=true

`config/nav2_params.yaml` is nav2's stock parameter file; its header lists every change.

## The delivery supervisor

With the simulation and nav2 up, start the supervisor and the delivery app's
page (`remote_supervisor/index.html`, served with its WebSocket by `remote_supervisor/bridge.py`):

    ros2 launch romi_bot_supervision supervision.launch.py token:=411

When the robot stops and asks for help, the Context-Rich Alert also shows:

- a map of where it got stuck: the path it first planned, the one it was
  following then, and what the lidar sees that isn't on the map, in red where
  that blocks either path. The lidar sees only the side facing it, at its own
  height.
- what its left camera saw then, and after each of nav2's recovery moves (spins
  and backing up), up to five photos (`/camera1/image_raw`, the supervisor's
  `camera_topic`). With `cameras:=false` there is only the map.

Open http://localhost:8765/?token=411 and press Connect. Any text works as the
token; without one, anyone on the network can command the robot. `port:=`
changes the port.

It delivers to the places in `config/places_small_house.yaml` (`map_name:=` or
`places_file:=` for others). Commands go in as JSON on
`/supervision/operator_command` (`start_mission` with a `destination`,
`retry_goal`, `alt_destination` with a `destination`, `abort_mission`), and the
mission state comes out as JSON on `/supervision/event`. For example:

    ros2 topic pub --once /supervision/operator_command std_msgs/msg/String "{data: '{\"action\": \"start_mission\", \"destination\": \"Main St\"}'}"
    ros2 topic echo /supervision/event

## The real robot

The wheels and the IMU are the BeagleBone Blue's, through its program
`bbblue_sensor_passthrough` (from `beagle_bone_blue_diff_robot_hw_control`),
which must be running on the board. `romi_bot_firmware` is this end of that
link: the ros2_control hardware interface and the IMU publisher.
`include/motorinterface` holds a copy of the message formats the board's
program uses; keep it in step with the board's.

On the robot's Raspberry Pi, which reaches the board over the robot's USB
network (the default address):

    ros2 launch romi_bot_bringup real_robot_and_navigation.launch.py

    # without nav2; use_slam:=true makes a map instead of finding the robot in one
    ros2 launch romi_bot_bringup real_robot.launch.py

From another computer, give the board's address there, and add `rviz:=true`
where there is a display:

    ros2 launch romi_bot_bringup real_robot.launch.py board_address:=10.0.0.137 rviz:=true

The lidar is used where `/dev/rplidar` exists (the robot's own computer);
elsewhere everything else runs without it. Likewise the stereo camera, where
the computer has its two IMX219s: `/camera1` is the left eye and `/camera2` the
right, 640×480 at 15 frames per second (`camera_ros`). On the Pi they need
Raspberry Pi's own libcamera, which ros2_docker_env's Raspberry Pi image builds,
and the container run with `-v /run/udev:/run/udev:ro`. `map_name:=` picks the map AMCL
uses: `romi_bot_mapping/maps` has `small_corridor` from ros_romi_bot, in addition
`small_house`.

AMCL starts the robot at the map's origin facing +x, unless the map's folder has
a `start_pose.yaml`. `small_corridor`'s is its Delivery Hub, at the map's
origin: the corridor's end, centred about half a metre from the end wall,
facing along the corridor to the far end. Put the robot there before launching.

The delivery app on the robot, with `small_corridor`'s places
(`config/places_small_corridor.yaml`); `use_sim_time:=false` because the robot
has no simulation clock, and on sim time the supervisor's timers never run:

    ros2 launch romi_bot_supervision supervision.launch.py map_name:=small_corridor use_sim_time:=false token:=411

ROS talks on the robot's Wi-Fi, `wlan0`, where the computer has one
(`network_interface:=` names another). Cyclone DDS uses a single network
interface; left to choose, on the Pi it took the board's USB network, which
other computers can't reach, so RViz on another computer showed nothing.
