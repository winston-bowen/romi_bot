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

Two terminals in `romi_bot_ws`, each with `install/setup.bash` sourced:

    # 1. Gazebo's small_house with the robot; cameras:=false runs it faster
    ros2 launch romi_bot_description gazebo.launch.py cameras:=false

    # 2. once the robot is in Gazebo: the wheel controller, the EKF, then the joystick, the keyboard and the mux
    ros2 launch romi_bot_controller controller.launch.py
    # robot_localization's EKF: odom -> base_footprint from the wheels and the IMU
    ros2 launch romi_bot_localization local_localization.launch.py use_sim_time:=true
    ros2 launch romi_bot_controller teleop.launch.py use_sim_time:=true

The keyboard (`romi_bot_controller/keyboard_teleop.py`, from ros_romi_bot) opens a
small "Keyboard teleop" window where there is a display: click it, and hold the
arrow keys or W/A/S/D; keys combine (Up+Left drives forward while turning left),
Q/E/Z/C drive in an arc, +/- change the speed and Space stops. It also reads the
terminal that runs `teleop.launch.py`, one key at a time. `use_keyboard:=false`
leaves it out. `keyboard_teleop.yaml` sets its speeds (0.3 m/s and 1.5 rad/s to
start).

With `robot:=rosmaster_x3_plus` the keyboard also moves the X3 Plus's arm, through
`arm_controller` and `gripper_controller`: 1-5 pick a joint, I/K move it 0.1 rad
a press (`arm_step`), O/P open and close the gripper, H stands the arm straight
up and R folds it to rest with the camera forward. Moves stay within the joint
limits in the robot's model (a joint already past one, as in the real arm's
folded pose, only moves back toward its range), and the real robot's board moves
the arm slowly whatever is asked.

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
`cameras:=true`): colour on `/camera/rgb0/image_raw` and depth on
`/camera/depth0/image_raw` and `/camera/depth0/points`, 640×480 at 20 frames per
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

### The real X3 Plus

The X3 Plus's wheels, arm, gripper and IMU are its Yahboom driver board's,
through the `embedded_robotics` firmware on the board's STM32. `rosmaster_x3_plus_firmware`
is this end of that link: its ros2_control hardware interface talks to the
board over the board's USB serial port, and the IMU goes to `/imu/out` through
`imu_sensor_broadcaster`. The board holds the wheel speeds itself and moves the
arm slowly: at most `arm_counts_per_second` (default 120, about 10 degrees a
second; the board caps it at 300), however fast a trajectory asks. The arm is
only commanded once every servo has answered, so it never starts from a
guessed position. If the servos are unpowered when the hardware starts, the arm
stays uncommanded until it is started again.

Setting up a Jetson for the X3 Plus from scratch (JetPack, Docker and NVIDIA's
runtime, device rules, VNC, the image, the container, the board's first
firmware, the voice module): [docs/jetson_setup.md](docs/jetson_setup.md).

The board and the voice module (below) are both CH340 USB serial adapters
without serial numbers, so `/dev/serial/by-id` names only one of them; the
Jetson tells them apart by product ID, with this rule (`/dev/x3_board`,
`/dev/x3_voice`, the launch files' defaults):

    sudo tee /etc/udev/rules.d/99-x3-serial.rules <<'EOF'
    SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="x3_board"
    SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7522", SYMLINK+="x3_voice"
    EOF
    sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty

On the Jetson, in a container from ros2_docker_env's Jetson image, with the
serial ports (every USB serial port, major 188, under the Jetson's `/dev`, so
the names above and replugged adapters reach it), the camera, and the GPU
through NVIDIA's runtime (CUDA, cuDNN and TensorRT in the image):

    docker run -d --name x3_ros --init --net=host --ipc=host --runtime nvidia --gpus all \
      -e CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="wlP1p1s0"/></Interfaces></General></Domain></CycloneDDS>' \
      -v /dev:/dev --device-cgroup-rule "c 188:* rmw" \
      --device /dev/video0 --device /dev/video1 \
      --device-cgroup-rule "c 189:* rmw" --device-cgroup-rule "c 81:* rmw" \
      -v /run/udev:/run/udev:ro --group-add dialout --group-add video \
      -v /tmp/.X11-unix:/tmp/.X11-unix -v $HOME/.Xauthority:/home/ros/.Xauthority:ro -e DISPLAY=:1 \
      -v $HOME/romi_bot:/home/ros/romi_bot -e ROS_DOMAIN_ID=2 \
      ros2_docker_env:jetson_jazzy sleep infinity

`--init` reaps the processes that exit inside the container (without it, every
finished command in `docker exec` stays a zombie). `CYCLONEDDS_URI` puts every
process in the container on the Wi-Fi interface, as `real_robot.launch.py`
does for its own nodes (`network_interface:=`): processes with different
Cyclone interfaces still see each other's small messages, but not large ones
such as the camera's 3.7 MB point clouds, so a `ros2 topic hz` from a shell
without it shows nothing on `/camera/depth0/points` while the robot's nodes
get it. Use the interface's name on the Jetson in question (`ip -br addr`).

    ros2 launch romi_bot_bringup real_robot.launch.py robot:=rosmaster_x3_plus network_interface:=wlP1p1s0

**Battery.** The board watches the LiPo pack and beeps its buzzer twice every
ten seconds while it is low (low for five readings in a row, so a dip under
load does not count; it runs with or without ROS). It assumes a 4S pack;
`battery_cells:=3` says otherwise (the board's CLI: `battery 3s`). The board's
divider reads only up to 13.3 V (Yahboom made it for 3S), so a 4S pack reads
over range until it is down to 3.3 V a cell: a 4S pack counts as low as soon
as the board can read it at all, a 3S pack below 3.5 V a cell (10.5 V). Below
2.5 V a cell there is no pack (switched off, the board on USB power): no
alarm. ROS gets `/battery_state`, `/battery/overrange` and `/battery/low`
(latched). To hear it without a flat pack, the board's CLI: `buzzer 500` (a
tone), `battery test 20` (twenty seconds of the alarm and of `/battery/low`,
so the voice alert too; `battery test off` ends it).

**Voice alerts.** The `voice_alerts` node (C++) speaks on Yahboom's voice module
(ASR-TTS, on the Jetson's USB, its slide switch on the STC serial side;
`voice:=false` leaves it out): "battery low"
when `/battery/low` turns on and every minute while it stays on, and any
phrase ID published on `/voice/phrase`. The module speaks only phrases built
into its firmware (`AA 55 FF <ID> FB` at 115200 baud). Its factory phrases
(IDs 0x5F-0x8A) are about colours and sorting rubbish, so "battery low" is a
phrase to add to its firmware, as ID 0x8B by default (`battery_low_phrase:=`):
Yahboom's [Voice_Module_ASR-TTS](https://github.com/YahboomTechnology/Voice_Module_ASR-TTS)
"3. Customized protocol entry creation" (a broadcast word, passive, sent as
`AA 55 FF 8B FB`), made on ChipIntelli's platform and flashed with Yahboom's
burning tool. To check the module without ROS:
`voice_phrase_map.py --say 0x58` ("I am ready" on this robot's module) and
`voice_phrase_map.py --listen 30` (prints what it sends: say "Hi Yahboom").
This robot's module turned out to speak Yahboom's published list 0x0E lower
("I am ready" is 0x58, not 0x67), and not reliably: some phrases play only
sometimes, after a repeat, or seemingly the one before. What it says, mapped by
ear, is in `rosmaster_x3_plus_firmware/config/voice_phrases_factory.json`;
`voice_phrase_map.py` (on the Jetson, with the launch stopped) maps another
module or firmware the same way.

The lidar is the A1 on its CP2102 adapter, through the same laser filter as in
simulation (`/scan_unfiltered` to `/scan`).

The board's firmware (embedded_robotics) runs behind the BSP's bootloader, so
the Jetson updates it over the same USB serial port, no debug probe: stop the
robot's launch (only one program may use the port), then in the container

    python3 flash_over_serial.py /dev/x3_board embedded_robotics.bin
    python3 flash_over_serial.py /dev/x3_board --bootloader bsp_bootloader_a.bin bsp_bootloader_b.bin

with `flash_over_serial.py` from the BSP's `bootloader/tools` (about 30 s for
the firmware, 10 s for the bootloader).

The board also takes the X3 Plus's LEDs and OLED, through the same hardware
interface:

- `/leds` (`std_msgs/UInt8MultiArray`): red, green, blue for each LED of the
  chain from the first, 0-255. The chain is the two 5-LED bars and the 14-LED
  strip, 24 LEDs.
- `/oled` (`std_msgs/String`, latched): up to four lines, one per line of text,
  about 21 characters each; lines left out are blanked.

The keyboard teleop's L steps the LEDs through off, white, red, green and blue,
and it shows its speed, the arm joint picked and the LEDs' colour on the OLED.

Windows from the container (`rqt_image_view`, RViz) open on the Jetson's VNC
desktop, display `:1` (`tigervncserver :1 -geometry 1920x1080 -localhost no`
on the Jetson; `vncviewer 10.0.0.152:1` from another computer). For the camera:

    ros2 run rqt_image_view rqt_image_view /camera/rgb0/image_raw

(`/camera/depth0/image_raw` for depth). Run it on the same ROS domain as the
robot's launch.

The real robot's launch runs on the Jetson, which has no display or terminal for
the keyboard, so drive it from your own computer, on the robot's ROS domain:

    ROS_DOMAIN_ID=2 ros2 run romi_bot_controller keyboard_teleop.py --ros-args \
      --params-file install/romi_bot_controller/share/romi_bot_controller/config/keyboard_teleop.yaml \
      -p arm:=true -r cmd_vel:=key_vel

The HP60C depth camera runs on Angstrong's `ascamera` ROS 2 driver,
`romi_bot_ws/src/ascamera`, which builds with the rest of the workspace (no ROS
package of it can be installed instead). It is unmodified from Yahboom's HP60C
download: `4.ROS2_Code/ascam_ros2_ws.zip`, file `src/ascamera`, from the Google
Drive folder that
[Yahboom's HP60C repository](https://github.com/YahboomTechnology/Nuwa-HP60C-Depth-Camera)
links in `Annex_Download_Link.txt`
(https://drive.google.com/drive/folders/1Vcm8kTs1em6Q1NqPe_3EopCoH3nbvHL4),
downloaded 2026-12-06 (zip SHA-256 begins `0a993c1621bca88b`). It is Angstrong's
node source (GPLv2, its `package.xml`) around their prebuilt camera SDK, SDK
v1.2.28.20241021, with libraries for x86_64, aarch64 and armhf (`libs/lib`); the
build picks the one for its compiler. The Jetson image needs PCL for it
(ros2_docker_env's Jetson variant installs it). Angstrong's own setup steps are
in the same folder's `5.DataSheet/ANG-LINUX-SDK_ROS User Guide.pdf`.

`real_robot.launch.py` starts it on the X3 Plus
(`rosmaster_x3_plus_firmware/launch/camera.launch.py`): colour on
`/camera/rgb0/image_raw`, depth (millimetres, registered to the colour image)
on `/camera/depth0/image_raw` and its point cloud on `/camera/depth0/points`,
640×480, the same topics as in simulation. The driver chooses what to stream
from its topics' names, which must keep `rgb0`, `depth0` and `points`; that is why
the camera's topics are named so. Its SDK opens the camera's USB device
directly, which only root may write unless the Jetson has Angstrong's rule for
the HP60C (from `ascamera/scripts/angstrong-camera.rules`), which lets any user
open the camera. The Jetson has it, made with:

    echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="3482", ATTRS{idProduct}=="6723", MODE="0666"' | sudo tee /etc/udev/rules.d/99-angstrong-hp60c.rules
    sudo udevadm control --reload-rules && sudo udevadm trigger

## Camera-based pickup and navigation

### X3 Plus parcel pickup

Use the supplied [AprilTag print file](romi_bot_ws/src/rosmaster_x3_plus_moveit_config/config/parcel_tag.svg)
on the center of the 30 mm cube's top face. Print at actual size and measure the
black square across its outside edges (22 mm by default). The detector uses the
color image and calibrated camera info to estimate the tag pose. It projects the
tag center into the depth camera, checks the observed surface range, and publishes
the cube center on `/parcel/center` in `base_footprint` at exposure time.
It accepts raw 16-bit depth in millimeters or 32-bit float depth in meters.

For a camera-based simulated mission, launch in separate terminals:

    ros2 launch romi_bot_bringup simulation_and_navigation.launch.py robot:=rosmaster_x3_plus cameras:=true depth_obstacles:=true
    ros2 launch romi_bot_supervision supervision.launch.py robot:=rosmaster_x3_plus camera_pickup:=true token:=411

The **Start Delivery** button runs the mission. Gazebo prepares the cube at the hub
and supplies the grasp constraint. The wrist camera supplies the pickup target
and observes the released tag at the destination. The default simulated mode still
runs with cameras disabled.

Physical X3 Plus supervision uses camera pickup automatically:

    ros2 launch romi_bot_supervision supervision.launch.py robot:=rosmaster_x3_plus use_sim_time:=false token:=411

The physical X3 Plus board driver is a separate integration. Its bringup must
provide Nav2, timestamped joint states and robot TF, calibrated HP60C color
and depth `image_raw` and `camera_info` under `/camera/rgb0` and
`/camera/depth0` (published reliably, as each frame is about a megabyte), the
`/arm_controller/follow_joint_trajectory` action, and
`/gripper_controller/gripper_cmd`. The latter must report measured aperture
in `grip_joint` radians and return a successful stalled result on contact.
Validate this using the cube before enabling delivery.

The launch accepts `perception_config:=/path/to/parcel_perception.yaml`. Use the
[installed defaults](romi_bot_ws/src/rosmaster_x3_plus_moveit_config/config/parcel_perception.yaml)
as a starting point. Measure the wrist-to-camera transform, then use the pickup
and drop viewing poses on the stationary robot to compare `ros2 topic echo
/parcel/center` against several measured cube positions. Both lenses must see
the tag within their calibrated working ranges. A missing detection, conflicting
depth, or unconfirmed grasp sends the mission to operator intervention.

### Depth obstacles and visual mapping

`depth_obstacles:=true` on the X3 Plus navigation launch adds filtered depth
returns to the local voxel costmap alongside the lidar. The points come from the
depth image and its camera info (16-bit millimeters or 32-bit float meters), not
from the driver's own point cloud: Gazebo's cloud, for one, is stamped with the
optical frame but laid out in the camera's x-forward frame. Change
`depth_camera:=` if the driver publishes `image_raw` and `camera_info` somewhere
other than `/camera/depth0`. Inspect `/navigation/depth_points` in RViz as the arm
moves. The filter excludes the chassis, arm, gripper and cube using the
transforms at image acquisition. The scan continues to cover the base when
the wrist faces away from the travel direction.

Add `visual_slam:=true` to the simulation or Romi hardware bringup for RTAB-Map
mapping with stereo (Romi) or registered RGB-D (X3 Plus), lidar, and filtered
odometry. RTAB-Map supplies the occupancy grid, with free space cleared along
the lidar's rays, and the map-to-odom transform. It subscribes to the camera
images reliably, so the camera drivers must publish them reliably (the default):
a best-effort image is lost whole when one of its fragments is.
The normal AMCL and SLAM Toolbox launches are disabled in this mode. Each
robot gets its own persistent database in `~/.ros`; use
`visual_database:=/absolute/path/to/site.db` for a different site. For an X3
Plus with external hardware bringup, launch `romi_bot_localization vision.launch.py
robot:=rosmaster_x3_plus visual_slam:=true` alongside its local EKF, with the
external global localizer disabled.

### The 3D map

With `visual_slam:=true` RTAB-Map also builds a 3D map, from the X3 Plus's depth
camera or the Romi's stereo pair, next to the lidar's `/map`. It makes the
following only while something subscribes to them:

- `/cloud_map`: a colored point cloud of 5 cm voxels, in two parts,
  `/cloud_obstacles` and `/cloud_ground`.
- `/octomap_full`: an OctoMap with 5 cm voxels; `/octomap_occupied_space` and
  `/octomap_empty_space` are the same as point clouds.

The simulation's RViz, and the real robot's with `rviz:=true`, opens
`visual_slam.rviz`: `/cloud_map` over the 2D map, with the OctoMap's occupied
space ready to switch on.

The X3 Plus maps with its wrist camera, which sees where the arm points, and
the simulated arm starts straight up, at the ceiling. Put it in its rest pose,
the carry pose of the delivery, with the camera ahead and a little up:

    ros2 run rosmaster_x3_plus_moveit_config arm_rest.py

The HP60C sees from 0.2 to 4 m, and hardly the floor from the rest pose. The
Romi's stereo pair, 60 mm apart, is coarser: in the simulation's house the
median error of its points against the lidar's walls was 2 cm within 2.5 m, 4 cm
within 3 m and 5 cm within 4 m, and it grows with the square of the distance.

The database keeps what the map is made of, a megabyte or two for each place the
robot added to it. Export the whole run from it as a colored point cloud (PLY,
for MeshLab or CloudCompare), with the range you trust and without the lidar:

    rtabmap-export --cloud --voxel 0.02 --max_range 3 ~/.ros/romi_bot_visual.db

The cloud and the OctoMap (2 to 8 MB a message in the simulation's house) are sent
whole each time the map grows: view them from a computer on a fast link, not
over the robot's Wi-Fi.

### Romi stereo odometry

Calibrate the mounted pair together at the operating resolution (640×480).
For example, for an 8×6 inner-corner board with 25 mm squares:

    ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --approximate 0.03 --ros-args -r left:=/camera1/image_raw -r right:=/camera2/image_raw -r left_camera:=/camera1 -r right_camera:=/camera2

Load the resulting left/right stereo YAML files through `camera1_calibration`
and `camera2_calibration` as file URLs. The right projection matrix must encode
the measured baseline. Camera topics use sensor timestamps; the stereo
synchronizer accepts at most 30 ms separation. Start in observation mode:

    ros2 launch romi_bot_bringup real_robot_and_navigation.launch.py stereo_odometry:=observe camera1_calibration:=file:///home/ros/calibration/left.yaml camera2_calibration:=file:///home/ros/calibration/right.yaml

Observe mode publishes `/visual_odometry` independently. For a repeatable
comparison, record a loop that starts and ends on the same floor mark:

    ros2 bag record -o romi_stereo_loop /camera1/image_raw /camera1/camera_info /camera2/image_raw /camera2/camera_info /scan /imu/out /romi_bot_controller/odom /tf /tf_static /visual_odometry /odometry/filtered

Compare return-to-start error, visual tracking gaps during turns, and Pi load.
Use `stereo_odometry:=fuse` to feed visual planar velocity and yaw rate to the
wheel/IMU EKF. The EKF continues to publish the odom-to-base transform. Either
mode works with or without persistent visual mapping; `off` is the default.
