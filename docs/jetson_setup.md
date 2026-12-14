# Standing up the X3 Plus's Jetson

Everything done to the X3 Plus's Jetson outside this repository: the operating
system, Docker and NVIDIA's runtime, device rules, remote access, the robot's
container, the driver board's firmware and the voice module. A new Jetson set
up in this order runs the robot as the first one does. The robot's software
itself runs in the container; the Jetson's own system only gets what the
container cannot do for itself (marked **host**).

The first Jetson, checked 2026-12-09: a Jetson Orin Nano Super developer kit,
JetPack 7.2.1 (L4T R39.2.1, Ubuntu 24.04.4), 25 W power mode, Docker 29.7.2,
NVIDIA Container Toolkit 1.19.1, user `jetson-orin-nano-00`, on Wi-Fi
(`wlP1p1s0`, 10.0.0.152).

## 1. What is plugged into it

| Device | USB | Its name on the Jetson |
|---|---|---|
| Yahboom's ROS driver board (STM32F103) | CH340, `1a86:7523` | `/dev/x3_board` (rule below) |
| Yahboom's voice module (ASR-TTS) | CH340, `1a86:7522` | `/dev/x3_voice` (rule below) |
| RPLIDAR A1 | CP2102, `10c4:ea60` | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` |
| Angstrong HP60C depth camera | `3482:6723` | `/dev/video0`, `/dev/video1`, and its USB device (rule below) |
| SEGGER J-Link (only to install the board's bootloader once) | `1366:0101` | |

The two CH340s have no serial numbers, so `/dev/serial/by-id` names only one
of them: the rule in step 4 names them by product ID.

The voice module's slide switch must be on its **STC serial** side (Yahboom:
"slide the module to the right"). On the other side its USB port reaches the
voice chip's own log at 921600 baud ("send @ index:..."), and the module
neither takes commands nor speaks.

## 2. The operating system (host)

1. Flash JetPack 7.2.1 with NVIDIA's SDK Manager (or its SD card image), and
   create the user.
2. Power mode 25 W (the kit's highest without MAXN):

       sudo nvpmodel -q          # shows the modes; on the first Jetson 25 W is mode 1
       sudo nvpmodel -m 1

3. The user's groups: Docker without sudo, serial ports, cameras:

       sudo usermod -aG docker,dialout,video,plugdev,i2c $USER   # then log out and in

## 3. Docker and NVIDIA's runtime (host)

JetPack 7.2.1 brings Docker and the NVIDIA Container Toolkit (`nvidia-jetpack`
installs `nvidia-container-toolkit`). Register NVIDIA's runtime with Docker,
so containers can reach the GPU with `--runtime nvidia --gpus all`:

    sudo nvidia-ctk runtime configure --runtime=docker
    sudo systemctl restart docker
    docker info | grep -i runtimes        # Runtimes: io.containerd.runc.v2 nvidia runc

which writes `/etc/docker/daemon.json`:

    {
        "runtimes": {
            "nvidia": {
                "args": [],
                "path": "nvidia-container-runtime"
            }
        }
    }

## 4. Device rules (host)

The driver board and the voice module, by product ID:

    sudo tee /etc/udev/rules.d/99-x3-serial.rules <<'EOF'
    SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="x3_board"
    SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7522", SYMLINK+="x3_voice"
    EOF

The HP60C camera, which its driver opens through USB directly, for any user
(Angstrong's rule, `romi_bot_ws/src/ascamera/scripts/angstrong-camera.rules`):

    echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="3482", ATTRS{idProduct}=="6723", MODE="0666"' | sudo tee /etc/udev/rules.d/99-angstrong-hp60c.rules

Then load the rules and apply them to the devices already plugged in
(`--action=add`: the default, `change`, does not make the new names):

    sudo udevadm control --reload-rules
    sudo udevadm trigger --action=add --subsystem-match=tty
    sudo udevadm trigger --action=add --subsystem-match=usb
    ls -l /dev/x3_board /dev/x3_voice     # -> ttyUSB0, ttyUSB1 (in some order)

## 5. Remote access (host)

SSH, with a key from the development machine:

    ssh-copy-id -i ~/.ssh/<key>.pub <user>@<jetson-address>

A desktop for windows from the container (RViz, `rqt_image_view`), TigerVNC
on display `:1` (`sudo apt install tigervnc-standalone-server`; `vncpasswd`
sets its password once):

    tigervncserver :1 -geometry 1920x1080 -localhost no    # on the Jetson, after each boot
    vncviewer <jetson-address>:1                            # from another computer

## 6. The code and the image

The repositories, in the Jetson user's home: this one (romi_bot), and
ros2_docker_env to build the image (or pull it, below):

    git clone <romi_bot remote> ~/romi_bot
    git clone <ros2_docker_env remote> ~/Documents/code_repos/docker_env/ros/ros2_docker_env

The image: ros2_docker_env's Jetson variant (ROS 2 Jazzy, CUDA 13.2, cuDNN
9.20, TensorRT 10.16, what the HP60C needs), built on the Jetson (about 43 GB):

    cd ~/Documents/code_repos/docker_env/ros/ros2_docker_env
    docker build --build-arg DOCKER_BUILD_ROS_DISTRO=jazzy --build-arg DOCKER_BUILD_VARIANT=jetson -t ros2_docker_env:jetson_jazzy .

or pulled from GitHub's registry and tagged:

    docker pull ghcr.io/winston-bowen/ros2_docker_env:jetson_jazzy_0.4.0
    docker tag ghcr.io/winston-bowen/ros2_docker_env:jetson_jazzy_0.4.0 ros2_docker_env:jetson_jazzy

## 7. The robot's container

With the GPU, every USB serial port (major 188, under the Jetson's `/dev`, so
`/dev/x3_board` and replugged adapters reach it), the camera (USB major 189,
video major 81), the VNC desktop, and the code:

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

Inside it (`docker exec -it x3_ros bash`), build the workspace:

    cd ~/romi_bot/romi_bot_ws && colcon build --symlink-install && source install/setup.bash

Checks:

    ls -l /dev/x3_board /dev/x3_voice
    nvcc --version                         # CUDA 13.2
    dpkg -l tensorrt | tail -1             # 10.16.2.10

## 8. The driver board's firmware

The firmware is embedded_robotics, built on the development machine (its
README: the firmware presets build the bootloader, the firmware and
`embedded_robotics_full.bin`).

- **Once per board, with a J-Link** (SWD, the board's debug header): the
  root, the bootloader and the firmware together. OpenOCD in a throwaway
  container on the Jetson:

      openocd -f interface/jlink.cfg -c "transport select swd" -f target/stm32f1x.cfg \
        -c init -c "reset halt" -c "stm32f1x mass_erase 0" \
        -c "flash write_image embedded_robotics_full.bin 0x08000000" -c "reset run" -c shutdown

- **From then on over USB**, with the robot's launch stopped (one program at a
  time on the port), in the container, with `flash_over_serial.py` from the
  BSP's `bootloader/tools`:

      python3 flash_over_serial.py /dev/x3_board embedded_robotics.bin
      python3 flash_over_serial.py /dev/x3_board --bootloader bsp_bootloader_a.bin bsp_bootloader_b.bin

  (the bootloader's README in the BSP has the rest: the root, recovery).

Check it from the container: the board's CLI, `info` (its build, reset cause
and bootloader), `battery`, `buzzer 500`, and `battery test 20` (twenty
seconds of the low-battery alarm: two beeps every ten seconds, and
`/battery/low` with the robot's launch running, which the voice module
speaks).

## 9. The voice module

Its switch on the STC serial side (step 1). Check it without ROS, in the
container:

    ros2 run rosmaster_x3_plus_firmware voice_phrase_map.py --say 0x58      # "I am ready" on the first robot's module
    ros2 run rosmaster_x3_plus_firmware voice_phrase_map.py --listen 30     # say "Hi Yahboom": AA 55 03 00 FB

or on the Jetson itself, without the container (standard library only):
`python3 voice_phrase_map.py --say 0x58`. Its phrases differ between
firmwares: map them with `voice_phrase_map.py` (it plays each ID and saves
what you hear).

"Battery low" is not one of its factory phrases: add it to its firmware as
phrase 0x8B (the README's "Voice alerts").

## 10. Running the robot

    ros2 launch romi_bot_bringup real_robot.launch.py robot:=rosmaster_x3_plus network_interface:=wlP1p1s0

with `battery_cells:=3` for a 3S pack, `voice:=false` without the voice
module. The README's "The real X3 Plus" has the rest.
