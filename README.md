# romi_bot
Differential drive land rover

ROS 2 Jazzy workspace in `romi_bot_ws`; its packages go in `romi_bot_ws/src`.

## Building

From `romi_bot_ws`, and again after any change:

    colcon build
    source install/setup.bash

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
