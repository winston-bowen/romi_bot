# Delivery app demo

The operator's page for the delivery robot. From a phone or a browser it
starts deliveries, shows what the robot is doing, and alerts the operator when
the robot is stuck, so they can retry, send it somewhere else, or abort.

    index.html (page) <-> bridge.py <-> ROS topics <-> supervisor <-> nav2

- `index.html` is the page.
- `bridge.py` serves the page and its WebSocket on port 8765, and relays
  between the page and ROS (`/supervision/event`,
  `/supervision/operator_command`).
- The supervisor, in `romi_bot_ws/src/romi_bot_supervision`, sends the
  deliveries to nav2 and decides the robot's state.
- `place_block.py` puts a wall or a box in the simulation, to block the robot.

The `romi_bot_supervision` package installs `bridge.py` and `index.html` and
launches them with the supervisor, so rebuild after editing them.

## Run it end to end in simulation

Build in `romi_bot_ws`, and again after any change:

    colcon build
    source install/setup.bash

The bridge needs Python's `websockets` module. The dev container has it;
elsewhere, run `sudo apt install python3-websockets`.

Start these in two terminals, each with `install/setup.bash` sourced:

    # 1. Gazebo, localization and RViz, then nav2 30 s in
    ros2 launch romi_bot_bringup simulation_and_navigation.launch.py cameras:=false

    # 2. the supervisor and the page, with 411 as the access token
    ros2 launch romi_bot_supervision supervision.launch.py token:=411

`cameras:=false` leaves out the robot's two cameras, which the demo does not
use. On this laptop's integrated graphics, rendering them holds the simulation
to about a third of real time with Gazebo's window open; without them it runs
at real time. To go a little faster, add `gui:=false real_time_factor:=3`: no
Gazebo window, and about 1.35 times real time here.

Once nav2 is up, about 40 s in, open http://localhost:8765/?token=411, press
**Connect**, pick a destination and press **Start Delivery**. The robot's
state goes from `navigation` to `delivered` on the Romi. For simulated parcel handling, pass
`robot:=rosmaster_x3_plus` to both launches. The X3 Plus collects the parcel at Delivery Hub and
reports delivery after placing it at the selected destination.

From a phone on the same Wi-Fi, use this computer's address instead of
`localhost` (`hostname -I` lists it), for example
http://10.0.0.73:8765/?token=411.

## Block the robot to see the alert

Start a delivery to 1st Ave and, while the robot is on its way, close off
the bedroom side of the house, where 1st Ave is. From this folder, with
`install/setup.bash` sourced:

    ./place_block.py location="Bedroom passage"

That puts a 3.4 m wall across the passage. Once the robot sees it, nav2
finds no path, tries its recoveries (`autonomous_recovery`) and gives up,
about 26 s after the wall went up in testing. The page then alerts
(`waiting_for_intervention`, "no path to the destination could be found") and
the phone vibrates. The operator can then:

- **Retry Goal**: try the same destination again.
- **Use Alt Dest**: go to the place picked in the list next to it.
- **Abort Mission**: cancel the delivery; the robot stops.

Take the wall away with `./place_block.py location="Bedroom passage" remove=true`.
`location=` also takes a place of the app (a 1 m box on it) or `x,y`, with
`size=` (`1.0`, or `3.4x0.3`) and `yaw=` in radians.

**Export CSV Log** saves every event with the operator's response times.

Stop each launch with Ctrl-C.

## The token

Any text works as the token, `411` included, as long as the page is opened
with the same `?token=`. Without it, or with a wrong one, the page shows
"Disconnected (wrong or missing access token)". Setting
`SUPERVISION_TOKEN=411` in the environment works the same as `token:=411`.
With neither, anyone on the network can command the robot.

Over plain http the token is not encrypted: it keeps other people on the
network from commanding the robot, but not someone capturing the traffic.

## Settings

- The places the app can deliver to are in
  `romi_bot_ws/src/romi_bot_supervision/config/places_small_house.yaml`: a
  name with `x`, `y` and `yaw` on the map for each. For another map, add
  `places_<map>.yaml` there and launch with `map_name:=<map>`, or point
  `places_file:=` at any file.
- `port:=` changes the port (default 8765).
- If the robot keeps recovering without getting any closer to the destination,
  the supervisor stops it and alerts the operator after
  `no_progress_timeout` seconds (60 by default). nav2 does not always give up
  by itself: it can clear an obstacle from its costmap, plan through it, and
  see it again. It can be changed while running:
  `ros2 param set /delivery_supervisor no_progress_timeout 30`.
- `real_time_factor:=` on `simulation_and_navigation.launch.py` asks Gazebo
  to run that many times faster than real time, as far as the computer keeps
  up. Here it tops out at about 1.35, with `cameras:=false gui:=false`:
  Gazebo's physics then takes a whole CPU core.
