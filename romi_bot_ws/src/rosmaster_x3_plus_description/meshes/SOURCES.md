# ROSMASTER X3 Plus geometry

The meshes use metres and Z up. Positive X points forward, toward the arm.

| Hardware | Geometry in the robot description | Source |
| --- | --- | --- |
| Chassis, decks, mecanum wheels and arm | Yahboom's meshes from `yahboomcar_X3plus.urdf` (ROS 1 `yahboomcar_description`), simplified by vertex clustering at 1.5 mm. The stock camera mast, with its tilted bracket, is cut out of the base mesh. The wheels and the chassis below the middle deck are split off into `chassis.stl` and shown black, as on this robot. Yahboom publishes these files with no licence. | Yahboom's X3 Plus ROS 1 code |
| Nuwa-HP60C depth camera | Box body with the rear heatsink fins: 90 × 19 mm face, 25 mm deep, 56.2 g. It replaces the stock mono camera on the wrist bracket. Its bracket's size and the camera's height above the wrist are estimated from photos. | [Yahboom HP60C page and drawing](https://www.yahboom.store/products/hp60c) |
| RPLIDAR A1 | romi_bot_description's A1 mesh. It stands on the middle deck under the arm's turret, where Yahboom's lidar goes, with its motor toward the back. | See romi_bot_description's `meshes/SOURCES.md` |
| Yahboom ROS driver board V4.0 | Box, 85 × 56 mm, on the middle deck in front of the Jetson. The component height is estimated. | [Yahboom board size drawing](https://www.yahboom.store/products/ros-driver-board) |
| Waveshare JETSON-ORIN-CASE-A with the Jetson Orin Nano Super | Box, 112 × 95 × 52 mm, estimated from photos: Waveshare doesn't list the case's size. Its antenna plate faces backward. | [Amazon B0CG38BS5S](https://www.amazon.com/dp/B0CG38BS5S) |
| Two Wi-Fi antennas | 195 mm rods angled up and outward from the case's back plate. Their length and angles are estimated from photos. | Photos |
| Zeee 4S 9000 mAh 100C battery | Box, 166 × 49.5 × 41 mm, lengthwise on the chassis floor with its orange strap. | [Amazon B09NKCKWV3](https://www.amazon.com/dp/B09NKCKWV3) |
| Two 5-LED RGB bars (YB-MNL01-RGB, WS2812) | 142 × 11 mm black PCBs with five LEDs. One is across the front bumper. The second is assumed to be across the back. | [Yahboom RGB bar drawing](https://www.yahboom.store/products/rgb-bar) |
| 14-LED RGB strip (WS2812) | 96 × 10 mm strip along the top deck's back edge. | [Yahboom RGB bar drawing](https://www.yahboom.store/products/rgb-bar) |

## Assumptions

The base's mass and inertia are still Yahboom's (1.08 kg). They don't include the battery, the Jetson or the camera.

In the simulation the arm is rigid, in the pose it rests in on the robot: shoulder 1.2, elbow −1.0 and wrist −1.4 rad. In that pose the gripper and the camera face forward and slightly up.
