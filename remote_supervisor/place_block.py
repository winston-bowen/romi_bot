#!/usr/bin/env python3
"""Puts a box in the running Gazebo simulation to block a passage or a place, or takes it away again.

    ./place_block.py location="Bedroom passage"            walls across a passage, closing off part of the house
    ./place_block.py location="1234 Main St"               a box on a place of the delivery app
    ./place_block.py location=7.0,-3.0                     a box at x,y on the map
    ./place_block.py location="Bedroom passage" remove=true   take it away again
    options: size=<side> or size=<length>x<width> in metres (default 1.0), yaw=<radians>,
             map_name=<map> (default small_house)
"""
import re
import subprocess
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

# walls that close off part of a map's house: centre on the map, yaw, and size (length x width, metres)
PASSAGES = {
    "small_house": {
        # the 3 m opening between the middle of the house and its west side (the bedroom, 1st Ave); straight, so
        # the lidar marks it solid (angled walls leave holes in the costmap that plans slip through)
        "Bedroom passage": [{"x": -2.5, "y": -0.9, "yaw": 0.0, "size": "0.3x3.4"}],
    },
}

BOX_SDF = """<sdf version="1.6"><model name="block"><static>true</static><link name="link">
<collision name="collision"><geometry><box><size>{length} {width} 1.0</size></box></geometry></collision>
<visual name="visual"><geometry><box><size>{length} {width} 1.0</size></box></geometry>
<material><ambient>1 0.4 0 1</ambient><diffuse>1 0.4 0 1</diffuse></material></visual>
</link></model></sdf>"""


def main():
    options = dict(argument.split("=", 1) for argument in sys.argv[1:] if "=" in argument)
    location = options.get("location")
    if not location:
        sys.exit(__doc__)
    map_name = options.get("map_name", "small_house")
    passages = PASSAGES.get(map_name, {})
    with open(f"{get_package_share_directory('romi_bot_supervision')}/config/places_{map_name}.yaml") as places_yaml:
        places = yaml.safe_load(places_yaml)["places"]
    if location in passages:
        boxes = passages[location]
    elif location in places:
        boxes = [places[location]]
    else:
        try:
            x, y = (float(value) for value in location.split(","))
        except ValueError:
            sys.exit(f"{location!r} is none of the passages ({', '.join(passages)}), "
                     f"the places ({', '.join(places)}), or x,y")
        boxes = [{"x": x, "y": y}]
    remove = options.get("remove", "false").lower() in ("true", "1", "yes")
    # one name per location, so the same location removes its boxes again
    name = "block_" + re.sub(r"\W+", "_", location).strip("_")

    for index, box in enumerate(boxes):
        box_name = name if len(boxes) == 1 else f"{name}_{index + 1}"
        x, y = float(box["x"]), float(box["y"])
        # a passage's walls keep their own size and yaw unless they are given; a place gets a 1 m box
        sides = [float(side) for side in options.get("size", box.get("size", "1.0")).split("x")]
        length, width = sides[0], sides[-1]
        yaw = float(options.get("yaw", box.get("yaw", 0.0)))
        if remove:
            command = ["ros2", "run", "ros_gz_sim", "remove", "--ros-args", "-p", f"entity_name:={box_name}"]
            done = f"{box_name} removed from {location}"
        else:
            command = ["ros2", "run", "ros_gz_sim", "create", "-name", box_name,
                       "-string", BOX_SDF.format(length=length, width=width),
                       "-x", str(x), "-y", str(y), "-z", "0.5", "-Y", str(yaw)]
            done = f"{box_name} ({length:g} x {width:g} m) placed at {location} (x {x:g}, y {y:g})"
        result = subprocess.run(command, capture_output=True, text=True, timeout=60)
        if result.returncode != 0:
            sys.exit(f"Gazebo did not take {box_name}:\n{result.stdout}{result.stderr}")
        print(done)


if __name__ == "__main__":
    main()
