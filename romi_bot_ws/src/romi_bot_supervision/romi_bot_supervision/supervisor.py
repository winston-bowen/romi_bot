#!/usr/bin/env python3
"""Delivery mission supervisor for the delivery app.

Runs deliveries with nav2's navigate_to_pose action and reports the mission state the app shows,
as JSON on /supervision/event (std_msgs/String). Takes the operator's commands, as JSON on
/supervision/operator_command: start_mission, retry_goal, alt_destination (with a destination)
and abort_mission. The robot, not the app, is the source of truth for the state.

States: idle, navigation, autonomous_recovery, waiting_for_intervention, assisted_recovery,
cancellation, delivered. While waiting for the operator, the state also carries what the camera
saw when the robot got stuck and after each of nav2's recovery moves (snapshots: captions and JPEGs
in base64), and a map of where it got stuck (situation_map: a PNG in base64).
"""
import base64
import json
import math
import signal
import time

import cv2
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from romi_bot_supervision.situation_map import draw_situation_map

# nav2 error codes (FollowPath 1xx, ComputePathToPose 2xx) in words for the operator
ERROR_TEXT = {
    100: "the controller failed",
    101: "the requested controller does not exist",
    102: "the robot's position could not be transformed",
    103: "the path to follow was invalid",
    104: "the controller ran out of patience",
    105: "the robot stopped making progress",
    106: "no safe velocity command could be found",
    107: "the controller timed out",
    200: "the planner failed",
    201: "the requested planner does not exist",
    202: "the robot's position could not be transformed",
    203: "the robot is outside the map",
    204: "the destination is outside the map",
    205: "the robot's position is blocked",
    206: "the destination is blocked",
    207: "planning timed out",
    208: "no path to the destination could be found",
}

# the robot has to get this much closer (metres) to count as progress: in distance_remaining after a recovery,
# before it counts as navigating normally again, and in a straight line for the limit of no_progress_timeout
PROGRESS_AFTER_RECOVERY = 0.3
ACTIVE_STATES = ("preparing_parcel", "picking_parcel", "placing_parcel", "navigation", "autonomous_recovery", "assisted_recovery", "waiting_for_intervention")
STARTABLE_STATES = ("idle", "delivered", "cancellation")
# nav2's recoveries that move the robot, as its behavior tree names them; the camera sees something else after each
RECOVERY_MOVES = ("Spin", "BackUp")
MAX_SNAPSHOTS = 5
PARCEL_STEPS = {
    "prepare": ("/parcel/prepare", "preparing_parcel", "Preparing a parcel at the Delivery Hub"),
    "pick": ("/pick_parcel", "picking_parcel", "Picking up the parcel"),
    "place": ("/place_parcel", "placing_parcel", "Placing the parcel at the destination"),
}


def yaw_of(orientation):
    return 2.0 * math.atan2(orientation.z, orientation.w)  # the robot only turns about z


class DeliverySupervisor(Node):
    def __init__(self):
        super().__init__("delivery_supervisor")
        self.declare_parameter("places_file", "")
        self.declare_parameter("frame_id", "map")
        # seconds nav2 may keep recovering without the robot getting closer before the operator is asked
        self.declare_parameter("no_progress_timeout", 60.0)
        # the camera whose frame goes to the operator with an alert: the stereo camera's left eye
        self.declare_parameter("camera_topic", "/camera1/image_raw")
        self.declare_parameter("scan_topic", "/scan")
        places_file = self.get_parameter("places_file").value
        self.parcel_delivery = self.declare_parameter("parcel_delivery", False).value
        self.hub = self.declare_parameter("pickup_location", "Delivery Hub").value
        self.phase = "to_destination"
        self.carrying = False
        self.abort_requested = False
        self.navigation_pending = False
        self.pending_failure = None
        self.parcel_future = None
        self.parcel_clients = {
            phase: self.create_client(Trigger, spec[0]) for phase, spec in PARCEL_STEPS.items()
        } if self.parcel_delivery else {}
        self.frame_id = self.get_parameter("frame_id").value
        with open(places_file) as places_yaml:
            config = yaml.safe_load(places_yaml)
        self.places = config["places"]
        if self.parcel_delivery and self.hub not in self.places:
            raise ValueError(f"Pickup location {self.hub!r} is missing from {places_file}")

        self.state = {
            "robot_id": config.get("robot_id", "Rob"),
            "state": "idle",
            "mission_status": "Waiting for a delivery",
            "location": "unknown",
            "destination": None,
            "failure_reason": None,
            "snapshots": [],
            "situation_map": None,
            "destinations": list(self.places),
            "alt_destinations": list(self.places),
            "last_ack": "Ready",
            "updated_at": time.time(),
        }

        self.goal_handle = None
        # each goal gets a number, so results and feedback of a goal that was replaced are ignored
        self.goal_number = 0
        self.recoveries_seen = 0
        self.distance_at_recovery = None
        # the closest the robot has come to the destination, when, and nav2's recovery count then
        self.best_distance = None
        self.progress_time = 0.0
        self.recoveries_at_progress = 0
        # what the current goal is doing, without the recovery count (e.g. "Retrying delivery to X")
        self.goal_status = ""
        self.cv_bridge = CvBridge()
        self.snapshot_subscription = None
        self.snapshot_timeout = None
        # for the operator's alert, from when the robot got stuck on the current goal: the camera's frames, the first
        # from then and the others after recovery moves; nav2's path; and the robot's pose with the lidar's points
        self.stuck_snapshots = []
        self.stuck_path = None
        self.stuck_scan = None
        self.scan_subscription = None
        self.scan_timeout = None
        self.tf_listener = None
        self.map = None
        self.path = None  # nav2's latest for the current goal
        self.first_path = None  # its first to the current destination, kept over the operator's retries
        self.robot_pose = None  # x, y, yaw, from nav2's feedback
        self.first_snapshot_pose = None

        self.navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        # transient local, so a bridge that starts later still gets the latest state
        self.event_pub = self.create_publisher(
            String, "/supervision/event", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/supervision/operator_command", self.on_command, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Path, "/plan", self.on_path, 1)
        self.create_subscription(BehaviorTreeLog, "/behavior_tree_log", self.on_behavior_tree_log, 10)
        # a heartbeat, so the app sees the robot is alive even when nothing changes
        self.create_timer(1.0, self.publish_event)
        if self.parcel_delivery:
            self.create_timer(1.0, self.check_parcel_service)
        self.publish_event()
        self.get_logger().info(f"Delivery supervisor ready with places: {', '.join(self.places)}")

    # --- reporting ---

    def update(self, **changes):
        self.state.update(changes)
        self.state["alt_destinations"] = [name for name in self.places if name != self.state["destination"]]
        if self.state["state"] != "waiting_for_intervention":
            self.state["snapshots"] = []
            self.state["situation_map"] = None
        self.publish_event()

    def publish_event(self):
        self.state["updated_at"] = time.time()
        self.event_pub.publish(String(data=json.dumps(self.state)))

    def on_pose(self, msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        name, distance = min(((name, math.hypot(place["x"] - x, place["y"] - y)) for name, place in self.places.items()),
                             key=lambda item: item[1])
        # coarse on purpose: the app is told when this changes, not on every small move
        self.state["location"] = f"At {name}" if distance < 0.5 else f"Near {name}"

    # --- operator commands ---

    def on_command(self, msg):
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError:
            self.update(last_ack="Rejected: command was not valid JSON")
            return
        action = command.get("action")
        destination = command.get("destination")
        state = self.state["state"]

        if action == "start_mission":
            if state not in STARTABLE_STATES:
                self.reject(action, f"robot is in {state}")
            elif destination not in self.places:
                self.reject(action, f"unknown destination {destination!r}")
            else:
                self.first_path = None
                self.update(destination=destination, failure_reason=None, last_ack=f"Starting delivery to {destination}")
                self.phase = "to_hub" if self.parcel_delivery and not self.carrying else "to_destination"
                self.run_phase()
        elif action == "retry_goal":
            if state != "waiting_for_intervention":
                self.reject(action, f"robot is in {state}")
            else:
                self.update(failure_reason=None, last_ack=f"Retrying delivery to {self.state['destination']}")
                self.run_phase(retry=True)
        elif action == "alt_destination":
            if state != "waiting_for_intervention":
                self.reject(action, f"robot is in {state}")
            elif destination not in self.places:
                self.reject(action, f"unknown destination {destination!r}")
            else:
                if self.phase == "place":
                    self.reject(action, "retry placement or abort before changing destination")
                    return
                self.first_path = None
                self.update(destination=destination, failure_reason=None, last_ack=f"Rerouting to {destination}")
                self.run_phase(retry=True)
        elif action == "abort_mission":
            if state not in ACTIVE_STATES:
                self.reject(action, f"no mission is active (robot is in {state})")
            else:
                self.abort_requested = True
                self.update(state="cancelling", mission_status="Stopping the mission",
                            last_ack="Abort requested")
                if self.navigation_pending:
                    if self.goal_handle is not None:
                        self.goal_handle.cancel_goal_async()
                elif self.parcel_future is not None:
                    self.update(mission_status="Aborting after the current parcel operation stops")
                else:
                    self.finish_abort()
        else:
            self.reject(action, "unknown command")

    def reject(self, action, reason):
        self.update(last_ack=f"Rejected {action}: {reason}")

    def finish_abort(self):
        self.abort_requested = False
        self.goal_number += 1
        status = "Mission aborted"
        if self.carrying:
            status += ", holding the parcel for the next delivery"
        self.update(state="cancellation", mission_status=status, failure_reason=None, last_ack=status)

    def navigation_target(self):
        return self.hub if self.phase == "to_hub" else self.state["destination"]

    def run_phase(self, retry=False):
        if self.phase not in PARCEL_STEPS:
            target = self.navigation_target()
            status = f"Going to {target} for pickup" if self.phase == "to_hub" else f"Delivering to {target}"
            self.send_goal("assisted_recovery" if retry else "navigation", status)
            return

        name, state, description = PARCEL_STEPS[self.phase]
        self.forget_stuck()
        self.update(state=state, mission_status=description, failure_reason=None)
        client = self.parcel_clients[self.phase]
        if not client.service_is_ready():
            self.parcel_failed(f"{name} service is unavailable")
            return
        self.parcel_future = client.call_async(Trigger.Request())
        self.parcel_future.add_done_callback(self.on_parcel_result)

    def check_parcel_service(self):
        # A Trigger cannot be cancelled. Wait for its result before driving or accepting
        # another mission. Detect a lost server, whose original reply can never arrive.
        if self.parcel_future is not None and not self.parcel_clients[self.phase].service_is_ready():
            future, self.parcel_future = self.parcel_future, None
            future.cancel()
            self.parcel_failed("parcel service disconnected; check the gripper and retry this step")

    def parcel_failed(self, reason):
        self.abort_requested = False
        self.update(state="waiting_for_intervention", mission_status=PARCEL_STEPS[self.phase][2] + " failed",
                    failure_reason=reason, snapshots=[], situation_map=None)

    def on_parcel_result(self, future):
        if future is not self.parcel_future:
            return
        self.parcel_future = None
        try:
            response = future.result()
        except Exception as error:
            self.parcel_failed(str(error))
            return
        if not response.success:
            self.parcel_failed(response.message)
            return
        if self.phase == "pick":
            self.carrying = True
        elif self.phase == "place":
            self.carrying = False
        if self.abort_requested:
            self.finish_abort()
        elif self.phase == "place":
            self.delivered()
        else:
            self.phase = {"prepare": "pick", "pick": "to_destination"}[self.phase]
            self.first_path = None
            self.run_phase()

    def delivered(self):
        self.update(state="delivered", mission_status=f"Delivered to {self.state['destination']}",
                    failure_reason=None)

    # --- navigation ---

    def send_goal(self, state, mission_status):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.goal_number += 1
        number = self.goal_number
        self.pending_failure = None
        self.recoveries_seen = 0
        self.distance_at_recovery = None
        self.best_distance = None
        self.progress_time = self.seconds_now()
        self.recoveries_at_progress = 0
        self.goal_status = mission_status
        self.path = None
        self.robot_pose = None
        self.forget_stuck()
        self.update(state=state, mission_status=mission_status)

        if not self.navigate.wait_for_server(timeout_sec=2.0):
            self.fail(number, "navigation is not running")
            return
        place = self.places[self.navigation_target()]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(place["x"])
        goal.pose.pose.position.y = float(place["y"])
        goal.pose.pose.orientation.z = math.sin(float(place.get("yaw", 0.0)) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(place.get("yaw", 0.0)) / 2.0)
        self.navigation_pending = True
        future = self.navigate.send_goal_async(goal, feedback_callback=lambda msg: self.on_feedback(number, msg))
        future.add_done_callback(lambda done: self.on_goal_response(number, done))

    def on_goal_response(self, number, future):
        handle = future.result()
        if number != self.goal_number:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.navigation_pending = False
            if self.abort_requested:
                self.finish_abort()
                return
            self.fail(number, "navigation rejected the goal")
            return
        self.goal_handle = handle
        if self.abort_requested:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda done: self.on_result(number, done))

    def on_feedback(self, number, msg):
        if number != self.goal_number or self.abort_requested or self.pending_failure:
            return
        feedback = msg.feedback
        distance = feedback.distance_remaining
        pose = feedback.current_pose.pose
        self.robot_pose = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
        destination = self.navigation_target()
        if feedback.number_of_recoveries > self.recoveries_seen:
            # a recovery starts: the camera still faces what stopped the robot, before nav2's recoveries turn it
            if self.state["state"] == "navigation" or self.recoveries_seen == 0:
                self.record_stuck()
            self.recoveries_seen = feedback.number_of_recoveries
            self.distance_at_recovery = distance if distance > 0.0 else None
            if self.state["state"] == "assisted_recovery":
                # the operator's retry or reroute stays in effect until the robot makes progress or gives up,
                # even while nav2 runs its own recoveries (it counts clearing a costmap as one, right away)
                self.update(mission_status=f"{self.goal_status} (robot recovering, recovery {self.recoveries_seen})")
            else:
                self.update(state="autonomous_recovery",
                            mission_status=f"Recovering on the way to {destination} (recovery {self.recoveries_seen})")
        elif self.state["state"] in ("autonomous_recovery", "assisted_recovery") and distance > 0.0:
            if self.distance_at_recovery is None:
                self.distance_at_recovery = distance
            elif distance < self.distance_at_recovery - PROGRESS_AFTER_RECOVERY:
                self.update(state="navigation", mission_status=self.goal_status)

        # nav2 keeps recovering for as long as clearing a costmap lets it plan again, which is forever when an
        # obstacle only the lidar sees blocks the destination; measured in a straight line, because the remaining
        # path length drops whenever a clear lets a plan through the obstacle again
        no_progress_timeout = self.get_parameter("no_progress_timeout").value
        position = feedback.current_pose.pose.position
        place = self.places[destination]
        straight_distance = math.hypot(float(place["x"]) - position.x, float(place["y"]) - position.y)
        if self.best_distance is None or straight_distance < self.best_distance - PROGRESS_AFTER_RECOVERY:
            self.best_distance = straight_distance
            self.progress_time = self.seconds_now()
            self.recoveries_at_progress = self.recoveries_seen
        elif (self.recoveries_seen > self.recoveries_at_progress
              and self.seconds_now() - self.progress_time > no_progress_timeout):
            self.pending_failure = f"no progress toward {destination} for {no_progress_timeout:.0f} s"
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()

    def on_result(self, number, future):
        if number != self.goal_number:
            return
        self.goal_handle = None
        self.navigation_pending = False
        response = future.result()
        if self.abort_requested:
            self.finish_abort()
        elif self.pending_failure:
            self.fail(number, self.pending_failure)
        elif response.status == GoalStatus.STATUS_SUCCEEDED:
            if self.phase == "to_hub":
                self.phase = "prepare"
                self.run_phase()
            elif self.parcel_delivery:
                self.phase = "place"
                self.run_phase()
            else:
                self.delivered()
        elif response.status == GoalStatus.STATUS_ABORTED:
            code = response.result.error_code
            reason = ERROR_TEXT.get(code, "navigation failed")
            if response.result.error_msg:
                reason += f" ({response.result.error_msg})"
            self.fail(number, f"{reason} [error {code}]" if code else reason)
        else:
            self.fail(number, "navigation ended before reaching the goal")

    def seconds_now(self):
        # ROS time: Gazebo's clock in simulation, so the limits scale when the simulation runs faster
        return self.get_clock().now().nanoseconds / 1e9

    def fail(self, number, reason):
        if number != self.goal_number:
            return
        self.goal_handle = None
        self.update(state="waiting_for_intervention",
                    mission_status=f"Stuck on the way to {self.navigation_target()}",
                    failure_reason=f"Autonomous recovery failed: {reason}",
                    snapshots=list(self.stuck_snapshots),
                    situation_map=self.situation_map())
        if not self.stuck_snapshots and self.stuck_scan is None:  # it failed without recovering first: what it sees now
            self.record_stuck()

    # --- what the operator sees with an alert ---

    def on_map(self, msg):
        self.map = msg

    def on_path(self, msg):
        self.path = np.array([[pose.pose.position.x, pose.pose.position.y] for pose in msg.poses]).reshape(-1, 2)
        if self.first_path is None:
            self.first_path = self.path

    def on_behavior_tree_log(self, msg):
        if self.state["state"] not in ("autonomous_recovery", "assisted_recovery") or not self.stuck_snapshots:
            return
        for change in msg.event_log:
            if (change.node_name in RECOVERY_MOVES and change.current_status == "SUCCESS"
                    and len(self.stuck_snapshots) < MAX_SNAPSHOTS):
                self.take_snapshot()

    def forget_stuck(self):
        self.stop_snapshot()
        self.stop_scan()
        self.stuck_snapshots = []
        self.stuck_path = None
        self.stuck_scan = None
        self.first_snapshot_pose = None

    def record_stuck(self):
        self.forget_stuck()
        self.stuck_path = self.path
        self.take_snapshot()
        self.take_scan()

    def take_scan(self):
        """The robot's pose and the lidar's points in the map, for the operator's map; none if they don't come in 3 s."""
        # only while it is needed: the transforms come at a high rate
        buffer = Buffer()
        self.tf_listener = TransformListener(buffer, self)
        previous_scan = None

        def on_scan(msg):
            nonlocal previous_scan
            if self.scan_subscription is None:
                return
            # the transforms for a scan come just after it, so the one before is used
            scan, previous_scan = previous_scan, msg
            if scan is None:
                return
            time = Time.from_msg(scan.header.stamp)
            if not (buffer.can_transform(self.frame_id, scan.header.frame_id, time)
                    and buffer.can_transform(self.frame_id, "base_footprint", time)):
                return
            lidar = buffer.lookup_transform(self.frame_id, scan.header.frame_id, time).transform
            robot = buffer.lookup_transform(self.frame_id, "base_footprint", time).transform
            self.stop_scan()
            ranges = np.array(scan.ranges)
            angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw_of(lidar.rotation)
            seen = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
            points = np.column_stack([lidar.translation.x + ranges[seen] * np.cos(angles[seen]),
                                      lidar.translation.y + ranges[seen] * np.sin(angles[seen])])
            self.stuck_scan = ((robot.translation.x, robot.translation.y, yaw_of(robot.rotation)), points)
            if self.state["state"] == "waiting_for_intervention":
                self.update(situation_map=self.situation_map())

        self.scan_subscription = self.create_subscription(
            LaserScan, self.get_parameter("scan_topic").value, on_scan, qos_profile_sensor_data)
        self.scan_timeout = self.create_timer(3.0, self.stop_scan)

    def stop_scan(self):
        if self.scan_subscription is not None:
            self.destroy_subscription(self.scan_subscription)
            self.scan_subscription = None
        if self.scan_timeout is not None:
            self.destroy_timer(self.scan_timeout)
            self.scan_timeout = None
        if self.tf_listener is not None:
            self.tf_listener.unregister()
            self.tf_listener = None

    def situation_map(self):
        if self.map is None or self.stuck_scan is None:
            return None
        robot, points = self.stuck_scan
        # with no path from before it got stuck, the one nav2 found while recovering
        no_path = np.empty((0, 2))
        path = next((path for path in (self.stuck_path, self.path) if path is not None), no_path)
        first_path = no_path if self.first_path is None else self.first_path
        place = self.places[self.navigation_target()]
        image = draw_situation_map(self.map, robot, points, first_path, path, (float(place["x"]), float(place["y"])))
        return None if image is None else self.encoded(".png", image)

    def encoded(self, extension, image, options=()):
        encoded, data = cv2.imencode(extension, image, list(options))
        return base64.b64encode(data.tobytes()).decode("ascii") if encoded else None

    def snapshot_caption(self):
        """How the robot stands compared with the first snapshot's pose."""
        if not self.stuck_snapshots:
            return "When it got stuck"
        if self.robot_pose is None or self.first_snapshot_pose is None:
            return "Later"
        x, y, yaw = self.robot_pose
        first_x, first_y, first_yaw = self.first_snapshot_pose
        turned = math.degrees(math.remainder(yaw - first_yaw, 2.0 * math.pi))
        moved = math.hypot(x - first_x, y - first_y)
        parts = []
        if abs(turned) >= 10.0:
            parts.append(f"turned {abs(turned):.0f}° {'left' if turned > 0.0 else 'right'}")
        if moved >= 0.1:
            parts.append(f"moved {moved:.1f} m")
        return ", ".join(parts).capitalize() or "Same place, later"

    def take_snapshot(self):
        """Adds the camera's next frame, as a JPEG in base64, to the ones for the operator's alert, and shows it when
        the robot is already waiting for the operator; none if no frame comes in 3 s."""
        self.stop_snapshot()
        number = self.goal_number

        def on_image(msg):
            if self.snapshot_subscription is None:  # a frame came already, or the wait ended
                return
            self.stop_snapshot()
            if number != self.goal_number:
                return
            image = self.cv_bridge.imgmsg_to_cv2(msg, "bgr8")
            jpeg = self.encoded(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if jpeg is None:
                return
            self.stuck_snapshots.append({"caption": self.snapshot_caption(), "jpeg": jpeg})
            if len(self.stuck_snapshots) == 1:
                self.first_snapshot_pose = self.robot_pose
            if self.state["state"] == "waiting_for_intervention":
                self.update(snapshots=list(self.stuck_snapshots))

        camera_topic = self.get_parameter("camera_topic").value
        # reliable from a reliable camera: a frame is hundreds of kilobytes, and best effort drops all of it
        # for one lost fragment
        reliable_if_available = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_AVAILABLE)
        self.snapshot_subscription = self.create_subscription(Image, camera_topic, on_image, reliable_if_available)
        self.snapshot_timeout = self.create_timer(3.0, self.stop_snapshot)

    def stop_snapshot(self):
        if self.snapshot_subscription is not None:
            self.destroy_subscription(self.snapshot_subscription)
            self.snapshot_subscription = None
        if self.snapshot_timeout is not None:
            self.destroy_timer(self.snapshot_timeout)
            self.snapshot_timeout = None


def main():
    rclpy.init()
    node = DeliverySupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C in a terminal reaches the node twice (from the terminal, then passed on by ros2 launch);
        # the second must not interrupt the cleanup
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
