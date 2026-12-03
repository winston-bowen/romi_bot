#!/usr/bin/env python3
"""Delivery mission supervisor for the delivery app.

Runs deliveries with nav2's navigate_to_pose action and reports the mission state the app shows,
as JSON on /supervision/event (std_msgs/String). Takes the operator's commands, as JSON on
/supervision/operator_command: start_mission, retry_goal, alt_destination (with a destination)
and abort_mission. The robot, not the app, is the source of truth for the state.

States: idle, navigation, autonomous_recovery, waiting_for_intervention, assisted_recovery,
cancellation, delivered. While waiting for the operator, the state also carries what the camera
saw when the robot got stuck (snapshot: a JPEG in base64).
"""
import base64
import json
import math
import signal
import time

import cv2
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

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
ACTIVE_STATES = ("navigation", "autonomous_recovery", "assisted_recovery", "waiting_for_intervention")
STARTABLE_STATES = ("idle", "delivered", "cancellation")


class DeliverySupervisor(Node):
    def __init__(self):
        super().__init__("delivery_supervisor")
        self.declare_parameter("places_file", "")
        self.declare_parameter("frame_id", "map")
        # seconds nav2 may keep recovering without the robot getting closer before the operator is asked
        self.declare_parameter("no_progress_timeout", 60.0)
        # the camera whose frame goes to the operator with an alert: the stereo camera's left eye
        self.declare_parameter("camera_topic", "/camera1/image_raw")
        places_file = self.get_parameter("places_file").value
        self.frame_id = self.get_parameter("frame_id").value
        with open(places_file) as places_yaml:
            config = yaml.safe_load(places_yaml)
        self.places = config["places"]

        self.state = {
            "robot_id": config.get("robot_id", "Rob"),
            "state": "idle",
            "mission_status": "Waiting for a delivery",
            "location": "unknown",
            "destination": None,
            "failure_reason": None,
            "snapshot": None,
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
        # the camera's frame from when the robot got stuck on the current goal, for the operator's alert
        self.stuck_snapshot = None

        self.navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        # transient local, so a bridge that starts later still gets the latest state
        self.event_pub = self.create_publisher(
            String, "/supervision/event", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/supervision/operator_command", self.on_command, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, 10)
        # a heartbeat, so the app sees the robot is alive even when nothing changes
        self.create_timer(1.0, self.publish_event)
        self.publish_event()
        self.get_logger().info(f"Delivery supervisor ready with places: {', '.join(self.places)}")

    # --- reporting ---

    def update(self, **changes):
        self.state.update(changes)
        self.state["alt_destinations"] = [name for name in self.places if name != self.state["destination"]]
        if self.state["state"] != "waiting_for_intervention":
            self.state["snapshot"] = None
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
                self.update(destination=destination, failure_reason=None, last_ack=f"Starting delivery to {destination}")
                self.send_goal("navigation", f"Delivering to {destination}")
        elif action == "retry_goal":
            if state != "waiting_for_intervention":
                self.reject(action, f"robot is in {state}")
            else:
                self.update(failure_reason=None, last_ack=f"Retrying delivery to {self.state['destination']}")
                self.send_goal("assisted_recovery", f"Retrying delivery to {self.state['destination']}")
        elif action == "alt_destination":
            if state != "waiting_for_intervention":
                self.reject(action, f"robot is in {state}")
            elif destination not in self.places:
                self.reject(action, f"unknown destination {destination!r}")
            else:
                self.update(destination=destination, failure_reason=None, last_ack=f"Rerouting to {destination}")
                self.send_goal("assisted_recovery", f"Rerouting to {destination}")
        elif action == "abort_mission":
            if state not in ACTIVE_STATES:
                self.reject(action, f"no mission is active (robot is in {state})")
            else:
                self.goal_number += 1  # results of the cancelled goal no longer change the state
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                    self.goal_handle = None
                self.update(state="cancellation", mission_status="Mission aborted, robot stopped",
                            failure_reason=None, last_ack="Mission aborted")
        else:
            self.reject(action, "unknown command")

    def reject(self, action, reason):
        self.update(last_ack=f"Rejected {action}: {reason}")

    # --- navigation ---

    def send_goal(self, state, mission_status):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.goal_number += 1
        number = self.goal_number
        self.recoveries_seen = 0
        self.distance_at_recovery = None
        self.best_distance = None
        self.progress_time = self.seconds_now()
        self.recoveries_at_progress = 0
        self.goal_status = mission_status
        self.stuck_snapshot = None
        self.update(state=state, mission_status=mission_status)

        if not self.navigate.wait_for_server(timeout_sec=2.0):
            self.fail(number, "navigation is not running")
            return
        place = self.places[self.state["destination"]]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(place["x"])
        goal.pose.pose.position.y = float(place["y"])
        goal.pose.pose.orientation.z = math.sin(float(place.get("yaw", 0.0)) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(place.get("yaw", 0.0)) / 2.0)
        future = self.navigate.send_goal_async(goal, feedback_callback=lambda msg: self.on_feedback(number, msg))
        future.add_done_callback(lambda done: self.on_goal_response(number, done))

    def on_goal_response(self, number, future):
        handle = future.result()
        if number != self.goal_number:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.fail(number, "navigation rejected the goal")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda done: self.on_result(number, done))

    def on_feedback(self, number, msg):
        if number != self.goal_number:
            return
        feedback = msg.feedback
        distance = feedback.distance_remaining
        destination = self.state["destination"]
        if feedback.number_of_recoveries > self.recoveries_seen:
            # a recovery starts: the camera still faces what stopped the robot, before nav2's recoveries turn it
            if self.state["state"] == "navigation" or self.recoveries_seen == 0:
                self.take_snapshot()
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
                self.update(state="navigation", mission_status=f"Delivering to {destination}")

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
            self.goal_number += 1  # the cancelled goal's result no longer changes the state
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.fail(self.goal_number, f"no progress toward {destination} for {no_progress_timeout:.0f} s")

    def on_result(self, number, future):
        if number != self.goal_number:
            return
        self.goal_handle = None
        response = future.result()
        destination = self.state["destination"]
        if response.status == GoalStatus.STATUS_SUCCEEDED:
            self.update(state="delivered", mission_status=f"Delivered to {destination}", failure_reason=None)
        elif response.status == GoalStatus.STATUS_ABORTED:
            code = response.result.error_code
            reason = ERROR_TEXT.get(code, "navigation failed")
            if response.result.error_msg:
                reason += f" ({response.result.error_msg})"
            self.fail(number, f"{reason} [error {code}]" if code else reason)
        elif response.status == GoalStatus.STATUS_CANCELED:
            self.update(state="cancellation", mission_status="Navigation was cancelled outside the app",
                        failure_reason=None)

    def seconds_now(self):
        # ROS time: Gazebo's clock in simulation, so the limits scale when the simulation runs faster
        return self.get_clock().now().nanoseconds / 1e9

    def fail(self, number, reason):
        if number != self.goal_number:
            return
        self.goal_handle = None
        self.update(state="waiting_for_intervention",
                    mission_status=f"Stuck on the way to {self.state['destination']}",
                    failure_reason=f"Autonomous recovery failed: {reason}",
                    snapshot=self.stuck_snapshot)
        if self.stuck_snapshot is None:  # it failed without recovering first: what the camera sees now
            self.take_snapshot()

    # --- camera ---

    def take_snapshot(self):
        """The camera's next frame, as a JPEG in base64, kept for the operator's alert and shown with it when the
        robot is waiting for the operator; none if no frame comes in 3 s."""
        self.stop_snapshot()
        number = self.goal_number

        def on_image(msg):
            if self.snapshot_subscription is None:  # a frame came already, or the wait ended
                return
            self.stop_snapshot()
            if number != self.goal_number:
                return
            image = self.cv_bridge.imgmsg_to_cv2(msg, "bgr8")
            encoded, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not encoded:
                return
            self.stuck_snapshot = base64.b64encode(jpeg.tobytes()).decode("ascii")
            if self.state["state"] == "waiting_for_intervention":
                self.update(snapshot=self.stuck_snapshot)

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
