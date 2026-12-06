#!/usr/bin/env python3
"""Pick and place a 30 mm parcel relative to the stationary X3 Plus base."""
import math
from pathlib import Path
import time
from ament_index_python.packages import get_package_share_directory
from gz.transport13 import Node as GazeboNode
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose as GazeboPose
from gz.msgs10.pose_v_pb2 import Pose_V
from threading import Condition, Event, Lock

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped, Pose
from rclpy.time import Time
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, OrientationConstraint, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

BASE = 'base_footprint'
TIP = 'grasp_link'
REST = (0., 1.2, -1., -1.4, 0.)



def tool_pose(x, y, z):
    region = Pose()
    region.position.x, region.position.y, region.position.z = x, y, z
    region.orientation.w = 1.
    position = PositionConstraint(link_name=TIP, weight=1.)
    position.header.frame_id = BASE
    position.constraint_region = BoundingVolume(
        primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])],
        primitive_poses=[region])
    orientation = OrientationConstraint(link_name=TIP, weight=1.)
    orientation.header.frame_id = BASE
    # Grasp downwards. The five-axis arm can turn freely around the vertical.
    orientation.orientation.y = 1.
    orientation.orientation.w = 0.
    orientation.absolute_x_axis_tolerance = 0.1
    orientation.absolute_y_axis_tolerance = 0.1
    orientation.absolute_z_axis_tolerance = 3.14
    return Constraints(position_constraints=[position], orientation_constraints=[orientation])


def joint_pose(values):
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=f'arm_joint{i}', position=v, weight=1.,
                        tolerance_above=0.01, tolerance_below=0.01)
        for i, v in enumerate(values, start=1)])


class ManipulationError(Exception):
    pass


class ParcelManipulator(Node):
    def __init__(self):
        super().__init__('parcel_manipulator')
        io = ReentrantCallbackGroup()
        self.simulated = self.get_parameter('use_sim_time').value
        self.camera_pickup = self.declare_parameter('camera_pickup', not self.simulated).value
        if self.simulated:
            self.gz = GazeboNode()
        if self.camera_pickup:
            self.view = self.declare_parameter('pickup_view_joints', list(REST)).value
            self.drop_view = self.declare_parameter('drop_view_joints', list(REST)).value
            self.observed = Condition()
            self.latest = None
            self.create_subscription(PointStamped, 'parcel/center', self.on_center, 5, callback_group=io)
        self.create_service(Trigger, "parcel/prepare", self.prepare_request, callback_group=io)
        self.arm = ActionClient(self, MoveGroup, 'move_action', callback_group=io)
        self.gripper = ActionClient(self, GripperCommand, 'gripper_controller/gripper_cmd',
                                    callback_group=io)
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene', callback_group=io)
        self.attach = self.create_publisher(Empty, 'gripper/attach', 10)
        self.detach = self.create_publisher(Empty, 'gripper/detach', 10)
        self.joint_changed = Condition()
        self.attachment = None
        self.create_subscription(String, 'gripper/state', self.attachment_update, 10, callback_group=io)
        self.busy = Lock()
        self.holding = False
        self.released = False
        self.create_service(Trigger, 'pick_parcel', self.pick_request, callback_group=io)
        self.create_service(Trigger, 'place_parcel', self.place_request, callback_group=io)

    def on_center(self, point):
        if point.header.frame_id == BASE:
            with self.observed:
                self.latest = point
                self.observed.notify_all()

    def measure(self):
        after = self.get_clock().now().nanoseconds

        def fresh():
            if self.latest is None:
                return False
            stamp = Time.from_msg(self.latest.header.stamp).nanoseconds
            now = self.get_clock().now().nanoseconds
            return after < stamp <= now and now - stamp < 500_000_000

        with self.observed:
            if not self.observed.wait_for(fresh, timeout=5.):
                raise ManipulationError('No fresh parcel detection in the viewing pose')
            p = self.latest.point
            return p.x, p.y, p.z

    def view_parcel(self, joints):
        self.add_floor()
        self.move('view parcel', joint_pose(joints))
        return self.measure()

    def attachment_update(self, msg):
        if msg.data in ('attached', 'detached'):
            with self.joint_changed:
                self.attachment = msg.data
                self.joint_changed.notify_all()

    @staticmethod
    def wait(future, timeout, description):
        ready = Event()
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(timeout):
            raise ManipulationError(f'Timed out waiting for {description}')
        return future.result()

    def action(self, client, goal, label):
        if not client.wait_for_server(timeout_sec=4.):
            raise ManipulationError(f'{label}: action server unavailable')
        pending = client.send_goal_async(goal)
        try:
            handle = self.wait(pending, 5., label + ' acceptance')
        except ManipulationError:
            # An acceptance can arrive after the caller has given up.
            def cancel_late(future):
                if not future.exception() and future.result().accepted:
                    future.result().cancel_goal_async()
            pending.add_done_callback(cancel_late)
            raise
        if not handle.accepted:
            raise ManipulationError(f'{label}: goal rejected')
        try:
            result = self.wait(handle.get_result_async(), 60., label)
        except ManipulationError:
            handle.cancel_goal_async()
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            detail = getattr(result.result, 'error_code', None)
            raise ManipulationError(f'{label}: action status {result.status}' +
                                    (f', MoveIt code {detail.val}' if detail else ''))
        return result.result

    def move(self, label, constraints):
        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.goal_constraints = [constraints]
        goal.request.allowed_planning_time = 5.
        goal.request.num_planning_attempts = 3
        goal.request.max_velocity_scaling_factor = 0.5
        goal.request.max_acceleration_scaling_factor = 0.5
        result = self.action(self.arm, goal, label)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise ManipulationError(f'{label}: MoveIt code {result.error_code.val}')

    def grip(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = 10.
        result = self.action(self.gripper, goal, 'gripper')
        return result

    def grip_to(self, position):
        result = self.grip(position)
        if abs(result.position - position) > 0.08:
            raise ManipulationError(f'Gripper stopped at {result.position:.3f}, target {position:.3f}')

    def set_attachment(self, attached):
        publisher, target = (self.attach, 'attached') if attached else (self.detach, 'detached')
        if publisher.get_subscription_count() == 0:
            raise ManipulationError(f'Gazebo bridge unavailable for {target}')
        with self.joint_changed:
            publisher.publish(Empty())
            if not self.joint_changed.wait_for(lambda: self.attachment == target, timeout=5.):
                raise ManipulationError(f'Gazebo did not confirm {target}')
        self.holding = attached

    def add_floor(self):
        if not self.scene.wait_for_service(timeout_sec=5.):
            raise ManipulationError('MoveIt planning scene unavailable')
        floor = CollisionObject(id='parcel_floor', operation=CollisionObject.ADD)
        floor.header.frame_id = BASE
        # The wheel spheres extend 3 mm below base_footprint. Allow their normal contact.
        floor.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2., 2., 0.02])]
        floor_pose = Pose()
        floor_pose.position.z = -0.015
        floor_pose.orientation.w = 1.
        floor.primitive_poses = [floor_pose]
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [floor]
        if not self.wait(self.scene.call_async(request), 5., 'planning scene').success:
            raise ManipulationError('MoveIt rejected the floor collision object')

    def gz_request(self, service, request, reply):
        ok, result = self.gz.request(service, request, type(request), reply, 4000)
        if not ok or (reply is Boolean and not result.data):
            raise ManipulationError(f'Gazebo service {service} failed')
        return result

    def model_poses(self):
        services = [s for s in self.gz.service_list() if s.startswith('/world/') and s.endswith('/scene/info')]
        if len(services) != 1:
            raise ManipulationError('Expected one active Gazebo world')
        world = services[0].removesuffix('/scene/info')
        topic = world + '/pose/info'
        ready = Event()
        models = {}

        def snapshot(message):
            for pose in message.pose:
                if pose.name in ('rosmaster_x3_plus', 'parcel'):
                    models[pose.name] = pose
            if 'rosmaster_x3_plus' in models:
                ready.set()

        if not self.gz.subscribe(Pose_V, topic, snapshot):
            raise ManipulationError(f'Cannot subscribe to {topic}')
        try:
            if not ready.wait(4.):
                raise ManipulationError('No live robot pose from Gazebo')
        finally:
            self.gz.unsubscribe(topic)
        return world, models

    def floor_pose(self, models, x, y):
        base = models['rosmaster_x3_plus']
        q = base.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        pose = GazeboPose(name='parcel')
        pose.position.x = base.position.x + x * math.cos(yaw) - y * math.sin(yaw)
        pose.position.y = base.position.y + x * math.sin(yaw) + y * math.cos(yaw)
        pose.position.z = base.position.z
        pose.orientation.w = 1.
        return pose

    def prepare(self):
        if self.holding:
            raise ManipulationError('Gripper is carrying a parcel')
        if not self.simulated:
            self.view_parcel(self.view)
            self.released = False
            return
        world, models = self.model_poses()
        pose = self.floor_pose(models, 0.24, 0.)
        if 'parcel' not in models:
            model = Path(get_package_share_directory('rosmaster_x3_plus_description')) / 'models/parcel/model.sdf'
            self.gz_request(world + '/create', EntityFactory(name='parcel', sdf_filename=str(model), pose=pose), Boolean)
            with self.joint_changed:
                if not self.joint_changed.wait_for(lambda: self.attachment == 'attached', timeout=5.):
                    raise ManipulationError('Gazebo did not initialize the parcel joint')
        elif self.attachment is None:
            # A restarted bridge misses the previous joint transition. Request a
            # detach first, then cycle the joint if the parcel was already free.
            try:
                self.set_attachment(False)
            except ManipulationError:
                self.set_attachment(True)
        self.set_attachment(False)
        self.released = False
        deadline = time.monotonic() + 3.
        while time.monotonic() < deadline:
            # Navigation can finish while the base is still settling at the hub.
            _, models = self.model_poses()
            self.gz_request(world + '/set_pose', self.floor_pose(models, 0.24, 0.), Boolean)
            time.sleep(0.2)
            if self.parcel_near(0.24, 0., 0.02):
                return
        raise ManipulationError('Parcel did not reach the pickup position')

    def parcel_near(self, x, y, tolerance):
        _, models = self.model_poses()
        target = self.floor_pose(models, x, y).position
        return 'parcel' in models and math.dist(
            (target.x, target.y, target.z),
            (models['parcel'].position.x, models['parcel'].position.y, models['parcel'].position.z)) < tolerance

    def prepare_request(self, _, response):
        return self.run_operation(self.prepare, response, 'Parcel ready for pickup')

    def camera_pick(self):
        if self.holding:
            self.move('carry', joint_pose(REST))
            return
        x, y, center_z = self.view_parcel(self.view)
        if not (0.10 < x and math.hypot(x, y) <= 0.26 and 0.005 <= center_z <= 0.04):
            raise ManipulationError('Measured parcel is outside the floor pickup workspace')
        z = center_z + 0.011
        self.released = False
        self.grip_to(-1.2)
        self.move('approach', tool_pose(x, y, z + 0.074))
        self.move('grasp', tool_pose(x, y, z))
        if self.simulated:
            self.grip_to(-0.40)
            self.set_attachment(True)
        else:
            result = self.grip(0.)
            # Closing on the cube must leave an opening and report contact.
            if not result.stalled or not -1.15 < result.position < -0.08:
                self.grip_to(-1.2)
                raise ManipulationError('Gripper did not confirm contact with a parcel')
            self.holding = True
        self.move('lift', tool_pose(x, y, z + 0.074))
        self.move('carry', joint_pose(REST))

    def camera_place(self):
        if not self.released:
            if not self.holding:
                raise ManipulationError('No confirmed grasp for placement')
            self.add_floor()
            self.move('place', tool_pose(0.22, 0.10, 0.03))
            # the fingers open before the cube is let go: freed while they still close around it, it falls past
            # them and may topple
            self.grip_to(-1.2)
            if self.simulated:
                self.set_attachment(False)
            self.holding = False
            self.released = True
        observed = self.view_parcel(self.drop_view)
        if math.dist(observed, (0.22, 0.10, 0.015)) > 0.05:
            raise ManipulationError('Released parcel was not observed at the destination drop position')
        self.move('stow', joint_pose(REST))

    def pick(self):
        if self.camera_pickup:
            return self.camera_pick()
        self.add_floor()
        if self.holding:
            if self.attachment != 'attached':
                raise ManipulationError('Previously held parcel is no longer attached')
            self.move('carry', joint_pose(REST))
            return
        if self.attachment == 'attached':
            raise ManipulationError('Prepare the parcel on the floor before picking')
        if not self.parcel_near(0.24, 0., 0.02):
            raise ManipulationError('Parcel is outside the pickup position')
        self.released = False
        self.grip_to(-1.2)
        self.move('approach', tool_pose(0.24, 0., 0.10))
        self.move('grasp', tool_pose(0.24, 0., 0.026))
        self.grip_to(-0.40)
        self.set_attachment(True)
        try:
            self.move('lift', tool_pose(0.24, 0., 0.10))
            self.move('carry', joint_pose(REST))
        except ManipulationError as original:
            try:
                self.move('return parcel to pickup', tool_pose(0.24, 0., 0.026))
                self.set_attachment(False)
                self.grip_to(-1.2)
            except ManipulationError as recovery:
                raise ManipulationError(f'{original}. Recovery failed: {recovery}') from original
            raise
        if self.attachment != 'attached':
            raise ManipulationError('Parcel detached during the lift')

    def place(self):
        if self.camera_pickup:
            return self.camera_place()
        if not self.released:
            if self.attachment != 'attached':
                raise ManipulationError('No confirmed attached parcel to place')
            self.add_floor()
            self.move('place', tool_pose(0.22, 0.10, 0.06))
            self.set_attachment(False)
            self.released = True
        # A retry after release can finish opening and stowing without grabbing again.
        self.grip_to(-1.2)
        self.move('stow', joint_pose(REST))
        if not self.parcel_near(0.22, 0.10, 0.07):
            raise ManipulationError('Released parcel is outside the destination drop position')

    def run_operation(self, operation, response, message):
        if not self.busy.acquire(blocking=False):
            response.message = 'Another parcel operation is active'
            return response
        try:
            operation()
            response.success = True
            response.message = message
        except Exception as exc:
            response.message = str(exc)
            self.get_logger().error(response.message)
        finally:
            self.busy.release()
        return response

    def pick_request(self, _, response):
        return self.run_operation(self.pick, response, "Parcel carried in rest pose")

    def place_request(self, _, response):
        return self.run_operation(self.place, response, "Parcel released and arm stowed")


def main():
    rclpy.init()
    node = ParcelManipulator()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
