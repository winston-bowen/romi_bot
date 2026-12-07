#!/usr/bin/env python3
"""Drive the robot with the keyboard.

The node reads keys from two places:

* A small "Keyboard teleop" window, when a display is available.  Qt reports
  each key's press and release, so keys combine like joystick axes: holding Up
  and Left drives forward while turning left.  The robot stops as soon as the
  keys are released or the window loses focus.
* With ``arm`` set (the X3 Plus), keys also move its arm and gripper, through
  arm_controller and gripper_controller: 1-5 pick an arm joint, I/K move it,
  O/P open and close the gripper, H stands the arm straight up and R folds it
  to rest. Each press moves a little further, within the joint's limits from
  the robot's model; the board moves the arm slowly whatever is asked.
* With ``leds`` set (the X3 Plus), L steps its LEDs through off, white, red,
  green and blue, on /leds.
* With ``oled`` set (the X3 Plus), the robot's OLED shows the keyboard's speed,
  the arm joint picked and the LEDs' colour, on /oled.
* The terminal that runs ``ros2 launch``.  Launch gives its child processes a
  pipe instead of the terminal as stdin, so the node reads its controlling
  terminal (/dev/tty).  It switches that terminal to unbuffered, no-echo input
  and keeps signal keys enabled, so Ctrl+C still stops the launch.  A terminal
  reports key presses but not releases, and it auto-repeats only the last key
  pressed, so keys cannot be combined there; Q/E/Z/C drive in an arc instead.
  The robot keeps moving while a held key repeats and stops shortly after it
  is released.
"""
import ctypes
import os
import select
import signal
import sys
import termios
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt8MultiArray, UInt16
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import xml.etree.ElementTree as ElementTree

# Key -> direction on the keyboard: (forward, left).
DIRECTION_KEYS = {
    "up": (1, 0), "w": (1, 0),
    "down": (-1, 0), "s": (-1, 0),
    "left": (0, 1), "a": (0, 1),
    "right": (0, -1), "d": (0, -1),
    "q": (1, 1), "e": (1, -1),
    "z": (-1, 1), "c": (-1, -1),
}
FASTER_KEYS = {"+", "="}
SLOWER_KEYS = {"-", "_"}
STOP_KEYS = {" ", "escape"}  # In the terminal, any key without a binding stops.

# The arm (with the arm parameter): joints 1-5, and the gripper.
ARM_JOINTS = ["arm_joint1", "arm_joint2", "arm_joint3", "arm_joint4", "arm_joint5"]
GRIPPER_JOINT = "grip_joint"
ARM_SELECT_KEYS = {str(number): number - 1 for number in range(1, 6)}
ARM_STEP_KEYS = {"i": 1, "k": -1}
GRIPPER_KEYS = {"o": -1, "p": 1}  # the gripper opens toward negative angles
ARM_POSES = {"h": [0.0, 0.0, 0.0, 0.0, 0.0],      # straight up
             "r": [0.0, 1.2, -1.0, -1.4, 0.0]}    # folded, camera forward
ARM_KEYS = set(ARM_SELECT_KEYS) | set(ARM_STEP_KEYS) | set(GRIPPER_KEYS) | set(ARM_POSES)

# The LEDs (with the leds parameter): L steps through these colours, at led_brightness.
LED_KEY = "l"
LED_COLORS = [("off", (0, 0, 0)), ("white", (1, 1, 1)), ("red", (1, 0, 0)), ("green", (0, 1, 0)),
              ("blue", (0, 0, 1))]
ARROWS = {"A": "up", "B": "down", "C": "right", "D": "left"}

TERMINAL_HELP = (
    "Keyboard teleop: with this terminal focused, hold the arrow keys or W/A/S/D "
    "to drive, Q/E/Z/C to drive in an arc, +/- to change speed; any other key stops."
)
WINDOW_HELP = (
    "Hold the arrow keys or W/A/S/D to drive. Keys combine: Up+Left drives forward "
    "while turning left. Q/E/Z/C also drive in an arc, +/- change the speed and "
    "Space stops. The robot stops when you release the keys or leave this window."
)
LED_HELP = " L steps the LEDs through off, white, red, green and blue."
BUZZER_HELP = " B sounds the buzzer for 200 ms."
ARM_HELP = (
    " Arm: 1-5 pick a joint, I/K move it, O/P open and close the gripper, "
    "H stands the arm straight up, R folds it to rest."
)


def split_keys(buf):
    """Split raw terminal input into key names.

    Returns the keys and any trailing bytes of an incomplete escape sequence.
    """
    keys = []
    i, n = 0, len(buf)
    while i < n:
        if buf[i] != 0x1B:
            keys.append(chr(buf[i]).lower())
            i += 1
            continue
        if i + 1 >= n:
            break
        if buf[i + 1] == ord("O"):  # SS3 sequence: ESC O <final byte>
            if i + 2 >= n:
                break
            keys.append(ARROWS.get(chr(buf[i + 2]), "escape"))
            i += 3
        elif buf[i + 1] == ord("["):  # CSI sequence: ESC [ <parameters> <final byte>
            j = i + 2
            while j < n and not 0x40 <= buf[j] <= 0x7E:
                j += 1
            if j >= n:
                break
            keys.append(ARROWS.get(chr(buf[j]), "escape"))
            i = j + 1
        else:  # Escape on its own, or Alt+key
            keys.append("escape")
            i += 1
    return keys, buf[i:]


def clamp(value):
    return max(-1, min(1, value))


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__("keyboard_teleop")
        self.linear_speed = self.declare_parameter("linear_speed", 0.3).value
        self.angular_speed = self.declare_parameter("angular_speed", 1.5).value
        max_linear = self.declare_parameter("max_linear_speed", 0.7).value
        max_angular = self.declare_parameter("max_angular_speed", 5.0).value
        self.initial_hold = self.declare_parameter("initial_hold_timeout", 0.6).value
        self.repeat_hold = self.declare_parameter("repeat_hold_timeout", 0.25).value
        self.rate = self.declare_parameter("publish_rate", 20.0).value
        self.use_window = self.declare_parameter("window", True).value
        self.arm = self.declare_parameter("arm", False).value
        self.arm_step = self.declare_parameter("arm_step", 0.1).value
        self.buzzer = self.declare_parameter("buzzer", False).value
        if self.buzzer:
            self.buzzer_pub = self.create_publisher(UInt16, "/buzzer", 10)
        self.leds = self.declare_parameter("leds", False).value
        self.led_count = self.declare_parameter("led_count", 24).value
        self.led_brightness = self.declare_parameter("led_brightness", 80).value
        self.led_color = 0
        self.oled = self.declare_parameter("oled", False).value

        self.max_scale = min(max_linear / self.linear_speed, max_angular / self.angular_speed)
        self.scale = 1.0
        self.key = None
        self.deadline = 0.0
        self.stop_messages_left = 0
        self.pending = b""
        self.fd = None
        self.saved_attrs = None

        # Jazzy's twist_mux and the wheel controllers take stamped velocities.
        self.pub = self.create_publisher(TwistStamped, "cmd_vel", 10)

        self.joint = 0
        self.positions = {}
        self.arm_target = None
        self.limits = {}
        if self.arm:
            self.create_subscription(JointState, "joint_states", self.joint_states, 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, "robot_description", self.robot_description, latched)
            self.arm_pub = self.create_publisher(JointTrajectory, "arm_controller/joint_trajectory", 10)
            self.gripper = ActionClient(self, GripperCommand, "gripper_controller/gripper_cmd")
        if self.leds:
            self.led_pub = self.create_publisher(UInt8MultiArray, "/leds", 10)
        if self.oled:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.oled_pub = self.create_publisher(String, "/oled", latched)
            self.show_status()

    def open_terminal(self):
        """Start reading keys from the terminal.  Returns the reason it cannot, or None."""
        # A launch started in the background must not stop when this node
        # touches the terminal.  With these signals ignored, a read from the
        # background fails with EIO instead.
        signal.signal(signal.SIGTTIN, signal.SIG_IGN)
        signal.signal(signal.SIGTTOU, signal.SIG_IGN)
        try:
            fd = os.open("/dev/tty", os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
        except OSError as err:
            return err.strerror
        if os.tcgetpgrp(fd) != os.getpgrp():
            os.close(fd)
            return "launch is not running in the foreground of its terminal"

        self.fd = fd
        self.saved_attrs = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[3] &= ~(termios.ICANON | termios.ECHO)  # keep ISIG so Ctrl+C still works
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return None

    def close_terminal(self):
        if self.fd is None:
            return
        try:
            # Discard keys still queued so they do not reach the shell prompt.
            termios.tcflush(self.fd, termios.TCIFLUSH)
            termios.tcsetattr(self.fd, termios.TCSANOW, self.saved_attrs)
        except termios.error:
            pass
        os.close(self.fd)
        self.fd = None

    def read_keys(self):
        if self.fd is None:
            return []
        try:
            ready, _, _ = select.select([self.fd], [], [], 0)
            data = os.read(self.fd, 1024) if ready else b""
        except OSError:  # EIO while the launch is in the background
            return []
        if not data and self.pending:
            # The rest of the escape sequence never arrived: it was a bare Escape.
            self.pending = b""
            return ["escape"]
        keys, self.pending = split_keys(self.pending + data)
        return keys

    def handle_key(self, key, now):
        if key in DIRECTION_KEYS:
            if key == self.key and now < self.deadline:
                # Auto-repeat of the key being held arrives about every 30 ms.
                self.deadline = now + self.repeat_hold
            else:
                # A new press: wait out the terminal's auto-repeat delay.
                self.key = key
                self.deadline = now + self.initial_hold
        elif key in FASTER_KEYS or key in SLOWER_KEYS:
            self.change_speed(0.1 if key in FASTER_KEYS else -0.1)
        elif self.arm_key(key):
            pass
        else:
            self.key = None

    def joint_states(self, message):
        self.positions.update(zip(message.name, message.position))

    def robot_description(self, message):
        for joint in ElementTree.fromstring(message.data).iter("joint"):
            limit = joint.find("limit")
            if limit is not None and joint.get("name") in ARM_JOINTS + [GRIPPER_JOINT]:
                self.limits[joint.get("name")] = (float(limit.get("lower", "-3.14")),
                                                  float(limit.get("upper", "3.14")))

    def bounded(self, name, current, target):
        """target within the joint's limits; a joint already past one only moves back toward its range."""
        lower, upper = self.limits.get(name, (-3.14, 3.14))
        return max(min(target, max(upper, current)), min(lower, current))

    def show_status(self):
        """The keyboard's state on the robot's OLED (four lines of about 21 characters)."""
        if not self.oled:
            return
        lines = ["Keyboard teleop", f"{self.scale * self.linear_speed:.2f} m/s {self.scale * self.angular_speed:.2f} rad/s"]
        if self.arm:
            lines.append(f"Arm: joint {self.joint + 1}")
        if self.leds:
            lines.append(f"LEDs: {LED_COLORS[self.led_color][0]}")
        self.oled_pub.publish(String(data="\n".join(lines)))

    def led_key(self, key):
        """Step the LEDs to the next colour on L. Returns False for any other key."""
        if not self.leds or key != LED_KEY:
            return False
        self.led_color = (self.led_color + 1) % len(LED_COLORS)
        name, (red, green, blue) = LED_COLORS[self.led_color]
        level = max(0, min(255, int(self.led_brightness)))
        self.led_pub.publish(UInt8MultiArray(data=[red * level, green * level, blue * level] * self.led_count))
        self.get_logger().info(f"LEDs: {name}")
        self.show_status()
        return True

    def arm_key(self, key):
        """Act on an arm key. Returns False for any other key."""
        if self.buzzer and key == "b":
            self.buzzer_pub.publish(UInt16(data=200))
            return True
        if self.led_key(key):
            return True
        if not self.arm or key not in ARM_KEYS:
            return False
        if not all(name in self.positions for name in ARM_JOINTS + [GRIPPER_JOINT]):
            self.get_logger().warn("Arm: no joint states yet")
            return True
        if self.arm_target is None:
            self.arm_target = [self.positions[name] for name in ARM_JOINTS]
        if key in ARM_SELECT_KEYS:
            self.joint = ARM_SELECT_KEYS[key]
            self.get_logger().info(f"Arm: {ARM_JOINTS[self.joint]} selected")
            self.show_status()
        elif key in ARM_STEP_KEYS:
            name = ARM_JOINTS[self.joint]
            target = self.arm_target[self.joint] + ARM_STEP_KEYS[key] * self.arm_step
            self.arm_target[self.joint] = self.bounded(name, self.positions[name], target)
            self.send_arm()
        elif key in ARM_POSES:
            self.arm_target = list(ARM_POSES[key])
            self.send_arm()
        else:
            current = self.positions[GRIPPER_JOINT]
            goal = GripperCommand.Goal()
            goal.command.position = self.bounded(GRIPPER_JOINT, current,
                                                 current + GRIPPER_KEYS[key] * 2 * self.arm_step)
            if self.gripper.server_is_ready():
                self.gripper.send_goal_async(goal)
            else:
                self.get_logger().warn("Arm: no gripper controller")
        return True

    def send_arm(self):
        point = JointTrajectoryPoint()
        point.positions = list(self.arm_target)
        point.time_from_start = Duration(sec=1)
        trajectory = JointTrajectory()
        trajectory.joint_names = ARM_JOINTS
        trajectory.points = [point]
        self.arm_pub.publish(trajectory)

    def change_speed(self, step):
        scale = min(max(round(self.scale + step, 2), 0.1), self.max_scale)
        # Holding the key auto-repeats; only report actual changes.
        if scale != self.scale:
            self.scale = scale
            self.get_logger().info(f"Keyboard speed: {self.speed_text()}")
            self.show_status()

    def speed_text(self):
        return (f"{self.scale * self.linear_speed:.2f} m/s, "
                f"{self.scale * self.angular_speed:.2f} rad/s")

    def terminal_direction(self, now):
        """Return the (forward, left) direction of the key held in the terminal."""
        for key in self.read_keys():
            self.handle_key(key, now)
        if self.key is not None and now >= self.deadline:
            self.key = None
        return DIRECTION_KEYS.get(self.key, (0, 0))

    def drive(self, forward, left):
        """Publish the velocity for a keyboard direction."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        twist = message.twist
        if forward or left:
            # Reversing toward the left turns clockwise, like a car, so
            # Down+Left and Z back up to the left.
            twist.linear.x = forward * self.scale * self.linear_speed
            twist.angular.z = (left if forward >= 0 else -left) * self.scale * self.angular_speed
            self.stop_messages_left = 3
        elif self.stop_messages_left > 0:
            # Send a few stops, then go quiet so twist_mux releases the input.
            self.stop_messages_left -= 1
        else:
            return
        self.pub.publish(message)

    def update(self):
        self.drive(*self.terminal_direction(time.monotonic()))


def x_display_available():
    """Return True if the X display in $DISPLAY accepts connections.

    Qt aborts the process when it cannot connect, so this checks first.
    """
    if not os.environ.get("DISPLAY"):
        return False
    try:
        xlib = ctypes.CDLL("libX11.so.6")
    except OSError:
        return False
    xlib.XOpenDisplay.argtypes = [ctypes.c_char_p]
    xlib.XOpenDisplay.restype = ctypes.c_void_p
    xlib.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = xlib.XOpenDisplay(None)
    if display:
        xlib.XCloseDisplay(display)
    return bool(display)


def run_window(node):
    """Drive from a window, and from the terminal if it is open, until shutdown.

    Returns False if Qt or a display is unavailable.
    """
    try:  # Qt is optional: without it the node reads the terminal only.
        from python_qt_binding.QtCore import QEvent, Qt, QTimer
        from python_qt_binding.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget
    except ImportError:
        return False
    if not x_display_available():
        return False
    if node.fd is not None:
        node.get_logger().info("Keyboard teleop: click the 'Keyboard teleop' window to drive "
                               "with key combinations, or hold single keys in this terminal.")
    else:
        node.get_logger().info("Keyboard teleop: click the 'Keyboard teleop' window to drive.")

    names = {
        Qt.Key_Up: "up", Qt.Key_Down: "down", Qt.Key_Left: "left", Qt.Key_Right: "right",
        Qt.Key_Plus: "+", Qt.Key_Equal: "=", Qt.Key_Minus: "-", Qt.Key_Underscore: "_",
        Qt.Key_Space: " ", Qt.Key_Escape: "escape",
    }

    def key_name(event):
        key = event.key()
        if Qt.Key_A <= key <= Qt.Key_Z or Qt.Key_0 <= key <= Qt.Key_9:
            return chr(key).lower()
        return names.get(key)

    class TeleopWindow(QWidget):

        def __init__(self):
            super().__init__()
            self.held = set()
            self.setWindowTitle("Keyboard teleop")
            self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
            self.setFocusPolicy(Qt.StrongFocus)
            self.setMinimumWidth(380)
            help_text = QLabel(WINDOW_HELP + (ARM_HELP if node.arm else "") + (BUZZER_HELP if node.buzzer else "") + (LED_HELP if node.leds else ""))
            help_text.setWordWrap(True)
            self.status = QLabel()
            layout = QVBoxLayout(self)
            layout.addWidget(help_text)
            layout.addWidget(self.status)

        def keyPressEvent(self, event):
            key = key_name(event)
            if key in FASTER_KEYS or key in SLOWER_KEYS:
                node.change_speed(0.1 if key in FASTER_KEYS else -0.1)
            elif key in STOP_KEYS:
                self.held.clear()
            elif node.arm_key(key):
                pass
            elif key in DIRECTION_KEYS and not event.isAutoRepeat():
                self.held.add(key)

        def keyReleaseEvent(self, event):
            if not event.isAutoRepeat():
                self.held.discard(key_name(event))

        def changeEvent(self, event):
            # Keys released while another window has focus are never reported.
            if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
                self.held.clear()
            super().changeEvent(event)

    app = QApplication.instance() or QApplication([sys.argv[0]])
    # With the terminal still available, closing the window only hides it.
    app.setQuitOnLastWindowClosed(node.fd is None)
    window = TeleopWindow()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def tick():
        executor.spin_once(timeout_sec=0)
        forward, left = node.terminal_direction(time.monotonic())
        if window.held:
            forward = clamp(sum(DIRECTION_KEYS[key][0] for key in window.held))
            left = clamp(sum(DIRECTION_KEYS[key][1] for key in window.held))
        node.drive(forward, left)

        if not window.isActiveWindow():
            state = "Click this window to drive."
        elif forward or left:
            state = "Driving."
        else:
            state = "Stopped."
        text = f"{state}  Speed: {node.speed_text()}"
        if window.status.text() != text:
            window.status.setText(text)

    def quit_app(*_):
        app.quit()

    def excepthook(*exc_info):
        # PyQt aborts on an exception in a Qt callback unless a hook is set.
        sys.__excepthook__(*exc_info)
        app.quit()

    # These replace rclpy's signal handlers.  Python runs them on the next tick,
    # and the Qt event loop then returns normally.
    signal.signal(signal.SIGINT, quit_app)
    signal.signal(signal.SIGTERM, quit_app)
    sys.excepthook = excepthook

    timer = QTimer()
    timer.timeout.connect(tick)
    timer.start(round(1000 / node.rate))
    window.show()
    window.activateWindow()
    app.exec_()
    executor.remove_node(node)
    return True


def main():
    rclpy.init()
    node = KeyboardTeleop()
    try:
        no_terminal = node.open_terminal()
        if node.use_window and run_window(node):
            return
        if node.fd is None:
            node.get_logger().warn(f"No window or terminal to read keys from ({no_terminal}); "
                                   "keyboard teleop disabled.")
            return
        node.get_logger().info(TERMINAL_HELP + (ARM_HELP if node.arm else "") + (BUZZER_HELP if node.buzzer else "") + (LED_HELP if node.leds else ""))
        node.create_timer(1.0 / node.rate, node.update)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close_terminal()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
