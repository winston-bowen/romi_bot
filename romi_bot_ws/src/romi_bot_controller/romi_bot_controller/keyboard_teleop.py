#!/usr/bin/env python3
"""Drive the robot with the keyboard.

The node reads keys from two places:

* A small "Keyboard teleop" window, when a display is available.  Qt reports
  each key's press and release, so keys combine like joystick axes: holding Up
  and Left drives forward while turning left.  The robot stops as soon as the
  keys are released or the window loses focus.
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

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node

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
        else:
            self.key = None

    def change_speed(self, step):
        scale = min(max(round(self.scale + step, 2), 0.1), self.max_scale)
        # Holding the key auto-repeats; only report actual changes.
        if scale != self.scale:
            self.scale = scale
            self.get_logger().info(f"Keyboard speed: {self.speed_text()}")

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
        return chr(key).lower() if Qt.Key_A <= key <= Qt.Key_Z else names.get(key)

    class TeleopWindow(QWidget):

        def __init__(self):
            super().__init__()
            self.held = set()
            self.setWindowTitle("Keyboard teleop")
            self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
            self.setFocusPolicy(Qt.StrongFocus)
            self.setMinimumWidth(380)
            help_text = QLabel(WINDOW_HELP)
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
        node.get_logger().info(TERMINAL_HELP)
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
