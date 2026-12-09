#!/usr/bin/env python3
"""Spoken alerts on Yahboom's voice module (ASR-TTS, a CI1302 voice chip behind a CH340 USB serial port).

The module speaks only phrases built into its firmware, each picked by an ID: the host sends AA 55 FF <ID> FB
at 115200 baud (Yahboom's "Command Word Broadcast Word Protocol List V3_EN"). Its factory firmware's
broadcast phrases (IDs 0x5F-0x8A) are about colours and sorting rubbish; "battery low" needs a phrase added to
the module's firmware (Yahboom's "Customized protocol entry creation"), with the ID set in battery_low_phrase.

Subscribes:
  /battery/low (std_msgs/Bool, latched by the X3 Plus's hardware interface): speaks battery_low_phrase when it
      turns on, and every repeat_seconds while it stays on.
  /voice/phrase (std_msgs/UInt8): speaks that phrase ID, for anything else that wants to speak.
Parameters: port, battery_low_phrase (default 0x8B, the first ID after the factory list), repeat_seconds.

Without ROS, to check the module (the robot's launch stopped, or another port):
  voice_alerts.py --port /dev/x3_voice --say 0x67       speaks a phrase ("I am ready" in the factory list)
  voice_alerts.py --port /dev/x3_voice --listen 30      prints what the module sends (say "Hi Yahboom": it
                                                        answers AA 55 03 00 FB if its serial link works)
"""
import argparse
import os
import select
import sys
import termios
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, UInt8


class VoiceModule:
    """The module's serial port: 115200 8N1, raw."""

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = attributes[1] = attributes[3] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[4] = attributes[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)

    def speak(self, phrase):
        os.write(self.fd, bytes([0xAA, 0x55, 0xFF, phrase & 0xFF, 0xFB]))

    def listen(self, seconds):
        """What the module sends in `seconds`, as hex lines."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            ready, _, _ = select.select([self.fd], [], [], 0.2)
            if ready:
                data = os.read(self.fd, 256)
                print(time.strftime("%H:%M:%S"), data.hex(" ").upper(), flush=True)

    def close(self):
        os.close(self.fd)


class VoiceAlerts(Node):
    def __init__(self):
        super().__init__("voice_alerts")
        self.port = self.declare_parameter("port", "/dev/x3_voice").value
        self.battery_low_phrase = self.declare_parameter("battery_low_phrase", 0x8B).value
        self.repeat = self.declare_parameter("repeat_seconds", 60.0).value
        self.module = None
        self.unreachable_logged = False
        self.low = False
        self.create_subscription(Bool, "/battery/low", self.on_battery_low,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(UInt8, "/voice/phrase", lambda message: self.say(message.data), 10)
        self.timer = self.create_timer(self.repeat, self.on_repeat)
        self.get_logger().info(f"voice module on {self.port}; battery low is phrase 0x{self.battery_low_phrase:02X}")

    def say(self, phrase):
        """Opens the port when first needed (and again after an error), so the module may come and go."""
        try:
            if self.module is None:
                self.module = VoiceModule(self.port)
            self.module.speak(phrase)
            self.unreachable_logged = False
        except OSError as error:
            if not self.unreachable_logged:
                self.get_logger().error(f"cannot reach the voice module on {self.port}: {error}")
                self.unreachable_logged = True
            if self.module is not None:
                self.module.close()
                self.module = None

    def on_battery_low(self, message):
        if message.data and not self.low:
            self.get_logger().warning("battery low")
            self.say(self.battery_low_phrase)
            self.timer.reset()
        self.low = message.data

    def on_repeat(self):
        if self.low:
            self.say(self.battery_low_phrase)


def check(arguments):
    module = VoiceModule(arguments.port)
    if arguments.say is not None:
        module.speak(int(arguments.say, 0))
        print(f"sent AA 55 FF {int(arguments.say, 0):02X} FB to {arguments.port}")
    if arguments.listen:
        print(f"listening on {arguments.port} for {arguments.listen} s")
        module.listen(arguments.listen)
    module.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="/dev/x3_voice")
    parser.add_argument("--say", help="a phrase ID to speak, e.g. 0x67")
    parser.add_argument("--listen", type=float, default=0.0, help="seconds to print what the module sends")
    arguments, _ = parser.parse_known_args()
    if arguments.say is not None or arguments.listen:
        check(arguments)
        return
    rclpy.init()
    node = VoiceAlerts()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.module is not None:
            node.module.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
