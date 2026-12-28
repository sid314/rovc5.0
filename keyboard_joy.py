#!/usr/bin/env python3
import os
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

HELP = """
ROVC Keyboard Teleop (publishes /joy at 10 Hz)
---------------------------------------------
Translation:
  I / K : Surge (+ / -)
  J / L : Sway  (+ / -)
  U / O : Heave (+ / -)

Rotation:
  Up / Down    : Pitch (+ / -)
  Left / Right : Yaw   (+ / -)
  N / M        : Roll  (+ / -)

Buttons:
  1 : ARM    (button 0)
  2 : DISARM (button 1)
  3 : LEVEL  (button 3)

  Space  : Zero all axes (sticks neutral)
  Ctrl+C : Quit
"""

class KeyboardJoy(Node):
    def __init__(self):
        super().__init__('keyboard_joy')
        self.pub = self.create_publisher(Joy, '/joy', 10)
        self.axes = [0.0] * 6
        self.buttons = [0] * 11
        self.button_reset_counter = 0
        self.timer = self.create_timer(0.1, self.tick)  # 10 Hz

    def handle_key(self, ch):
        print(f"Key: {repr(ch)}   ", end="\r", flush=True)
        # Surge: axes[1]
        if ch == 'i':
            self.axes[1] = 1.0
        elif ch == 'k':
            self.axes[1] = -1.0
        # Sway: -axes[0]
        elif ch == 'j':
            self.axes[0] = -1.0
        elif ch == 'l':
            self.axes[0] = 1.0
        # Heave: axes[5] - axes[4]
        elif ch == 'u':
            self.axes[5], self.axes[4] = 1.0, 0.0
        elif ch == 'o':
            self.axes[5], self.axes[4] = 0.0, 1.0
        # Pitch: axes[3] (Up / Down arrows)
        elif ch == '\x1b[a':
            self.axes[3] = 1.0
        elif ch == '\x1b[b':
            self.axes[3] = -1.0
        # Yaw: -axes[2] (Left / Right arrows)
        elif ch == '\x1b[d':
            self.axes[2] = -1.0
        elif ch == '\x1b[c':
            self.axes[2] = 1.0
        # Roll: buttons[10] - buttons[9]
        elif ch == 'n':
            self.buttons[10], self.buttons[9] = 1, 0
        elif ch == 'm':
            self.buttons[10], self.buttons[9] = 0, 1
        # Neutral
        elif ch == ' ':
            self.axes = [0.0] * 6
            self.buttons[9] = 0
            self.buttons[10] = 0
            print("\nNeutral (axes zeroed)")
        # Arm / Disarm / Level
        elif ch == '1':
            self.buttons[0] = 1
            self.button_reset_counter = 2
            print("\nSent ARM (button 0)")
        elif ch == '2':
            self.buttons[1] = 1
            self.button_reset_counter = 2
            print("\nSent DISARM (button 1)")
        elif ch == '3':
            self.buttons[3] = 1
            self.button_reset_counter = 2
            print("\nSent LEVEL (button 3)")

    def tick(self):
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = list(self.axes)
        msg.buttons = list(self.buttons)
        self.pub.publish(msg)

        if self.button_reset_counter > 0:
            self.button_reset_counter -= 1
            if self.button_reset_counter == 0:
                self.buttons[0] = 0
                self.buttons[1] = 0
                self.buttons[3] = 0

def main():
    rclpy.init()
    node = KeyboardJoy()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    print(HELP)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([fd], [], [], 0.0)[0]:
                raw = os.read(fd, 3).decode(errors='ignore').lower()
                if '\x03' in raw:  # Ctrl+C
                    break
                node.handle_key(raw)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()