#pure slop
import argparse
from datetime import datetime

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

import numpy as np
import matplotlib.pyplot as plt


class AttitudeLogger(Node):
    def __init__(self, target):
        super().__init__("attitude_logger")

        self.subscription = self.create_subscription(
            Odometry,
            "/rovc/odometry",
            self.callback,
            10,
        )

        self.target = target
        self.start_time = None

        self.time = []

        self.roll = []
        self.pitch = []
        self.yaw = []

        self.wx = []
        self.wy = []
        self.wz = []

    def callback(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9

        if self.start_time is None:
            self.start_time = t

        q = msg.pose.pose.orientation
        omega = msg.twist.twist.angular

        x, y, z, w = q.x, q.y, q.z, q.w

        roll = np.arctan2(
            2 * (w * x + y * z),
            1 - 2 * (x * x + y * y),
        )

        pitch = np.arcsin(
            np.clip(2 * (w * y - z * x), -1.0, 1.0)
        )

        yaw = np.arctan2(
            2 * (w * z + x * y),
            1 - 2 * (y * y + z * z),
        )

        self.time.append(t - self.start_time)

        self.roll.append(np.degrees(roll))
        self.pitch.append(np.degrees(pitch))
        self.yaw.append(np.degrees(yaw))

        self.wx.append(np.degrees(omega.x))
        self.wy.append(np.degrees(omega.y))
        self.wz.append(np.degrees(omega.z))

    def plot(self):
        if not self.time:
            print("No odometry received")
            return

        fig, axes = plt.subplots(
            3, 2,
            figsize=(14, 9),
            sharex=True,
        )

        fig.suptitle("ROVC Attitude Controller Response")

        angles = [self.roll, self.pitch, self.yaw]
        velocities = [self.wx, self.wy, self.wz]

        names = ["Roll", "Pitch", "Yaw"]
        body_axes = ["X", "Y", "Z"]

        for i in range(3):
            ax = axes[i, 0]

            ax.plot(
                self.time,
                angles[i],
                label=f"Actual {names[i]}",
            )

            ax.axhline(
                self.target[i],
                color="red",
                linestyle="--",
                label=f"Target: {self.target[i]}°",
            )

            ax.set_ylabel(f"{names[i]} (degrees)")
            ax.grid(True)
            ax.legend()

            ax = axes[i, 1]

            ax.plot(
                self.time,
                velocities[i],
                color="orange",
                label=f"Angular velocity {body_axes[i]}",
            )

            ax.axhline(
                0,
                color="black",
                linestyle="--",
            )

            ax.set_ylabel("Angular velocity (deg/s)")
            ax.grid(True)
            ax.legend()

        axes[2, 0].set_xlabel("Time (s)")
        axes[2, 1].set_xlabel("Time (s)")

        plt.tight_layout()

        filename = datetime.now().strftime(
            "attitude_%Y%m%d_%H%M%S.png"
        )

        plt.savefig(filename, dpi=200)

        print(f"Saved {filename}")

        plt.show()


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--target",
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        metavar=("ROLL", "PITCH", "YAW"),
    )

    args = parser.parse_args()

    rclpy.init(args=[])

    node = AttitudeLogger(args.target)

    try:
        rclpy.spin(node)
    except (
        KeyboardInterrupt,
        rclpy.executors.ExternalShutdownException,
    ):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    node.plot()


if __name__ == "__main__":
    main()
