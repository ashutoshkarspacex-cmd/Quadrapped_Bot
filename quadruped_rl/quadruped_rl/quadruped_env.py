import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

import numpy as np
from sensor_msgs.msg import Imu

JOINT_NAMES = [
    "lowerlegb1",
    "lowerlegb2",
    "lowerlegf1",
    "lowerlegf2",
    "servoroter1",
    "servoroterb2",
    "servoroterf1",
    "servoroterf2",
    "upperlegb1",
    "upperlegb2",
    "upperlegf1",
    "upperlegf2"
]


class Env(Node):

    def __init__(self):
        super().__init__("quadruped_rl")

        self.joint_positions = None
        self.joint_velocities = None
        self.orientation = None
        self.angular_velocity = None
        self.linear_acceleration = None
        self.standing_pose = np.zeros(12, dtype=np.float32)


        self.joint_subscriber = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            10
        )
        self.imu_subscriber = self.create_subscription(
            Imu,
            "/imu",
            self.imu_callback,
            10
        )

        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/forward_position_controller/commands",
            10
        )

    def joint_callback(self, msg):

        if len(msg.name) != len(msg.position) or len(msg.name) != len(msg.velocity):
            return

        joint_data = {
            name: (position, velocity)
            for name, position, velocity
            in zip(msg.name, msg.position, msg.velocity)
        }

        if not all(name in joint_data for name in JOINT_NAMES):
            return

        self.joint_positions = np.array([
            joint_data[name][0] for name in JOINT_NAMES
        ], dtype=np.float32)

        self.joint_velocities = np.array([
            joint_data[name][1] for name in JOINT_NAMES
        ], dtype=np.float32)
    def imu_callback(self, msg):

      self.orientation = np.array([
        msg.orientation.x,
        msg.orientation.y,
        msg.orientation.z,
        msg.orientation.w
    ], dtype=np.float32)

      self.angular_velocity = np.array([
        msg.angular_velocity.x,
        msg.angular_velocity.y,
        msg.angular_velocity.z
    ], dtype=np.float32)

      self.linear_acceleration = np.array([
        msg.linear_acceleration.x,
        msg.linear_acceleration.y,
        msg.linear_acceleration.z
    ], dtype=np.float32)  
      
    def quaternion_to_euler(self, q):

     x, y, z, w = q

     roll = np.arctan2(
        2 * (w*x + y*z),
        1 - 2 * (x*x + y*y)
    )

     sinp = 2 * (w*y - z*x)

     pitch = np.arcsin(np.clip(sinp, -1.0, 1.0))

     yaw = np.arctan2(
        2 * (w*z + x*y),
        1 - 2 * (y*y + z*z)
    )

     return np.array([roll, pitch, yaw], dtype=np.float32)
    def get_data(self):

     if (self.joint_positions is None or
        self.joint_velocities is None or
        self.orientation is None or
        self.angular_velocity is None or
        self.linear_acceleration is None):

        return None

     euler = self.quaternion_to_euler(self.orientation)

     return np.concatenate([
        self.joint_positions,
        self.joint_velocities,
        euler,
        self.angular_velocity,
        self.linear_acceleration
    ])

    def send_action(self, action):

        action = np.asarray(action, dtype=np.float32)

        if action.shape != (12,):
            raise ValueError("There must be exactly 12 joint commands")
        action=np.clip(action,-1,1)
        target_position=(action*0.1 + self.standing_pose)

        msg = Float64MultiArray()
        msg.data = target_position.tolist()

        self.publisher.publish(msg)


def main():

    rclpy.init()
    node = Env()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            observation = node.get_data()

            if observation is not None:
                print("Observation:", observation)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()