import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

try:
    import smbus2
except ImportError:
    smbus2 = None

PWR_MGMT_1 = 0x6B
ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H = 0x43

ACCEL_SCALE = 16384.0    # LSB/g at +/-2g full-scale (register default)
GYRO_SCALE = 131.0       # LSB/(deg/s) at +/-250 dps full-scale (register default)
GRAVITY = 9.80665


class MPU6050Node(Node):
    def __init__(self):
        super().__init__('mpu6050_node')

        self.declare_parameter('i2c_bus', 7)
        self.declare_parameter('i2c_addr', 0x68)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('calibrate_samples', 200)

        bus_num = self.get_parameter('i2c_bus').value
        self.addr = self.get_parameter('i2c_addr').value
        self.frame_id = self.get_parameter('frame_id').value
        rate = self.get_parameter('publish_rate').value
        self.n_calib = self.get_parameter('calibrate_samples').value

        if smbus2 is None:
            self.get_logger().error(
                "smbus2 not installed. Run: pip3 install smbus2  (or) "
                "sudo apt install python3-smbus2"
            )
            raise SystemExit(1)

        self.bus = smbus2.SMBus(bus_num)
        # Wake the MPU6050 up — it starts in sleep mode by default.
        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0)
        time.sleep(0.1)

        self.pub = self.create_publisher(Imu, '/imu/data_raw', 10)

        self.gyro_bias = [0.0, 0.0, 0.0]
        self.calibrate()

        self.timer = self.create_timer(1.0 / rate, self.timer_cb)
        self.get_logger().info('MPU6050 node started, publishing /imu/data_raw')

    def read_word(self, reg):
        high = self.bus.read_byte_data(self.addr, reg)
        low = self.bus.read_byte_data(self.addr, reg + 1)
        val = (high << 8) + low
        if val >= 0x8000:
            val = -((65535 - val) + 1)
        return val

    def read_raw(self):
        ax = self.read_word(ACCEL_XOUT_H)
        ay = self.read_word(ACCEL_XOUT_H + 2)
        az = self.read_word(ACCEL_XOUT_H + 4)
        gx = self.read_word(GYRO_XOUT_H)
        gy = self.read_word(GYRO_XOUT_H + 2)
        gz = self.read_word(GYRO_XOUT_H + 4)
        return ax, ay, az, gx, gy, gz

    def calibrate(self):
        self.get_logger().info(
            f'Calibrating gyro bias — keep the robot COMPLETELY STILL '
            f'({self.n_calib} samples)...'
        )
        sx = sy = sz = 0.0
        for _ in range(self.n_calib):
            _, _, _, gx, gy, gz = self.read_raw()
            sx += gx / GYRO_SCALE
            sy += gy / GYRO_SCALE
            sz += gz / GYRO_SCALE
            time.sleep(0.005)
        n = self.n_calib
        self.gyro_bias = [sx / n, sy / n, sz / n]
        self.get_logger().info(f'Gyro bias (deg/s): {self.gyro_bias}')

    def timer_cb(self):
        ax, ay, az, gx, gy, gz = self.read_raw()

        accel_x = (ax / ACCEL_SCALE) * GRAVITY
        accel_y = (ay / ACCEL_SCALE) * GRAVITY
        accel_z = (az / ACCEL_SCALE) * GRAVITY

        gyro_x = math.radians((gx / GYRO_SCALE) - self.gyro_bias[0])
        gyro_y = math.radians((gy / GYRO_SCALE) - self.gyro_bias[1])
        gyro_z = math.radians((gz / GYRO_SCALE) - self.gyro_bias[2])

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.linear_acceleration.x = accel_x
        msg.linear_acceleration.y = accel_y
        msg.linear_acceleration.z = accel_z

        msg.angular_velocity.x = gyro_x
        msg.angular_velocity.y = gyro_y
        msg.angular_velocity.z = gyro_z

        # Orientation not computed here — Madgwick fills this in downstream.
        # -1 in position [0] tells consumers "orientation is not available".
        msg.orientation_covariance[0] = -1.0

        msg.linear_acceleration_covariance = [0.04, 0.0, 0.0,
                                               0.0, 0.04, 0.0,
                                               0.0, 0.0, 0.04]
        msg.angular_velocity_covariance = [0.002, 0.0, 0.0,
                                           0.0, 0.002, 0.0,
                                           0.0, 0.0, 0.002]

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MPU6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
