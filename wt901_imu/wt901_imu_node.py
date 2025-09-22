#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .getData import BWT901  # 기존 파서 사용 (WT901 기본 프레임/스케일) :contentReference[oaicite:3]{index=3}

G_TO_M_S2 = 9.80665
DEG_TO_RAD = math.pi / 180.0

def rpy_deg_to_quat(roll_deg, pitch_deg, yaw_deg):
    r = roll_deg * DEG_TO_RAD
    p = pitch_deg * DEG_TO_RAD
    y = yaw_deg * DEG_TO_RAD
    cr, sr = math.cos(r/2.0), math.sin(r/2.0)
    cp, sp = math.cos(p/2.0), math.sin(p/2.0)
    cy, sy = math.cos(y/2.0), math.sin(y/2.0)
    qx = sr*cp*cy - cr*sp*sy
    qy = cr*sp*cy + sr*cp*sy
    qz = cr*cp*sy - sr*sp*cy
    qw = cr*cp*cy + sr*sp*sy
    return (qx, qy, qz, qw)

class WT901ImuNode(Node):
    def __init__(self):
        super().__init__('imu_node')

        # Parameters
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('publish_rate_hz', 50.0)  # WT901BLECL 최대 50 Hz 권장 :contentReference[oaicite:4]{index=4}

        # 공분산 파라미터(기본값은 데이터시트 기반)
        # Acc σ ≈ 0.01 g → (0.01*9.80665)^2 ≈ 9.617e-03 (m/s^2)^2
        self.declare_parameter('acc_variance', 9.617e-03)
        # Gyro σ ≈ 0.05 deg/s → (0.05*pi/180)^2 ≈ 7.615e-07 (rad/s)^2
        self.declare_parameter('gyro_variance', 7.615e-07)
        # Orientation: Roll/Pitch σ ≈ 0.05° → 7.615e-07 rad^2, Yaw σ ≈ 1° → 3.046e-04 rad^2
        self.declare_parameter('ori_variance_rp', 7.615e-07)
        self.declare_parameter('ori_variance_y', 3.046e-04)

        port = self.get_parameter('port').get_parameter_value().string_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        rate_hz = float(self.get_parameter('publish_rate_hz').get_parameter_value().double_value)

        # Load variances
        self.acc_var  = float(self.get_parameter('acc_variance').get_parameter_value().double_value)
        self.gyro_var = float(self.get_parameter('gyro_variance').get_parameter_value().double_value)
        self.ori_var_rp = float(self.get_parameter('ori_variance_rp').get_parameter_value().double_value)
        self.ori_var_y  = float(self.get_parameter('ori_variance_y').get_parameter_value().double_value)

        # Device init
        try:
            self.sensor = BWT901(port)
            self.get_logger().info(f'WT901 connected on {port}')
             # --- 센서 반환 주기: 50 Hz로 설정 후 저장 ---
            # FF AA 03 08 00  -> RATE=0x08(50Hz)
            self.sensor.write(bytes([0xFF, 0xAA, 0x03, 0x08, 0x00]))
            self.get_logger().info('WT901: set return rate to 50 Hz (0x08)')
            # 저장: FF AA 00 00 00
            self.sensor.write(bytes([0xFF, 0xAA, 0x00, 0x00, 0x00]))
            self.get_logger().info('WT901: saved settings')      

        except Exception as e:
            self.get_logger().fatal(f'Failed to open {port}: {e}')
            raise

        qos: QoSProfile = qos_profile_sensor_data
        self.pub = self.create_publisher(Imu, '/imu', 10)

        period = max(0.001, 1.0 / max(1.0, rate_hz))
        self.timer = self.create_timer(period, self.publish_once)

    def publish_once(self):
        try:
            data = self.sensor.readData()  # {'ax','ay','az','wx','wy','wz','Roll','Pitch','Yaw'}
            if not data:
                return

            msg = Imu()
            now = self.get_clock().now().to_msg()
            msg.header.stamp = now
            msg.header.frame_id = self.frame_id

            # Orientation (deg -> quaternion)
            qx, qy, qz, qw = rpy_deg_to_quat(data['Roll'], data['Pitch'], data['Yaw'])
            msg.orientation.x = qx
            msg.orientation.y = qy
            msg.orientation.z = qz
            msg.orientation.w = qw
            msg.orientation_covariance = [
                self.ori_var_rp, 0.0, 0.0,
                0.0, self.ori_var_rp, 0.0,
                0.0, 0.0, self.ori_var_y
            ]

            # Angular velocity (deg/s -> rad/s)
            msg.angular_velocity.x = data['wx'] * DEG_TO_RAD
            msg.angular_velocity.y = data['wy'] * DEG_TO_RAD
            msg.angular_velocity.z = data['wz'] * DEG_TO_RAD
            msg.angular_velocity_covariance = [
                self.gyro_var, 0.0, 0.0,
                0.0, self.gyro_var, 0.0,
                0.0, 0.0, self.gyro_var
            ]

            # Linear acceleration (g -> m/s^2)
            msg.linear_acceleration.x = data['ax'] * G_TO_M_S2
            msg.linear_acceleration.y = data['ay'] * G_TO_M_S2
            msg.linear_acceleration.z = data['az'] * G_TO_M_S2
            msg.linear_acceleration_covariance = [
                self.acc_var, 0.0, 0.0,
                0.0, self.acc_var, 0.0,
                0.0, 0.0, self.acc_var
            ]

            self.pub.publish(msg)
        except Exception as e:
            self.get_logger().warn(f'IMU read/publish failed: {e}')

def main():
    rclpy.init()
    node = WT901ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
