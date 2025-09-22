#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import time
import rospy
from sensor_msgs.msg import Imu

from getData import BWT901  # 같은 폴더(scripts/)에 있는 수정본 파서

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
    return qx, qy, qz, qw

def main():
    rospy.init_node('imu_node')

    port = rospy.get_param('~port', '/dev/ttyUSB0')
    frame_id = rospy.get_param('~frame_id', 'imu_link')
    publish_rate_hz = float(rospy.get_param('~publish_rate_hz', 50.0))  # 장치 최대 50Hz
    set_device_rate = rospy.get_param('~set_device_rate', True)        # 시작 시 장치 반환 주기 설정 여부

    # 공분산(데이터시트 기반 기본값)
    acc_var  = float(rospy.get_param('~acc_variance', 9.617e-03))      # (0.01 g)^2
    gyro_var = float(rospy.get_param('~gyro_variance', 7.615e-07))     # (0.05 deg/s)^2
    ori_var_rp = float(rospy.get_param('~ori_variance_rp', 7.615e-07)) # (0.05 deg)^2
    ori_var_y  = float(rospy.get_param('~ori_variance_y', 3.046e-04))  # (1 deg)^2

    pub = rospy.Publisher('/imu', Imu, queue_size=50)

    # 장치 연결
    try:
        dev = BWT901(port, 115200, 1.0)  # getData.py에서 __init__(port, baud, timeout)
        rospy.loginfo("WT901 connected on %s", port)

        # (선택) 반환 주기 50Hz로 설정 후 저장
        if set_device_rate:
            try:
                # FF AA 03 08 00 -> 50Hz
                dev.write(bytes([0xFF, 0xAA, 0x03, 0x08, 0x00]))
                time.sleep(0.05)
                # 저장: FF AA 00 00 00
                dev.write(bytes([0xFF, 0xAA, 0x00, 0x00, 0x00]))
                rospy.loginfo("WT901 return rate set to 50 Hz and saved.")
            except Exception as ie:
                rospy.logwarn("Failed to set device rate: %s", ie)
    except Exception as e:
        rospy.logfatal("Failed to open %s: %s", port, e)
        return

    # 루프
    rate = rospy.Rate(max(1.0, min(50.0, publish_rate_hz)))  # 장치 상한 50Hz
    while not rospy.is_shutdown():
        try:
            d = dev.readData()  # {'ax','ay','az','wx','wy','wz','Roll','Pitch','Yaw'}
            if not d:
                rate.sleep()
                continue

            msg = Imu()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = frame_id

            # orientation
            qx, qy, qz, qw = rpy_deg_to_quat(d['Roll'], d['Pitch'], d['Yaw'])
            msg.orientation.x = qx
            msg.orientation.y = qy
            msg.orientation.z = qz
            msg.orientation.w = qw
            msg.orientation_covariance = [
                ori_var_rp, 0.0, 0.0,
                0.0, ori_var_rp, 0.0,
                0.0, 0.0, ori_var_y
            ]

            # angular velocity (deg/s -> rad/s)
            msg.angular_velocity.x = d['wx'] * DEG_TO_RAD
            msg.angular_velocity.y = d['wy'] * DEG_TO_RAD
            msg.angular_velocity.z = d['wz'] * DEG_TO_RAD
            msg.angular_velocity_covariance = [
                gyro_var, 0.0, 0.0,
                0.0, gyro_var, 0.0,
                0.0, 0.0, gyro_var
            ]

            # linear acceleration (g -> m/s^2)
            msg.linear_acceleration.x = d['ax'] * G_TO_M_S2
            msg.linear_acceleration.y = d['ay'] * G_TO_M_S2
            msg.linear_acceleration.z = d['az'] * G_TO_M_S2
            msg.linear_acceleration_covariance = [
                acc_var, 0.0, 0.0,
                0.0, acc_var, 0.0,
                0.0, 0.0, acc_var
            ]

            pub.publish(msg)
        except Exception as e:
            rospy.logwarn("IMU read/publish failed: %s", e)

        rate.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
