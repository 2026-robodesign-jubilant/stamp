#!/usr/bin/env python3
# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""USB webcam -> ROS 2 (image_raw + camera_info), using OpenCV instead of usb_cam.

usb_cam fails to start streaming with this camera, while OpenCV (V4L2, MJPG) works.
Publishes <ns>/image_raw (bgr8) and <ns>/camera_info, and serves <ns>/set_camera_info
so that camera_calibration's COMMIT writes ~/.ros/camera_info/<camera_name>.yaml.

  python3 tools/webcam_publisher.py --ros-args -r __ns:=/webcam -p device:=/dev/video2
"""
import os
import threading

import cv2
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs.srv import SetCameraInfo


class WebcamPublisher(Node):
    def __init__(self):
        super().__init__('webcam')
        self.declare_parameter('device', '/dev/video2')
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('camera_name', 'hd_webcam')
        self.declare_parameter('frame_id', 'camera_color_optical_frame')
        g = lambda n: self.get_parameter(n).value
        self.frame_id = g('frame_id')
        self.camera_name = g('camera_name')
        self.info_path = os.path.expanduser(f'~/.ros/camera_info/{self.camera_name}.yaml')

        self.cap = cv2.VideoCapture(g('device'), cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, g('width'))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, g('height'))
        self.cap.set(cv2.CAP_PROP_FPS, g('fps'))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open {g('device')}")
        self.w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(f"{g('device')}: {self.w}x{self.h} MJPG")

        self.info = self.load_info()
        self.pub_img = self.create_publisher(Image, 'image_raw', 5)
        self.pub_info = self.create_publisher(CameraInfo, 'camera_info', 5)
        self.create_service(SetCameraInfo, 'set_camera_info', self.on_set_info)
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    # ---- camera_info file (same YAML format as camera_info_manager) ----
    def load_info(self):
        ci = CameraInfo(width=self.w, height=self.h)
        if not os.path.exists(self.info_path):
            self.get_logger().warn(f'{self.info_path} not found (uncalibrated)')
            return ci
        with open(self.info_path) as f:
            y = yaml.safe_load(f)
        if not y:
            self.get_logger().warn(f'{self.info_path} is empty (uncalibrated)')
            return ci
        if (y['image_width'], y['image_height']) != (self.w, self.h):
            self.get_logger().warn(
                f"calibration is for {y['image_width']}x{y['image_height']}, "
                f'camera is {self.w}x{self.h}: ignoring it')
            return ci
        ci.distortion_model = y['distortion_model']
        ci.k = y['camera_matrix']['data']
        ci.d = y['distortion_coefficients']['data']
        ci.r = y['rectification_matrix']['data']
        ci.p = y['projection_matrix']['data']
        self.get_logger().info(f'loaded {self.info_path}')
        return ci

    def on_set_info(self, req, res):
        ci = req.camera_info
        f = lambda a: [float(x) for x in a]  # numpy/array -> plain floats for YAML
        y = {
            'image_width': int(ci.width), 'image_height': int(ci.height),
            'camera_name': self.camera_name,
            'camera_matrix': {'rows': 3, 'cols': 3, 'data': f(ci.k)},
            'distortion_model': ci.distortion_model,
            'distortion_coefficients': {'rows': 1, 'cols': len(ci.d), 'data': f(ci.d)},
            'rectification_matrix': {'rows': 3, 'cols': 3, 'data': f(ci.r)},
            'projection_matrix': {'rows': 3, 'cols': 4, 'data': f(ci.p)},
        }
        text = yaml.safe_dump(y, sort_keys=False)  # build first: never leave a half-written file
        try:
            os.makedirs(os.path.dirname(self.info_path), exist_ok=True)
            with open(self.info_path, 'w') as fh:
                fh.write(text)
        except OSError as e:
            res.success, res.status_message = False, str(e)
            return res
        ci.header.frame_id = self.frame_id
        self.info = ci
        self.get_logger().info(f'saved {self.info_path}')
        res.success, res.status_message = True, f'saved {self.info_path}'
        return res

    # ---- capture loop ----
    def loop(self):
        while self.running and rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                self.get_logger().warn('frame grab failed', throttle_duration_sec=2.0)
                continue
            stamp = self.get_clock().now().to_msg()
            img = Image()
            img.header.stamp = stamp
            img.header.frame_id = self.frame_id
            img.height, img.width = frame.shape[:2]
            img.encoding = 'bgr8'
            img.step = img.width * 3
            img.data = frame.tobytes()
            self.info.header = img.header
            try:
                self.pub_img.publish(img)
                self.pub_info.publish(self.info)
            except Exception:  # context gone during shutdown
                break

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = WebcamPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
