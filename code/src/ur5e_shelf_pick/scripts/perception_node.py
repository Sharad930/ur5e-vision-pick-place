#!/usr/bin/env python3
import os, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory
import tf2_ros, tf2_geometry_msgs
import numpy as np
from ultralytics import YOLO

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        self.bridge = CvBridge()
        model_path = os.path.join(get_package_share_directory('ur5e_shelf_pick'), 'models', 'best.pt')
        self.model = YOLO(model_path)
        self.rgb_img = self.depth_img = None
        self.fx = self.fy = self.cx = self.cy = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Image, '/camera/image', self.rgb_cb, 10)
        self.create_subscription(Image, '/camera/depth_image', self.depth_cb, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_cb, 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/detected_item_pose', 10)

    def info_cb(self, msg):
        self.fx, self.cx = msg.k[0], msg.k[2]
        self.fy, self.cy = msg.k[4], msg.k[5]

    def rgb_cb(self, msg):
        self.rgb_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def depth_cb(self, msg):
        self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

    def locate_item(self, target_name: str):
        if self.rgb_img is None or self.depth_img is None or self.fx is None:
            return None
        results = self.model(self.rgb_img, verbose=False)[0]
        for box in results.boxes:
            if self.model.names[int(box.cls[0])] != target_name:
                continue
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            u, v = (x1 + x2) // 2, (y1 + y2) // 2
            patch = self.depth_img[max(0, v-2):v+3, max(0, u-2):u+3]
            valid = patch[np.isfinite(patch) & (patch > 0.1)]
            if len(valid) == 0:
                continue
            z = float(np.median(valid))
            x = (u - self.cx) * z / self.fx
            y = (v - self.cy) * z / self.fy
            cam_pose = PoseStamped()
            cam_pose.header.frame_id = 'camera_optical_frame'
            cam_pose.header.stamp = self.get_clock().now().to_msg()
            cam_pose.pose.position.x, cam_pose.pose.position.y, cam_pose.pose.position.z = x, y, z
            cam_pose.pose.orientation.w = 1.0
            try:
                tf = self.tf_buffer.lookup_transform('base_link', 'camera_optical_frame', rclpy.time.Time())
                base_pose = tf2_geometry_msgs.do_transform_pose_stamped(cam_pose, tf)
                self.pose_pub.publish(base_pose)
                return base_pose
            except Exception as e:
                self.get_logger().error(f'TF transform failed: {e}')
        return None
