import os
#!/usr/bin/env python3
import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
from ultralytics import YOLO


def quat_to_rot(qx, qy, qz, qw):
    return np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
    ])


class Yolo3DDetector(Node):
    def __init__(self):
        super().__init__('yolo_3d_detector')
        self.bridge = CvBridge()
        self.model = YOLO(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'src/ur5e_shelf_pick/models/best.pt'))

        self.depth_img = None
        self.fx = self.fy = self.cx = self.cy = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, '/camera/camera_info', self.info_cb, 10)
        self.create_subscription(Image, '/camera/depth_image', self.depth_cb, 10)
        self.create_subscription(Image, '/camera/image', self.rgb_cb, 10)
        self.pub = self.create_publisher(String, '/detected_objects', 10)

        self.get_logger().info('YOLO 3D Detector started. Waiting for camera + TF...')

    def info_cb(self, msg):
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.fy = msg.k[4]
        self.cy = msg.k[5]

    def depth_cb(self, msg):
        self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def rgb_cb(self, msg):
        if self.depth_img is None or self.fx is None:
            return

        try:
            tf = self.tf_buffer.lookup_transform('world', 'camera_optical_frame', rclpy.time.Time())
        except Exception:
            return

        t = tf.transform.translation
        q = tf.transform.rotation
        R = quat_to_rot(q.x, q.y, q.z, q.w)
        T = np.array([t.x, t.y, t.z])

        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        results = self.model(frame, conf=0.5, verbose=False)[0]

        detections = {}
        h, w = self.depth_img.shape[:2]

        for box in results.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
            cls_name = self.model.names[int(box.cls[0])]
            conf = float(box.conf[0])

            u = int((x1 + x2) / 2)
            v = int((y1 + y2) / 2)

            # Median depth in a 5x5 patch around box center
            patch = self.depth_img[max(0, v-2):min(h, v+3), max(0, u-2):min(w, u+3)]
            valid = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 5.0)]
            if valid.size == 0:
                continue
            z_c = float(np.median(valid))

            # Deproject to camera_optical_frame, then transform to world
            x_c = (u - self.cx) * z_c / self.fx
            y_c = (v - self.cy) * z_c / self.fy
            p_world = R @ np.array([x_c, y_c, z_c]) + T

            detections[cls_name] = {
                'x': round(float(p_world[0]), 3),
                'y': round(float(p_world[1]), 3),
                'z': round(float(p_world[2]), 3),
                'conf': round(conf, 2),
            }

            label = f"{cls_name} ({p_world[0]:.2f}, {p_world[1]:.2f}, {p_world[2]:.2f})"
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, label, (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2)

        if detections:
            out = String()
            out.data = json.dumps(detections)
            self.pub.publish(out)

        if os.environ.get('DISPLAY'):
            cv2.imshow('YOLO 3D Shelf Perception', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            rclpy.shutdown()


def main():
    rclpy.init()
    node = Yolo3DDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
