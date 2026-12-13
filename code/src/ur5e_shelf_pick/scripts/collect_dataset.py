#!/usr/bin/env python3
import os, cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class DatasetCollector(Node):
    def __init__(self):
        super().__init__('dataset_collector')
        self.bridge = CvBridge()
        self.out_dir = os.path.expanduser('~/shelf_dataset/images')
        os.makedirs(self.out_dir, exist_ok=True)
        self.count = 0
        self.create_subscription(Image, '/camera/image', self.cb, 10)
        self.get_logger().info('Press "s" to save frame, "q" to quit.')

    def cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        cv2.imshow('Shelf Camera', frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('s'):
            path = os.path.join(self.out_dir, f'frame_{self.count:04d}.jpg')
            cv2.imwrite(path, frame)
            self.get_logger().info(f'Saved {path}')
            self.count += 1
        elif key == ord('q'):
            rclpy.shutdown()

def main():
    rclpy.init()
    rclpy.spin(DatasetCollector())
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
