#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
from ament_index_python.packages import get_package_share_directory

class MockCameraPublisher(Node):
    def __init__(self):
        super().__init__('mock_camera_publisher')
        
        # --- Metadata from your CSV ---
        self.depth_width = 424
        self.depth_height = 240
        self.rgb_width = 1920
        self.rgb_height = 1080
        self.fx = 211.471970
        self.fy = 211.471970
        self.ppx = 210.807434
        self.ppy = 119.777351
        
        self.bridge = CvBridge()
        
        # Paths to your files
        self.rgb_path = os.path.join(get_package_share_directory('taskboard_exercise'),'rgb_Color.png')
        self.depth_path = os.path.join(get_package_share_directory('taskboard_exercise'),'depth_Depth.raw')
        
        # Publishers
        self.rgb_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/aligned_depth_to_color/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 10)

        # 1. Load RGB and Resize to match Depth resolution
        color_img = cv2.imread(self.rgb_path)
        if color_img is None:
            self.get_logger().error(f"Could not find {self.rgb_path} in current directory.")
            self.cv_rgb = np.zeros((self.rgb_height, self.rgb_width, 3), dtype=np.uint8)
        else:
            self.cv_rgb = cv2.resize(color_img, (self.rgb_width, self.rgb_height))

        # 2. Load Depth (Z16 format = uint16)
        try:
            depth_data = np.fromfile(self.depth_path, dtype=np.uint16)
            # Reshape based on the CSV resolution
            self.cv_depth = depth_data.reshape((self.depth_height, self.depth_width))
            self.get_logger().info(f"Loaded depth map: {self.depth_width}x{self.depth_height}")
        except Exception as e:
            self.get_logger().error(f"Failed to load depth raw file: {e}")
            self.cv_depth = np.zeros((self.depth_height, self.depth_width), dtype=np.uint16)

        # 3. Create a timer to publish at 10Hz
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("Mock Camera Node initialized and looping...")

    def timer_callback(self):
        # We must use the exact same timestamp for RGB and Depth 
        # for message_filters.ApproximateTimeSynchronizer to work.
        now = self.get_clock().now().to_msg()
        header_id = "camera_color_optical_frame"

        # Publish RGB
        rgb_msg = self.bridge.cv2_to_imgmsg(self.cv_rgb, encoding="bgr8")
        rgb_msg.header.stamp = now
        rgb_msg.header.frame_id = header_id
        self.rgb_pub.publish(rgb_msg)

        # Publish Depth
        depth_msg = self.bridge.cv2_to_imgmsg(self.cv_depth, encoding="passthrough")
        depth_msg.header.stamp = now
        depth_msg.header.frame_id = header_id
        self.depth_pub.publish(depth_msg)

        # Publish Camera Info
        info_msg = CameraInfo()
        info_msg.header.stamp = now
        info_msg.header.frame_id = header_id
        info_msg.width = self.rgb_width
        info_msg.height = self.rgb_height
        
        # K Matrix: [fx, 0, ppx, 0, fy, ppy, 0, 0, 1]
        info_msg.k = [self.fx, 0.0, self.ppx, 0.0, self.fy, self.ppy, 0.0, 0.0, 1.0]
        
        # P Matrix: [fx, 0, ppx, 0, 0, fy, ppy, 0, 0, 0, 1, 0]
        # (Required by some ROS 2 projection tools)
        info_msg.p = [self.fx, 0.0, self.ppx, 0.0, 0.0, self.fy, self.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        
        # No distortion for aligned/rectified images
        info_msg.distortion_model = 'plumb_bob'
        info_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        
        self.info_pub.publish(info_msg)

def main():
    rclpy.init()
    node = MockCameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()