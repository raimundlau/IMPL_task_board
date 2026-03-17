#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from cv_bridge import CvBridge
import cv2
import numpy as np
import struct
import os
from ament_index_python.packages import get_package_share_directory
# Helper for creating PointCloud2 (standard in ROS 2 Humble+)
from sensor_msgs_py import point_cloud2

class MockCameraPublisher(Node):
    def __init__(self):
        super().__init__('mock_camera_publisher')
        
        # --- Metadata from your CSV ---
        self.width = 424
        self.height = 240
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
        # New PointCloud2 Publisher
        self.pc_pub = self.create_publisher(PointCloud2, '/camera/depth/color/points', 10)

        # 1. Load and prepare RGB
        color_img = cv2.imread(self.rgb_path)
        self.cv_rgb = cv2.resize(color_img, (self.width, self.height)) if color_img is not None else np.zeros((self.height, self.width, 3), dtype=np.uint8)

        # 2. Load Depth
        try:
            depth_data = np.fromfile(self.depth_path, dtype=np.uint16)
            self.cv_depth = depth_data.reshape((self.height, self.width))
        except:
            self.cv_depth = np.zeros((self.height, self.width), dtype=np.uint16)

        # 3. Pre-calculate coordinate grids for PointCloud (optimization)
        u = np.arange(self.width)
        v = np.arange(self.height)
        self.uu, self.vv = np.meshgrid(u, v)

        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info("Mock Camera with PointCloud initialized.")

    def create_point_cloud(self, header):
        """ Converts depth and RGB images into a ROS 2 PointCloud2 message """
        depth = self.cv_depth.astype(float) / 1000.0  # Convert mm to meters
        
        # Mask out zero depth (invalid points)
        mask = depth > 0
        z = depth[mask]
        u = self.uu[mask]
        v = self.vv[mask]
        
        # 3. Project to 3D
        x = (u - self.ppx) * z / self.fx
        y = (v - self.ppy) * z / self.fy
        
        # 4. Get Colors (BGR to RGB packed)
        # ROS 2 PointCloud2 RGB is often packed into a single float/int
        rgb_bgr = self.cv_rgb[mask]
        
        # Create a structured array for the cloud
        # Fields: x, y, z, (rgb)
        points = []
        for i in range(len(z)):
            # Pack RGB into 1 float
            b, g, r = rgb_bgr[i]
            rgb_packed = struct.unpack('f', struct.pack('I', (r << 16) | (g << 8) | b))[0]
            points.append([x[i], y[i], z[i], rgb_packed])

        # Define fields
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        return point_cloud2.create_cloud(header, fields, points)

    def timer_callback(self):
        now = self.get_clock().now().to_msg()
        header = CameraInfo().header
        header.stamp = now
        header.frame_id = "camera_color_optical_frame"

        # 1. Image and Info Publishing
        self.rgb_pub.publish(self.bridge.cv2_to_imgmsg(self.cv_rgb, "bgr8", header))
        self.depth_pub.publish(self.bridge.cv2_to_imgmsg(self.cv_depth, "passthrough", header))
        
        info_msg = CameraInfo(header=header, width=self.width, height=self.height)
        info_msg.k = [self.fx, 0.0, self.ppx, 0.0, self.fy, self.ppy, 0.0, 0.0, 1.0]
        self.info_pub.publish(info_msg)

        # 2. PointCloud Publishing
        pc_msg = self.create_point_cloud(header)
        self.pc_pub.publish(pc_msg)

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