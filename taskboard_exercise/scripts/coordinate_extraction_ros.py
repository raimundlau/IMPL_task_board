#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data 
from sensor_msgs.msg import Image, CameraInfo, PointCloud2 
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from cv_bridge import CvBridge
import message_filters
import cv2
import numpy as np
import tf2_ros
from tf2_geometry_msgs import do_transform_point

# Helper for PointCloud parsing
try:
    from sensor_msgs_py import point_cloud2
except ImportError:
    import sensor_msgs.msg as sensor_msgs

class ObjectDetectionNode(Node):
    def __init__(self):
        super().__init__('object_detection_node')
        
        # --- Parameters ---
        self.declare_parameter('use_pointcloud', False) # Set to True to use PointCloud2 topic
        self.declare_parameter('rgb_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('pointcloud_topic', '/camera/depth/color/points')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('blue_pose_publisher_topic','detected_blue_button')
        self.declare_parameter('red_pose_publisher_topic','detected_red_button')
        self.declare_parameter('glow_publisher_topic','detected_glow_button')
        self.declare_parameter('detection_image_publisher_topic','detection_debug_image')
        
        self.use_pc = self.get_parameter('use_pointcloud').value
        rgb_t = self.get_parameter('rgb_topic').value
        self.base_frame = self.get_parameter('base_frame').value

        self.bridge = CvBridge()
        self.intrinsics = None
        
        # --- TF2 Listener ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Publishers ---
        self.blue_pub = self.create_publisher(PointStamped, self.get_parameter('blue_pose_publisher_topic').value, 10)
        self.red_pub = self.create_publisher(PointStamped, self.get_parameter('red_pose_publisher_topic').value, 10)
        self.light_pub = self.create_publisher(String, self.get_parameter('glow_publisher_topic').value, 10)

        self.image_pub = self.create_publisher(Image, self.get_parameter('detection_image_publisher_topic').value, 10)

        # --- Synchronized Subscribers ---
        self.rgb_sub = message_filters.Subscriber(
            self, Image, rgb_t, qos_profile=qos_profile_sensor_data)
        
        # Branch subscription based on mode
        if self.use_pc:
            pc_t = self.get_parameter('pointcloud_topic').value
            self.data_sub = message_filters.Subscriber(
                self, PointCloud2, pc_t, qos_profile=qos_profile_sensor_data)
            self.get_logger().info(f"Node started in PointCloud mode on: {pc_t}")
        else:
            depth_t = self.get_parameter('depth_topic').value
            self.data_sub = message_filters.Subscriber(
                self, Image, depth_t, qos_profile=qos_profile_sensor_data)
            self.get_logger().info(f"Node started in Depth Image mode on: {depth_t}")
        
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.data_sub], queue_size=10, slop=0.1)
        self.ts.registerCallback(self.image_callback)

        self.info_sub = self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value, self.info_callback, 10)

        self.get_logger().info("Humble Detection Node initialized.")

    def info_callback(self, msg):
        if self.intrinsics is None:
            self.intrinsics = {'fx': msg.k[0], 'fy': msg.k[4], 'ppx': msg.k[2], 'ppy': msg.k[5]}
            self.get_logger().info("Camera Intrinsics received.")

    def image_callback(self, rgb_msg, data_msg):
        
        # Image processing (detection) is always done on the RGB image
        color_img = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        
        # 2. Board Detection (Largest Dark Contour)
        gray = cv2.cvtColor(color_img, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 60, 255, cv2.THRESH_BINARY_INV)
        board_contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if board_contours:
            board_cnt = max(board_contours, key=cv2.contourArea)
            if cv2.contourArea(board_cnt) > 5000:
                bx, by, bw, bh = cv2.boundingRect(board_cnt)
                cv2.rectangle(color_img, (bx, by), (bx + bw, by + bh), (255, 0, 0), 3)
                cv2.putText(color_img, "TASK BOARD", (bx, by - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)

        # 3. Button Detection
        hsv = cv2.cvtColor(color_img, cv2.COLOR_BGR2HSV)
        masks = {
            'Red Button': cv2.inRange(hsv, np.array([0, 150, 100]), np.array([10, 255, 255])),
            'Blue Button': cv2.inRange(hsv, np.array([100, 200, 100]), np.array([130, 255, 220])),
            'Red Button glow': cv2.inRange(hsv, np.array([5, 170, 240]), np.array([17, 220, 255])),
            'Blue Button glow': cv2.inRange(hsv, np.array([87, 250, 240]), np.array([92, 255, 255]))
        }

        red_found = False
        blue_found = False
        red_glow_found = False
        blue_glow_found = False


        for name, mask in masks.items():
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                cnt = max(contours, key=cv2.contourArea)
                if cv2.contourArea(cnt) > 100:
                    M = cv2.moments(cnt)
                    u_orig, v_orig = int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"])
                    # @todo configure if align topic is not available
                    u = int(u_orig*(424 / 1920)) # 640
                    v = int(v_orig*(240 / 1080)) # 480
                    # otherwise use this
                    # u = u_orig
                    # v = v_orig
                    
                    x_c, y_c, z_c = None, None, None

                    # --- 3D Coordinate Extraction ---
                    if self.use_pc:
                        # self.get_logger().info("calculate point in pc")
                        # Extract single point from PointCloud2
                        uv_input = np.array([u,v], dtype=np.uint32)
                        pt = point_cloud2.read_points(data_msg, field_names=("x", "y", "z"), skip_nans=False, uvs=uv_input)
                        self.get_logger().info(f"Detected coordinates from pointcloud: {pt}")
                        try:
                            x_c, y_c, z_c = pt[0][0], pt[0][1], pt[0][2]
                        except StopIteration:
                            continue
                    else:
                        # Standard Depth Image Math
                        if self.intrinsics is None: continue
                        depth_img = self.bridge.imgmsg_to_cv2(data_msg, desired_encoding='passthrough')
                        z_c = float(depth_img[v, u]) / 1000.0
                        if z_c > 0:
                            x_c = (u - self.intrinsics['ppx']) * z_c / self.intrinsics['fx']
                            y_c = (v - self.intrinsics['ppy']) * z_c / self.intrinsics['fy']

                    # --- Publish and Visualize ---
                    if x_c is not None and not np.isnan(x_c):
                        color = (0, 255, 0) if 'Red' in name else (255, 255, 0)
                        cv2.circle(color_img, (u_orig, v_orig), 10, color, -1)
                        cv2.putText(color_img, f"{name}: {z_c:.2f}m", (u_orig + 15, v_orig), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
                        
                        self.transform_and_publish(x_c, y_c, z_c, rgb_msg.header, name)

                        if 'Red' in name:
                            if 'glow' in name:
                                red_glow_found = True
                            else:
                                red_found = True
                        elif 'Blue' in name:
                            if 'glow' in name:
                                blue_glow_found = True
                            else:
                                blue_found = True
                            
            red = 0
            blue = 0

            if red_found == True:
                red -=1
            else:
                red += 1
            if red_glow_found == True:
                red +=1
            else:
                red -= 1
            if blue_found == True:
                blue -= 1
            else:
                blue += 1
            if blue_glow_found == True:
                blue += 1
            else:
                blue -= 1

            if blue > red:
                state = 'blue'
            elif red > blue:
                state = 'red'
            else:
                state = 'waiting'




            glow_msg = String()
            glow_msg.data = state
            self.light_pub.publish(glow_msg)

        # 4. Publish Debug Image
        debug_msg = self.bridge.cv2_to_imgmsg(color_img, encoding="bgr8")
        debug_msg.header = rgb_msg.header
        self.image_pub.publish(debug_msg)

    def transform_and_publish(self, x, y, z, header, label):
        p_cam = PointStamped()
        p_cam.header = header
        p_cam.point.x, p_cam.point.y, p_cam.point.z = x, y, z
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, header.frame_id, rclpy.time.Time())
            p_base = do_transform_point(p_cam, transform)
            p_base.point.z += 0.15
            #self.get_logger().info(f"Target {label} in {self.base_frame}: x={p_base.point.x:.2f} y={p_base.point.y:.2f} z={p_base.point.z:.2f}")
            if 'Red' in label:
                self.red_pub.publish(p_base)
            elif 'Blue' in label:
                self.blue_pub.publish(p_base)
            else:
                self.get_logger().info(f"Got unexpected label: {label}")
                
        except Exception as e:
            self.get_logger().warn(f"TF Lookup failed: {e}")

def main():
    rclpy.init()
    node = ObjectDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()