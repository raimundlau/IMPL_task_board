#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import OrientationConstraint
import threading
from rclpy.duration import Duration # Add this import at the top

class TaskboardActionClient(Node):
    def __init__(self):
        super().__init__('taskboard_action_client')

        # 1. State Management
        self.blue_pos = None
        self.red_pos = None
        self.glow_color = None
        self.is_active = False
        self.home_pos = [0.0, 0.561, 0.523]  # Default Home
        self.lock = threading.Lock()

        # 2. Action Client for MoveIt
        self._action_client = ActionClient(self, MoveGroup, '/move_action')

        # 3. Service to Start/Stop the logic 
        self.srv = self.create_service(SetBool, 'toggle_taskboard_logic', self.handle_toggle_service)

        # 4. Subscribers
        self.blue_sub = self.create_subscription(PointStamped, 'detected_blue_button', self.blue_cb, 10)
        self.red_sub = self.create_subscription(PointStamped, 'detected_red_button', self.red_cb, 10)
        self.glow_sub = self.create_subscription(String, 'detected_glow_button', self.glow_cb, 10)

        self.get_logger().info("Taskboard Action Client Node Started. Waiting for 'toggle_taskboard_logic' service call...")

    def handle_toggle_service(self, request, response):
        self.is_active = request.data
        response.success = True
        response.message = "Logic Started" if self.is_active else "Logic Stopped"
        
        if self.is_active:
            # Run the sequence in a separate thread so we don't block the executor
            thread = threading.Thread(target=self.run_sequence)
            thread.start()
        return response

    # --- Callbacks ---
    def blue_cb(self, msg):
        if self.is_active:
            return
        with self.lock:
            self.blue_pos = [msg.point.x, msg.point.y, msg.point.z]

    def red_cb(self, msg):
        if self.is_active:
            return
        with self.lock:
            self.red_pos = [msg.point.x, msg.point.y, msg.point.z]

    def glow_cb(self, msg):
        if self.is_active:
            return
        with self.lock:
            if msg.data in ["red", "blue"]:
                self.glow_color = msg.data

    # --- Action Logic ---

    def create_move_goal(self, pos):
        """Helper to build the MoveGroup goal similar to your terminal command."""
        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = 'fr3_arm'
        goal_msg.request.num_planning_attempts = 10
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.max_velocity_scaling_factor = 1.0
        goal_msg.request.max_acceleration_scaling_factor = 1.0

        # 1. Position Constraint (Where the TCP should be)
        pc = PositionConstraint()
        pc.header.frame_id = 'fr3_link0'
        pc.link_name = 'fr3_hand_tcp'
        
        s = SolidPrimitive()
        s.type = SolidPrimitive.SPHERE
        s.dimensions = [0.001] # Tighter tolerance
        
        bv = BoundingVolume()
        bv.primitives.append(s)
        from geometry_msgs.msg import Pose
        target_pose = Pose()
        target_pose.position.x, target_pose.position.y, target_pose.position.z = pos
        bv.primitive_poses.append(target_pose)
        pc.constraint_region = bv
        pc.weight = 1.0

        # 2. Orientation Constraint (How the TCP should be rotated)
        oc = OrientationConstraint()
        oc.header.frame_id = 'fr3_link0'
        oc.link_name = 'fr3_hand_tcp'
        
        # This defines the "Desired" orientation
        # For pointing "down" (standard for Franka):
        # Try x=1.0, y=0.0, z=0.0, w=0.0 (180 deg flip around X)
        oc.orientation.x = 1.0 
        oc.orientation.y = 0.0
        oc.orientation.z = 0.0
        oc.orientation.w = 0.0
        
        oc.absolute_x_axis_tolerance = 0.1
        oc.absolute_y_axis_tolerance = 0.1
        oc.absolute_z_axis_tolerance = 0.1
        oc.weight = 1.0

        # 3. Combine them
        constraints = Constraints()
        constraints.position_constraints.append(pc)
        constraints.orientation_constraints.append(oc)
        
        goal_msg.request.goal_constraints.append(constraints)
        return goal_msg

    def send_move(self, target_name, coords):
        self.get_logger().info(f"Moving to {target_name}: {coords}")
        goal = self.create_move_goal(coords)
        self._action_client.wait_for_server()
        future = self._action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal to {target_name} rejected.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def run_sequence(self):
        # Wait for button detection
        while rclpy.ok() and (self.blue_pos is None or self.red_pos is None):
            self.get_logger().info("Waiting for both Blue and Red buttons to be detected...")
            self.get_clock().sleep_for(Duration(seconds=1.0))

        # 1. Move to Blue
        self.send_move("BLUE_BUTTON", self.blue_pos)
        self.get_clock().sleep_for(Duration(seconds=0.1))


        # 2. Return Home
        self.send_move("HOME", self.home_pos)
        self.get_clock().sleep_for(Duration(seconds=0.1))

        # 3. Move to Red
        self.send_move("RED_BUTTON", self.red_pos)
        self.get_clock().sleep_for(Duration(seconds=0.1))


        # 4. Return Home to Wait for Glow
        self.send_move("HOME", self.home_pos)
        self.get_clock().sleep_for(Duration(seconds=0.1))

        # 5. Wait for Glow logic
        self.get_logger().info("Waiting for a button to glow...")
        while rclpy.ok() and self.glow_color is None:
            self.get_clock().sleep_for(Duration(seconds=0.1))


        target_glow = self.red_pos if self.glow_color == "red" else self.blue_pos
        self.get_logger().info(f"Glow detected on {self.glow_color}!")
        
        # 6. Move to Glow
        self.send_move(f"GLOWING_{self.glow_color.upper()}", target_glow)
        self.get_clock().sleep_for(Duration(seconds=0.1))


        # 7. Final Home
        self.send_move("FINAL_HOME", self.home_pos)
        self.get_logger().info("Sequence Completed!")

def main(args=None):
    rclpy.init(args=args)
    node = TaskboardActionClient()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()