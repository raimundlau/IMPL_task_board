from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. First Python Executable
        Node(
            package='taskboard_exercise',
            executable='mock_camera_publisher.py',
            name='mock_camera_publisher',
            output='screen',
            # parameters=[{'use_sim_time': True}]
        ),

        # 2. Second Python Executable
        Node(
            package='taskboard_exercise',
            executable='coordinate_extraction_ros.py',
            name='coordinate_extraction_ros',
            output='screen'
            # parameters=[{'use_sim_time': True}]
        ),

        # 3. Third Python Executable
        Node(
            package='taskboard_exercise',
            executable='position_control_action.py',
            name='position_control_action',
            output='screen',
            # parameters=[{'use_sim_time': True}]
        ),

        # 4. Static Transform Publisher
        # Arguments: x y z yaw pitch roll frame_id child_frame_id
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_map_to_odom',
            arguments=[
                '--x', '0.04942707',
                '--y', '-0.03909064',
                '--z', '0.05819646',
                '--qx', '0.002116072405098864',
                '--qy', '0.002824207288523506',
                '--qz', '0.7116453569847929',
                '--qw', '0.7025300221148947',
                '--frame-id', 'fr3_hand',
                '--child-frame-id', 'camera_color_optical_frame'
            ]
        ),

        # 5. Static Transform Publisher from world to base frame
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_world_to_base',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '0.0',
                '--qx', '0.0',
                '--qy', '0.0',
                '--qz', '0.0',
                '--qw', '1.0',
                '--frame-id', 'world',
                '--child-frame-id', 'base'
            ]
        )
    ])