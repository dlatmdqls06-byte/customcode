"""A-LOAM's feature extraction, odometry and mapping on ROS 2."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    common = {
        "use_sim_time" : True,
        "scan_line": 32,
        "mapping_skip_frame": 1,
        "mapping_line_resolution": 0.15,
        "mapping_plane_resolution": 0.3,
    }
    
    return LaunchDescription([
        Node(
            package="3d_lidar_slam",
            executable="scanRegistration",
            parameters=[common],
            remappings=[("/velodyne_points", "/lidar/points")],
            output="screen",
        ),
        Node(
            package="3d_lidar_slam",
            executable="laserOdometry",
            parameters=[common],
            output="screen",
        ),
        Node(
            package="3d_lidar_slam",
            executable="laserMapping",
            parameters=[common],
            output="screen",
        ),
    ])
