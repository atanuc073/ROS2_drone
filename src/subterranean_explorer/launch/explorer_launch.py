import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    pkg_sub_explorer = get_package_share_directory('subterranean_explorer')
    
    # Path to the world file
    world_file = os.path.join(pkg_sub_explorer, 'worlds', 'tunnel.sdf')
    model_file = os.path.join(pkg_sub_explorer, 'models', 'drone_with_lidar', 'model.sdf')
    
    # Path to RViz config
    rviz_config_file = os.path.join(pkg_sub_explorer, 'config', 'explorer.rviz')

    # Launch Gazebo (Headless mode for WSL)
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', world_file],
        output='screen'
    )

    # Launch MAVROS Node directly
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        parameters=[{
            'fcu_url': 'tcp://127.0.0.1:5762',
            'gcs_url': 'udp://@localhost:14550',
            'tgt_system': 1,
            'tgt_component': 1,
            'pluginlists_yaml': os.path.join(get_package_share_directory('mavros'), 'launch', 'apm_pluginlists.yaml'),
            'config_yaml': os.path.join(get_package_share_directory('mavros'), 'launch', 'apm_config.yaml'),
        }],
        output='screen'
    )

    # Bridge for Lidar
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/world/subterranean_world/model/drone_with_lidar/link/base_link/sensor/gpu_lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        remappings=[
            ('/world/subterranean_world/model/drone_with_lidar/link/base_link/sensor/gpu_lidar/scan', '/gpu_lidar')
        ],
        output='screen'
    )

    # Spawn Drone
    spawn_drone = ExecuteProcess(
        cmd=['gz', 'service', '-s', '/world/subterranean_world/create',
             '--reqtype', 'gz.msgs.EntityFactory',
             '--replytype', 'gz.msgs.Boolean',
             '--timeout', '1000',
             '--req', f'sdf_filename: "{model_file}", name: "drone_with_lidar", pose: {{position: {{x: 0, y: 0, z: 1.0}}}}'],
        output='screen'
    )

    # RViz2 Node
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        mavros_node,
        bridge,
        rviz2_node
    ])
