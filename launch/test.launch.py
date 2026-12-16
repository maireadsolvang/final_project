
import launch
from launch import LaunchDescription
from launch_ros.actions import Node, SetRemap
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# detect all 36h11 tags
cfg_36h11 = {
    'image_transport': 'raw',
    'family': '36h11',
    'size': 0.15,
    'publish_tag_detections_image=': True 
}

def generate_launch_description():
    return LaunchDescription([
    
        Node(
        name='apriltag',
        package='apriltag_ros',
        executable='apriltag_node',
        remappings=[('/camera_info', '/info_rect')],
        parameters=[cfg_36h11]),

        Node(
        package='final_project',
        executable='cam_rect'),

        Node(
        package='final_project',
        executable='info_pub_node'),

        Node(
        package='final_project',
        executable='stereo_node',
        output="screen",
        emulate_tty=True),
        
        GroupAction(
            actions=[

                SetRemap(src='/tf',dst='/bad_tf'),

                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        PathJoinSubstitution([
                            FindPackageShare('orbbec_camera'),
                            'launch',
                            'dabai_dcw.launch.py'
                        ])
                    ])
                )
        ]),
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('keyboard'),
                    'launch',
                    'keyboard_to_joy.launch.py'
                ])
            ])
        )
    ])
