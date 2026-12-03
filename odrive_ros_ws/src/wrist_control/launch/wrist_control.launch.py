"""
wrist_control.launch.py — the whole wrist: ODrive CAN bridges + hsa_odrive_control,
odrive_position_monitor (/hsa_positions, the measured angles everything else reads),
wrist_state_publisher (every axis's state in one stamped /hsa/wrist/state message),
wrist_telemetry_logger (a CSV of that state at 10 Hz in $HSA_WRIST_DATA/telemetry, default ~/hsa-ws/HSA-UMI/data/wrist/telemetry, plus
temperature / error / stall warnings, whenever the wrist is up), and by default the baseplate camera stack (camera_tracking tracking.launch.py:
camera, AprilTag detector, platform_pose, plate_guard, tag_monitor), so the
terminal and joint_commander_gui show at once whether the top plate is mounted
the expected way round.

Launch arguments:
  camera        true (default) = also start the camera tracking stack
  state         true (default) = publish /hsa/wrist/state (wrist_state_publisher)
  state_rate    /hsa/wrist/state and /hsa_positions rate, Hz (default 100)
  telemetry     true (default) = log /hsa/wrist/state to a CSV and warn on hot / faulted / stalled axes
  telemetry_dir where the CSVs go (default $HSA_WRIST_DATA/telemetry = ~/hsa-ws/HSA-UMI/data/wrist/telemetry)
  show_window   true (default) = tag_monitor opens its live OpenCV window
  video_device  baseplate camera (default: the Arducam's /dev/v4l/by-id path; /dev/videoN moves between boots)

  ros2 launch wrist_control wrist_control.launch.py
  ros2 launch wrist_control wrist_control.launch.py camera:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    odrive_share = get_package_share_directory('odrive_can')
    camera_share = get_package_share_directory('camera_tracking')

    camera = LaunchConfiguration('camera')
    state = LaunchConfiguration('state')
    telemetry = LaunchConfiguration('telemetry')
    args = [
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('state', default_value='true'),
        DeclareLaunchArgument('state_rate', default_value='100.0'),
        DeclareLaunchArgument('telemetry', default_value='true'),
        DeclareLaunchArgument('telemetry_dir', default_value=os.path.join(os.path.expanduser(os.environ.get('HSA_WRIST_DATA', '~/hsa-ws/HSA-UMI/data/wrist')), 'telemetry')),
        DeclareLaunchArgument('show_window', default_value='true'),
        DeclareLaunchArgument('video_device', default_value='/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam_OV9281_USB_Camera_UC762-video-index0'),
    ]

    odrive_nodes = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(odrive_share, 'launch', 'wrist_launch.yaml')
        )
    )

    control_node = Node(
        package='wrist_control',
        executable='hsa_odrive_control',
        name='hsa_odrive_control',
        output='screen',
        parameters=[{
            # robot_config defaults to hsa_robots/wrist.yaml
            'control_mode': 3,    # POSITION_CONTROL
            'input_mode': 1,      # PASSTHROUGH
            'vel_ff': 0.0,
            'torque_ff': 0.0,
        }],
    )

    monitor_node = Node(
        package='wrist_control',
        executable='odrive_position_monitor',
        name='odrive_position_monitor',
        output='screen',
        parameters=[{'publish_rate': LaunchConfiguration('state_rate')}],
    )

    state_node = Node(
        package='wrist_control',
        executable='wrist_state_publisher',
        name='wrist_state_publisher',
        output='screen',
        condition=IfCondition(state),
        parameters=[{
            'num_axes': 6,
            'rate': LaunchConfiguration('state_rate'),
            'topic': '/hsa/wrist/state',
        }],
    )

    # Needs the state topic: with state:=false it idles and logs nothing.
    telemetry_node = Node(
        package='wrist_control',
        executable='wrist_telemetry_logger',
        name='wrist_telemetry_logger',
        output='screen',
        condition=IfCondition(telemetry),
        parameters=[{
            'num_axes': 6,
            'topic': '/hsa/wrist/state',
            'out_dir': LaunchConfiguration('telemetry_dir'),
        }],
    )

    tracking = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(camera_share, 'launch', 'tracking.launch.py')
        ),
        condition=IfCondition(camera),
        launch_arguments={
            'show_window': LaunchConfiguration('show_window'),
            'video_device': LaunchConfiguration('video_device'),
        }.items(),
    )

    return LaunchDescription(args + [odrive_nodes, control_node, monitor_node, state_node, telemetry_node, tracking])
