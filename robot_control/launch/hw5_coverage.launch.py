"""Launch the HW5 coverage controller with an explicit drive mode."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from robot_control.hw5.course import read_survey


def launch_course(context):
    course_path = LaunchConfiguration('course').perform(context)
    _, course = read_survey(course_path)
    mode = LaunchConfiguration('drive').perform(context)
    if mode not in ('true', 'false'):
        raise ValueError('drive must be true or false')
    drive = mode == 'true'
    if drive and not course.surveyed:
        raise ValueError('Update the HW5 course with measured values and set surveyed: true before driving')
    share = FindPackageShare('robot_control')
    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('robot_vision_camera'), 'launch', 'robot_vision_camera.launch.py',
        ])), launch_arguments={'image_rectify': 'true'}.items()),
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag_node',
             output='screen', parameters=[PathJoinSubstitution([share, 'config', 'hw3_tags.yaml']),
                                          {'size': course.geometry.tag_size}],
             remappings=[('image_rect', '/camera/image_raw'), ('camera_info', '/camera/camera_info')]),
        Node(package='robot_control', executable='hw5_coverage', output='screen',
             parameters=[LaunchConfiguration('controller'), {'course': course_path, 'drive': drive,
                          'log_directory': LaunchConfiguration('log_directory').perform(context)}]),
    ]
    if drive:
        actions.append(Node(package='robot_control', executable='motor_control', output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course', default_value=PathJoinSubstitution([
            FindPackageShare('robot_control'), 'config', 'hw5_course.yaml',
        ])),
        DeclareLaunchArgument('controller', default_value=PathJoinSubstitution([
            FindPackageShare('robot_control'), 'config', 'hw5_navigation.yaml',
        ])),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('log_directory', default_value='~/.ros/hw5'),
        OpaqueFunction(function=launch_course),
    ])
