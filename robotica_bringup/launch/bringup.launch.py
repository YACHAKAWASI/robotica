from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    desc_share = get_package_share_directory('robotica_description')
    bringup_share = get_package_share_directory('robotica_bringup')

    urdf_path = PathJoinSubstitution([desc_share, 'urdf', 'motor_bts7960.urdf.xacro'])
    controllers = PathJoinSubstitution([bringup_share, 'config', 'controllers.yaml'])
    motor_params = PathJoinSubstitution([bringup_share, 'config', 'motor_velocity_controller.yaml'])

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': Command(['xacro ', urdf_path])},
            controllers
        ],
        output='screen'
    )

    spawner_js = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    spawner_vel = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'motor_velocity_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', motor_params
        ],
        output='screen'
    )

    return LaunchDescription([control_node, spawner_js, spawner_vel])
