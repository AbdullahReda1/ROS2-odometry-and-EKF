import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node, SetParameter


HERE        = os.path.dirname(os.path.realpath(__file__))

WORLD       = os.path.join   (HERE, 'myWorld.sdf'       )
URDF        = os.path.join   (HERE, 'robot.urdf'        )
CONTROLLERS = os.path.join   (HERE, 'controllers.yaml'  )
BRIDGE      = os.path.join   (HERE, 'bridge.yaml'       )
RVIZ        = os.path.join   (HERE, 'robot.rviz'        )
EKF         = os.path.join   (HERE, 'ekf.yaml'          )


def generate_launch_description():

    with open(URDF, 'r') as f:
        robot_description = f.read()

    spawn_active = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'diff_drive_controller',
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', RVIZ] if os.path.exists(RVIZ) else [],
        output='screen'
    )

    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),

        ExecuteProcess(
            cmd=['gz', 'sim', '-r', WORLD],
            output='screen'
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': BRIDGE}],
            output='screen'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'myrobot', '-z', '0.3'],
            output='screen'
        ),

        spawn_active,

        TimerAction(
            period=6.0,
            actions=[rviz_node]
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[EKF]
        ),

        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            prefix='gnome-terminal --',
            arguments=['--repeat-rate', '10.0'],
            parameters=[os.path.join(HERE, 'teleop_params.yaml')],
            remappings=[('/cmd_vel', '/diff_drive_controller/cmd_vel')],
            output='screen'
        ),
    ])