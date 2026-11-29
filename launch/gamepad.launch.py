from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument('max_omni_vel', default_value='0.4'))  # m/s
    ld.add_action(DeclareLaunchArgument('max_omni_rot_vel', default_value='1.0'))  # rad/s
    ld.add_action(DeclareLaunchArgument('max_yaw_rot_vel', default_value='2.0'))  # rad/s
    ld.add_action(DeclareLaunchArgument('max_pitch_rot_vel', default_value='2.0'))  # rad/s
    ld.add_action(DeclareLaunchArgument('walk_scale', default_value='0.4'))  # 歩き（Ctrl / △）の速度倍率
    # 通常時の車高（0〜1）。しゃがみ 0 との差がしゃがみ幅。リーンは片側を下げるので上側の余裕は要らない
    ld.add_action(DeclareLaunchArgument('body_height_default', default_value='0.75'))
    ld.add_action(DeclareLaunchArgument('lean_roll', default_value='0.15'))  # リーンのロール [rad]
    # 軸とボタンの番号の組（config/gamepad/<名前>.yaml）。機種とドライバで変わる
    ld.add_action(DeclareLaunchArgument(
        'gamepad', default_value='dualshock4',
        description='config/gamepad/<gamepad>.yaml（dualshock4 | onefun_ps4）'))
    layout_config = PathJoinSubstitution([
        FindPackageShare('rabbits_interface'), 'config', 'gamepad',
        [LaunchConfiguration('gamepad'), '.yaml']])

    joy_node = Node(
        package='joy_linux',
        executable='joy_linux_node',
        name='joy_linux_node',
        output='screen',
        parameters=[{
            'autorepeat_rate': 100.0,  # Hz（デフォルト: 20.0）
        }],
    )

    gamepad_node = Node(
        package='rabbits_interface',
        executable='gamepad_node',
        name='gamepad_node',
        output='screen',
        emulate_tty=True,
        parameters=[layout_config, {
            'max_omni_vel': LaunchConfiguration('max_omni_vel'),
            'max_omni_rot_vel': LaunchConfiguration('max_omni_rot_vel'),
            'max_yaw_rot_vel': LaunchConfiguration('max_yaw_rot_vel'),
            'max_pitch_rot_vel': LaunchConfiguration('max_pitch_rot_vel'),
            'walk_scale': LaunchConfiguration('walk_scale'),
            'body_height_default': LaunchConfiguration('body_height_default'),
            'lean_roll': LaunchConfiguration('lean_roll'),
        }],
    )

    ld.add_action(joy_node)
    ld.add_action(gamepad_node)

    return ld
