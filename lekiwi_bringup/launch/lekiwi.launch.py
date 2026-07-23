#!/usr/bin/env python3
"""
Launch the LeKiwi robot system.

The 'payload' argument selects which hardware payload is present:
  "none"    — base drive + IMU + navigation + laser [no pan-tilt, no OAK-D]
  "pantilt" — base + pan-tilt + OAK-D + navigation + laser [default]

Note: pass payload:=none from the CLI rather than payload:="" — ros2 launch's
argument parser rejects an empty value after ':=' and does not strip shell quotes,
so "" ends up as a literal empty string that can't be supplied directly.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    """Include control/navigation/laser (and oakd, if payload:=pantilt) with forwarded args."""
    payload             = LaunchConfiguration('payload').perform(context)
    if payload.lower() == 'none':
        payload = ''
    pantilt_config      = LaunchConfiguration('pantilt_config').perform(context)
    control_diagnostics = LaunchConfiguration('control_diagnostics').perform(context)
    control_mock        = LaunchConfiguration('control_mock').perform(context)
    fusion_mode         = LaunchConfiguration('fusion_mode').perform(context)
    joy                 = LaunchConfiguration('joy').perform(context)
    map_name            = LaunchConfiguration('map_name').perform(context)
    pointcloud          = LaunchConfiguration('pointcloud').perform(context)
    octomap             = LaunchConfiguration('octomap').perform(context)
    nav_mode           = LaunchConfiguration('nav_mode').perform(context)
    use_sim_time        = LaunchConfiguration('use_sim_time').perform(context)
    mapping_only        = LaunchConfiguration('mapping_only').perform(context)

    pkg_bringup = FindPackageShare('lekiwi_bringup').perform(context)
    pkg_control = FindPackageShare('lekiwi_control').perform(context)
    pkg_nav     = FindPackageShare('lekiwi_navigation').perform(context)

    def include(pkg, path, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource([f'{pkg}/{path}']),
            launch_arguments=(args or {}).items(),
        )

    control = include(pkg_control, 'launch/control.launch.py', {
        'payload':        payload,
        'pantilt_config': pantilt_config,
        'diagnostics':  control_diagnostics,
        'use_mock':     control_mock,
        'joy':          joy,
        'use_sim_time': use_sim_time,
    })

    nav = include(pkg_nav,     'launch/navigation.launch.py', {
        'fusion_mode':  fusion_mode,
        'nav_mode':    nav_mode,
        'map_name':     map_name,
        'use_sim_time': use_sim_time,
        'mapping_only': mapping_only,
    })
    laser = include(pkg_bringup, 'launch/laser.launch.py', {'payload': payload})

    # nav brings up the whole Nav2 + slam_toolbox stack at once (a dozen+ nodes). Launching it
    # simultaneously with control.launch.py's controller_manager/spawners caused the control
    # stack's services to become unreachable long enough for the spawners to time out, even with
    # controller_manager's own RT loop no longer overrunning (see lekiwi_control/launch/
    # control.launch.py's spawner_timeout comment) - a startup burst of that many nodes/services
    # at once appears to overwhelm the graph regardless. Giving control a head start avoids the
    # overlap.
    nav_delayed = TimerAction(period=8.0, actions=[nav])

    actions = [control, nav_delayed, laser]
    if payload == 'pantilt':
        pkg_pantilt = FindPackageShare('pt_bringup').perform(context)
        oakd = include(pkg_pantilt, 'launch/oakd.launch.py', {
            'pointcloud': pointcloud,
            'octomap':    octomap,
        })
        actions.append(oakd)
    return actions


def generate_launch_description():
    """Declare all top-level LeKiwi launch arguments and launch via launch_setup."""
    declared_arguments = [
        DeclareLaunchArgument(
            'payload',
            default_value='pantilt',
            description='Hardware payload: "none" for base only, "pantilt" for base + pan-tilt',
        ),
        DeclareLaunchArgument(
            'pantilt_config',
            default_value='pt101',
            description='Pan-tilt mesh variant when payload:="pt100" or "pt101"',
        ),
        DeclareLaunchArgument(
            'control_diagnostics',
            default_value='false',
            description='Launch motor and IMU diagnostics nodes in lekiwi_control',
        ),
        DeclareLaunchArgument(
            'control_mock',
            default_value='',
            description='Mock mode override (true/false) forwarded to lekiwi_control; empty means use urdf_config.yaml value',
        ),
        DeclareLaunchArgument(
            'fusion_mode',
            default_value='base',
            description=(
                'EKF sensor fusion mode (passed to navigation.launch.py): '
                'base = wheel odom + BNO055; '
                'imu = BNO055 only (test platform); '
                'odom = wheel odom only (mock / debug).'
            ),
        ),
        DeclareLaunchArgument(
            'pointcloud',
            default_value='false',
            description='Enable RGBD point cloud output from OAK-D (uses oakd_vio_pcl.yaml).',
        ),
        DeclareLaunchArgument(
            'octomap',
            default_value='false',
            description='Run octomap_server on /oak/rgbd/points to build a persistent 3D '
                        'octree. Only takes effect when pointcloud:=true. Forwarded to '
                        'pt_bringup/launch/oakd.launch.py.',
        ),
        DeclareLaunchArgument(
            'nav_mode',
            default_value='',
            description=(
                'Navigation mode (auto-detected from map_name if not set): '
                'not set + no map_name = slam_toolbox mapping; '
                'not set + map_name = amcl; '
                'slam = slam_toolbox mapping (or localization if map_name is set); '
                'amcl = AMCL on static map (requires map_name; warns and falls back to mapping if not provided).'
            ),
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description=(
                'Subdirectory name of the map to load for localize or amcl modes '
                '(e.g. livingroom1). Required for localize and amcl.'
            ),
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from a simulator instead of system time (forwarded to control & navigation).',
        ),
        DeclareLaunchArgument(
            'joy',
            default_value='false',
            description='Launch joy_node on the robot. Set true when the joystick is connected locally; '
                        'leave false when /joy is published from a remote device.',
        ),
        DeclareLaunchArgument(
            'mapping_only',
            default_value='false',
            description=(
                'true = skip the Nav2 autonomous-navigation stack (planner, controller, '
                'BT, waypoint follower, costmap filters), keeping only collision_monitor '
                'for teleop safety-stop. Use for manual joystick-driven mapping runs to '
                'cut CPU load on embedded hardware.'
            ),
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
