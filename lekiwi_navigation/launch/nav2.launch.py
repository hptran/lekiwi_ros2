#!/usr/bin/env python3
"""
Launch the Nav2 navigation nodes for LeKiwi.

Mirrors nav2_bringup/launch/navigation_launch.py but limited to the nodes
LeKiwi actually uses.  Unused nav2_bringup nodes are omitted:
    - smoother_server   (SmacPlanner2D has a built-in path smoother)
    - route_server      (graph-based routing — not needed for free-space nav)
    - docking_server    (no docking hardware)
    - following_server  (no following use-case)

Nodes launched (in lifecycle order):
    controller_server      MPPI Omni @ 10 Hz
    planner_server         SmacPlanner2D (A* + built-in smoother)
    behavior_server        Spin / BackUp / Wait recoveries
    velocity_smoother      rate-limits MPPI output
    collision_monitor      last-resort safety stop
    collision_toggle_node               R1 deadman, see collision_toggle_node.md (plain node)
    waypoint_follower                   patrol loop, see nav2_part2_plan.md Feature 2
    waypoint_recorder_node              see waypoint_recorder_node.md (plain node)
    bt_navigator                        Behavior Tree orchestrator (started last)
    keepout/speed_filter_mask_server    no-go/speed zone masks, see nav2_part2_plan.md
    keepout/speed_costmap_filter_info_server  Feature 3 (each has its own lifecycle manager)
                                        (disabled while ENABLE_COSTMAP_FILTERS = False)

Topic wiring (no namespace):
    controller_server  cmd_vel   → cmd_vel_raw      (MPPI output)
    behavior_server    cmd_vel   → cmd_vel_raw      (BackUp / Spin output)
    velocity_smoother  cmd_vel   → cmd_vel_raw      (input remap; output is cmd_vel_smoothed)
    twist_switch_node  switched input is cmd_vel_smoothed / cmd_vel_teleop, output is
                        cmd_vel_presafety (lekiwi_control's twist_switch.yaml)
    collision_monitor  reads cmd_vel_presafety, writes base_controller/cmd_vel - see
                        nav2_part2_plan.md (Feature 1) for why it sits downstream of
                        twist_switch_node instead of Nav2's stock position

Launch arguments:
    params_file   full path to nav2.yaml
                  (default: lekiwi_navigation/config/nav2/nav2.yaml)
    map_name      subdirectory under maps/ to load filter masks from
                  (default: '' - no filters active, e.g. while actively mapping)
    use_sim_time  true | false  (default: false)
    autostart     true | false  (default: true)
    log_level     info | debug | warn | error  (default: info)
    mapping_only  true | false  (default: false) - skip the planning/BT/waypoint/
                  costmap-filter stack; keep only collision_monitor for teleop safety

Invoked from navigation.launch.py.
"""

import os
import tempfile

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction, SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

# CPU-constrained deployments: keepout/speed costmap filters (map_server x2 +
# costmap_filter_info_server x2 + their 2 lifecycle managers) are skipped entirely
# when False. Flip back to True to re-enable - see nav2_part2_plan.md, Feature 3.
ENABLE_COSTMAP_FILTERS = False


def launch_setup(context, *args, **kwargs):
    """Build and return the Nav2 nodes, resolving map_name to filter mask paths."""
    pkg_nav = FindPackageShare('lekiwi_navigation').perform(context)
    map_name = LaunchConfiguration('map_name').perform(context)
    mapping_only = LaunchConfiguration('mapping_only').perform(context).lower() in ('true', '1')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart    = LaunchConfiguration('autostart')
    log_level    = LaunchConfiguration('log_level')

    # bt_navigator must be last - it depends on the other servers being active. Costmap
    # filters get their own lifecycle managers below - see nav2_part2_plan.md, Feature 3.
    # mapping_only:=true (manual joystick driving while building a map) skips the whole
    # planning/BT/waypoint/costmap-filter stack - none of it is exercised without
    # autonomous navigation - and keeps only collision_monitor for teleop safety-stop
    # (it sits directly in the joystick cmd_vel path, see module docstring).
    lifecycle_nodes = ['collision_monitor'] if mapping_only else [
        'controller_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'waypoint_follower',
        'bt_navigator',
    ]
    keepout_lifecycle_nodes = ['keepout_filter_mask_server', 'keepout_costmap_filter_info_server']
    speed_lifecycle_nodes = ['speed_filter_mask_server', 'speed_costmap_filter_info_server']

    # Standard Nav2 TF remappings — required when running without a namespace.
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # ParameterFile makes the yaml available to every node without duplicating
    # it.  allow_substs=True enables $(find ...) style substitutions inside the
    # yaml if ever needed.
    configured_params = ParameterFile(params_file, allow_substs=True)

    # realpath resolves the --symlink-install symlink to the source tree - see
    # map_saver_node.md ("Path resolution").
    _pkg_src = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))

    # yaml_filename must be a real, existing path or '' - see nav2_part2_plan.md,
    # Feature 3 ("Bringup safety").
    log_messages = []
    if ENABLE_COSTMAP_FILTERS and map_name:
        filters_dir = os.path.join(_pkg_src, 'maps', map_name, 'filters')
        keepout_yaml = os.path.join(filters_dir, 'keepout_mask.yaml')
        speed_yaml = os.path.join(filters_dir, 'speed_mask.yaml')
        keepout_mask_path = keepout_yaml if os.path.exists(keepout_yaml) else ''
        speed_mask_path = speed_yaml if os.path.exists(speed_yaml) else ''
        if not keepout_mask_path or not speed_mask_path:
            log_messages.append(LogInfo(msg=(
                f"[nav2.launch.py] map_name='{map_name}' has no filters/ (or it's "
                'incomplete) - keepout/speed zones disabled for this map. '
                'map_saver_node creates this automatically for maps saved after '
                'Feature 3 - older maps were migrated once, but check '
                f'{filters_dir} if this is unexpected.'
            )))
    else:
        keepout_mask_path = ''
        speed_mask_path = ''

    # When filter masks are available, enable the filter plugins via an ephemeral param
    # overlay. The plugins default to enabled: false in nav2.yaml so no override is
    # needed (and no separate file is needed) when running without a map.
    filter_enable_params = []
    if ENABLE_COSTMAP_FILTERS and keepout_mask_path:
        _filter_dict = {
            'local_costmap': {'local_costmap': {'ros__parameters': {
                'keepout_filter': {'enabled': True},
                'speed_filter': {'enabled': True},
            }}},
            'global_costmap': {'global_costmap': {'ros__parameters': {
                'keepout_filter': {'enabled': True},
            }}},
        }
        _tf = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
        yaml.dump(_filter_dict, _tf)
        _tf.close()
        filter_enable_params = [ParameterFile(_tf.name)]

    # ── Collision Monitor ─────────────────────────────────────────────────
    # Topic wiring set via nav2.yaml's cmd_vel_in/out_topic - see nav2_part2_plan.md
    # (Feature 1) for why this sits downstream of twist_switch_node. Kept even under
    # mapping_only since it sits directly in the joystick cmd_vel path (safety-stop).
    load_nodes = [
        SetParameter('use_sim_time', use_sim_time),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        # ── Collision Toggle ─────────────────────────────────────────────
        # Not a lifecycle node - see collision_toggle_node.md.
        Node(
            package='lekiwi_navigation',
            executable='collision_toggle_node',
            name='collision_toggle_node',
            output='log',
            parameters=[
                PathJoinSubstitution([pkg_nav, 'config', 'nav2', 'collision_toggle.yaml']),
            ],
            arguments=['--ros-args', '--log-level', log_level],
        ),
        # ── Lifecycle Manager (collision_monitor only under mapping_only) ─
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[
                configured_params,
                {'autostart': autostart},
                {'node_names': lifecycle_nodes},
                # Default bond_timeout (4.0s) is too tight when the whole stack (SLAM + Nav2 +
                # EKF + control) launches concurrently on this hardware - managed nodes have been
                # observed missing their heartbeat for several seconds under that startup load,
                # which otherwise trips a false "server is down" reset.
                {'bond_timeout': 15.0},
            ],
        ),
    ]

    # mapping_only:=true skips the whole autonomous-navigation planning/BT/waypoint
    # stack and the keepout/speed costmap filters - none of it is exercised while
    # manually driving with a joystick to build a map. See launch_setup docstring note
    # by lifecycle_nodes above.
    if not mapping_only:
            load_nodes += [
            # ── Controller Server ────────────────────────────────────────────
            # Remaps output cmd_vel → cmd_vel_raw so velocity_smoother can pick
            # it up without a circular dependency on cmd_vel_nav.
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                parameters=[configured_params] + filter_enable_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
            ),
            # ── Planner Server ───────────────────────────────────────────────
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[configured_params] + filter_enable_params,
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            # ── Behavior Server ──────────────────────────────────────────────
            # BackUp and Spin also publish cmd_vel; remap to cmd_vel_raw so
            # recovery velocities go through the same smoother/safety path.
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
            ),
            # ── BT Navigator ─────────────────────────────────────────────────
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            # ── Waypoint Follower ────────────────────────────────────────────
            # See nav2_part2_plan.md, Feature 2.
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            # ── Waypoint Recorder ────────────────────────────────────────────
            # Not a lifecycle node - see waypoint_recorder_node.md.
            Node(
                package='lekiwi_navigation',
                executable='waypoint_recorder_node',
                name='waypoint_recorder_node',
                output='log',
                parameters=[
                    PathJoinSubstitution([pkg_nav, 'config', 'nav2', 'waypoint_recorder.yaml']),
                ],
                arguments=['--ros-args', '--log-level', log_level],
            ),
            # ── Velocity Smoother ────────────────────────────────────────────
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
            ),
        ]

            # ── Costmap Filters (no-go + speed zones) ────────────────────────
            # See nav2_part2_plan.md, Feature 3. Skipped when ENABLE_COSTMAP_FILTERS
            # is False (CPU-constrained deployments) - saves 4 nodes + 2 lifecycle
            # managers that would otherwise idle even with the plugins disabled.
            if ENABLE_COSTMAP_FILTERS:
                load_nodes += [
                    Node(
                        package='nav2_map_server',
                        executable='map_server',
                        name='keepout_filter_mask_server',
                        output='screen',
                        parameters=[{'yaml_filename': keepout_mask_path, 'topic_name': 'keepout_filter_mask'}],
                        arguments=['--ros-args', '--log-level', log_level],
                        remappings=remappings,
                    ),
                    Node(
                        package='nav2_map_server',
                        executable='costmap_filter_info_server',
                        name='keepout_costmap_filter_info_server',
                        output='screen',
                        parameters=[configured_params],
                        arguments=['--ros-args', '--log-level', log_level],
                        remappings=remappings,
                    ),
                    Node(
                        package='nav2_map_server',
                        executable='map_server',
                        name='speed_filter_mask_server',
                        output='screen',
                        parameters=[{'yaml_filename': speed_mask_path, 'topic_name': 'speed_filter_mask'}],
                        arguments=['--ros-args', '--log-level', log_level],
                        remappings=remappings,
                    ),
                    Node(
                        package='nav2_map_server',
                        executable='costmap_filter_info_server',
                        name='speed_costmap_filter_info_server',
                        output='screen',
                        parameters=[configured_params],
                        arguments=['--ros-args', '--log-level', log_level],
                        remappings=remappings,
                    ),
                    Node(
                        package='nav2_lifecycle_manager',
                        executable='lifecycle_manager',
                        name='lifecycle_manager_keepout_zone',
                        output='screen',
                        arguments=['--ros-args', '--log-level', log_level],
                        parameters=[
                            {'autostart': autostart},
                            {'node_names': keepout_lifecycle_nodes},
                            {'bond_timeout': 15.0},
                        ],
                    ),
                    Node(
                        package='nav2_lifecycle_manager',
                        executable='lifecycle_manager',
                        name='lifecycle_manager_speed_zone',
                        output='screen',
                        arguments=['--ros-args', '--log-level', log_level],
                        parameters=[
                            {'autostart': autostart},
                            {'node_names': speed_lifecycle_nodes},
                            {'bond_timeout': 15.0},
                        ],
                    ),
                ]

    return log_messages + [GroupAction(actions=load_nodes)]


def generate_launch_description():
    """Declare Nav2 launch arguments and launch via launch_setup."""
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('lekiwi_navigation'), 'config', 'nav2', 'nav2.yaml',
            ]),
            description=(
                'Full path to the Nav2 parameters YAML file. '
                'Defaults to lekiwi_navigation/config/nav2/nav2.yaml.'
            ),
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='',
            description=(
                'Subdirectory under lekiwi_navigation/maps/ to load keepout/speed filter '
                'masks from (its filters/ subfolder). Empty disables both filters - the '
                'normal case while actively mapping, since there is no saved map yet.'
            ),
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from a simulator instead of system time.',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate the Nav2 lifecycle nodes on startup.',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level for all Nav2 nodes (info | debug | warn | error).',
        ),
        DeclareLaunchArgument(
            'mapping_only',
            default_value='false',
            description=(
                'true = skip the autonomous-navigation stack (controller_server, '
                'planner_server, behavior_server, bt_navigator, waypoint_follower, '
                'velocity_smoother, keepout/speed costmap filters). Keeps only '
                'collision_monitor (joystick safety-stop) and collision_toggle_node. '
                'Use for manual joystick-driven mapping runs.'
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
