"""Ground-truth follow-me runtime stack for the K9 simulator.

Start this after the robot simulation is running (or use follow_gt_eval.py).
It wires the follow controller through the production command path:

  follow_controller -> /k9/follow/cmd_vel -> twist_mux -> collision_monitor
  -> drive_safety_gate -> /diff_drive_controller/cmd_vel

A small sim-only /spin action server lets stationary TURN_ABOUT/TURN_LEFT/
TURN_RIGHT commands use the same Nav2 action interface as the real robot.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = Path(get_package_share_directory('k9_ros2_nav'))
    runtime_params = {'use_sim_time': True}

    safety_ready = Node(
        package='k9_nav_tuning',
        executable='sim_safety_ready.py',
        name='sim_safety_ready',
        output='screen',
        parameters=[runtime_params],
    )

    def start_command_path(event, _context):
        if event.returncode != 0:
            return [
                LogInfo(msg='simulated cliff stream did not become ready; '
                            'not starting the command path'),
                EmitEvent(event=Shutdown(
                    reason='simulated cliff stream not ready'
                )),
            ]
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(nav_share / 'launch' / 'command_path.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'collision_config': str(
                        nav_share / 'config' / 'drive_collision_sim.yaml'
                    ),
                    'collision_scan_input_topic': '/k9/sim/safety_scan',
                    'collision_scan_output_topic': '/k9/safety_scan',
                    'gate_startup_timeout_s': '10.0',
                }.items(),
            ),
        ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'follow_person',
            default_value='true',
            description=(
                'Sync the simulated target to the Gazebo person obstacle '
                '(follow worlds only).'
            ),
        ),
        DeclareLaunchArgument(
            'gazebo_world',
            default_value='k9_doorway',
            description='Gazebo world name for the follow person set_pose service.',
        ),
        DeclareLaunchArgument(
            'route_name',
            default_value='open_room',
            description=(
                'Ground-truth follow route: open_room, hard_corners, '
                'hard_left, hard_right, turn_left_standing or '
                'turn_right_standing.'
            ),
        ),
        DeclareLaunchArgument(
            'self_return_range_m',
            default_value='0.35',
            description='LD06 self-return cutoff (m) for sim safety scan and risk.',
        ),
        Node(
            package='k9_nav_tuning',
            executable='sim_safety_inputs.py',
            name='sim_safety_inputs',
            output='screen',
            parameters=[runtime_params, {
                'scan_min_range_m': ParameterValue(
                    LaunchConfiguration('self_return_range_m'),
                    value_type=float,
                ),
                'mask_follow_target': ParameterValue(
                    LaunchConfiguration('follow_person'),
                    value_type=bool,
                ),
                'target_mask_radius_m': 0.55,
            }],
        ),
        safety_ready,
        RegisterEventHandler(
            OnProcessExit(
                target_action=safety_ready,
                on_exit=start_command_path,
            )
        ),
        Node(
            package='k9_nav_tuning',
            executable='follow_target_sim.py',
            name='follow_target_sim',
            output='screen',
            parameters=[runtime_params, {
                'auto_start': False,
                'rate_hz': 50.0,
                'uwb_rate_hz': 5.0,
                'publish_target_pose': False,
                'route_name': LaunchConfiguration('route_name'),
                'uwb_model': 'survey_006',
                'range_sigma_m': 0.03,
                'right_pocket_offset_m': 0.20,
                'seed': 7,
                'move_gazebo_model': ParameterValue(
                    LaunchConfiguration('follow_person'), value_type=bool
                ),
                'gazebo_world': LaunchConfiguration('gazebo_world'),
                'gazebo_model': 'follow_target_person',
                'gazebo_pose_timeout_ms': 100,
                'gazebo_pose_rate_hz': 20.0,
            }],
        ),
        Node(
            package='k9_tracker_pkg',
            executable='uwb_position_node',
            name='uwb_position_node',
            output='screen',
            parameters=[runtime_params],
        ),
        Node(
            package='k9_ros2_nav',
            executable='follow_target_provider',
            name='follow_target_provider',
            output='screen',
            parameters=[runtime_params],
        ),
        Node(
            package='k9_nav_tuning',
            executable='sim_spin_server.py',
            name='sim_spin_server',
            output='screen',
            parameters=[runtime_params],
        ),
        Node(
            package='k9_bt_pkg',
            executable='k9_bt',
            name='k9_bt',
            output='screen',
            emulate_tty=True,
            parameters=[runtime_params, {
                # Publish heel goals at the target-stream rate so a 1.2 m/s
                # person does not leave a 5-10 cm stale goal between 20 Hz
                # updates; the tree itself still ticks at its normal rate.
                'follow_me.heel_publish_rate_hz': 50.0,
                'follow_me.right_offset_m': 0.75,
            }],
        ),
        Node(
            package='k9_ros2_nav',
            executable='follow_controller',
            name='follow_controller',
            output='screen',
            parameters=[runtime_params, {
                'open_speed_mps': 1.30,
                'restricted_speed_mps': 0.20,
                'open_clearance_m': 2.20,
                'restricted_clearance_m': 1.60,
                'open_confirm_s': 0.50,
                'stationary_speed_mps': 0.30,
                'target_velocity_tau_s': 0.20,
                'goal_velocity_window_s': 0.15,
                'goal_velocity_tau_s': 0.10,
                'turn_safety_margin_m': 0.20,
                'person_brake_clearance_m': 0.25,
                'position_gain_s_inv': 2.2,
                'self_min_range_m': ParameterValue(
                    LaunchConfiguration('self_return_range_m'),
                    value_type=float,
                ),
            }],
        ),
    ])
