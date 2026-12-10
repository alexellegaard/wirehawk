import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    gazebo_pkg = get_package_share_directory('wirehawk_gazebo')
    control_pkg = get_package_share_directory('wirehawk_control')

    world = LaunchConfiguration('world')
    backend = LaunchConfiguration('backend')
    # Measurement noise (sigma) added to the sim feedback. Launch-time tunable;
    # default 0 = exact echo (unchanged behaviour).
    noise_sigma = LaunchConfiguration('noise_sigma')
    # cdpr_params_<world>.yaml, calibrated to the matching world's anchor layout
    params_file = [control_pkg, '/config/cdpr_params_', world, '.yaml']

    # Which state/motors the controller loop closes on:
    #   sim  -> /sim/state/motors  (sim bridge echo)
    #   real -> /real/state/motors (real EtherCAT bridge actual feedback)
    # The logger records BOTH regardless of this choice.
    state_topic = PythonExpression([
        "'/sim/state/motors' if '", backend, "' == 'sim' else '/real/state/motors'"
    ])

    # Startup-race guard: backend:=real holds (publishes nothing) until the first
    # feedback arrives; backend:=sim publishes home first (its bridge only echoes).
    hold_until_feedback = PythonExpression([
        "'True' if '", backend, "' == 'real' else 'False'"
    ])
    # Torque tension feedback only exists on the real backend (the sim bridge
    # publishes torque=0). Derive the enable flag from the backend so the
    # controller falls back to the geometric correction under backend:=sim.
    slack_torque_enable = PythonExpression([
        "'True' if '", backend, "' == 'real' else 'False'"
    ])

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'sim.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    # Low-level controller: /cmd_vel -> cable lengths. Always running.
    cdpr_node = Node(
        package='wirehawk_control',
        executable='cdpr_node',
        name='cdpr_node',
        parameters=[params_file, {'hold_until_feedback': hold_until_feedback,
                                  'slack_torque_enable': slack_torque_enable}],
        remappings=[('state/motors', state_topic)],
        output='screen'
    )

    # Always-on logger: records cmd/motors + sim + real motor state to
    # timestamped CSVs so every run is captured without manual steps.
    motor_logger = Node(
        package='wirehawk_control',
        executable='motor_logger',
        name='motor_logger',
        output='screen'
    )

    # Sim bridge: stands in for the EtherCAT bridge. Consumes cdpr_node's
    # cmd/motors (counts), drives the Gazebo cable lengths, and returns
    # state/motors (counts) so the controller loop closes on the sim backend.
    sim_bridge = Node(
        package='wirehawk_gazebo_bridge',
        executable='sim_bridge',
        name='sim_bridge',
        parameters=[{'noise_sigma': noise_sigma}],
        remappings=[('state/motors', '/sim/state/motors')],
        output='screen'
    )

    # NOTE: trajectory_planner and keyboard_teleop are ALTERNATIVE /cmd_vel
    # sources (goal-based vs manual) and must NOT run at the same time — the
    # planner holds its initial pose and would cancel teleop input. Launch them
    # manually:
    #   ros2 run wirehawk_control keyboard_teleop --ros-args \
    #       --params-file <install>/share/wirehawk_control/config/cdpr_params_<world>.yaml
    #   ros2 run wirehawk_control trajectory_planner --ros-args \
    #       --params-file <install>/share/wirehawk_control/config/cdpr_params_<world>.yaml

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='20x20_3m',
                              description='World variant: 20x20_3m, 20x20_5m, 40x40_3m, 70x70_3m, 70x70_5m'),
        DeclareLaunchArgument('backend', default_value='sim',
                              description="Controller feedback source: 'sim' (sim bridge) or 'real' (EtherCAT bridge)"),
        DeclareLaunchArgument('noise_sigma', default_value='0.0',
                              description='Gaussian noise std dev (sigma) on the sim feedback [m]'),
        sim_launch,
        cdpr_node,
        motor_logger,
        sim_bridge
    ])
