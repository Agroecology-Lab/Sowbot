"""Start the cmd_vel -> ArduPilot MAVLink bridge.

Opt-in: nothing else launches it, and the legacy ESP32/Lizard driver path also consumes
cmd_vel. Run one controller path at a time. The connection comes from the environment:

    MAVLINK_ENDPOINT   serial device or connection string (required, no default)
    MAVLINK_BAUD       defaults to 115200; must match SERIALn_BAUD on the flight controller

RTCM3 corrections are read from the rtcm_topic argument (default rtcm, what ntrip_client publishes)
and sent on as GPS_RTCM_DATA.

MAVLINK_ALLOW_ARM=true (or the allow_arm_from_ros argument) lets the fc/arm and fc/set_guided
services act. Default false; fc/disarm always works.

publish_tf (default true) makes the bridge the owner of odom -> base_link, from the flight
controller's EKF3 pose. Set it false if another node owns that edge.

Limits below are starting values: measure the real stopping distance and turn rate.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Build the bridge launch description with configurable limits, timeouts and TF publishing.

    publish_tf defaults to true here and can be disabled if another node owns
    the odom to base_link transform.
    """
    arguments = {
        'cmd_vel_timeout_s': ('0.5', float),
        'max_linear_x_mps': ('1.6', float),
        'max_angular_z_radps': ('1.0', float),
        'fc_heartbeat_timeout_s': ('3.0', float),
        'require_fc_heartbeat': ('true', bool),
        'rtcm_topic': ('rtcm', str),
        'publish_tf': ('true', bool),
        'allow_arm_from_ros': (EnvironmentVariable('MAVLINK_ALLOW_ARM', default_value='false'), bool),
    }
    declarations = [DeclareLaunchArgument(name, default_value=default)
                    for name, (default, _) in arguments.items()]
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                  for name, (_, kind) in arguments.items()}
    return LaunchDescription([
        *declarations,
        Node(
            package='devkit_mavlink_bridge',
            executable='mavlink_bridge_node',
            name='devkit_mavlink_bridge_node',
            output='screen',
            parameters=[parameters],
        ),
        # fc/* -> /gnss/fix for the UI and map anchoring (EKF3, else GPS1, else GPS2).
        Node(
            package='devkit_mavlink_bridge',
            executable='gnss_relay_node',
            name='gnss_relay',
            output='screen',
        ),
    ])
