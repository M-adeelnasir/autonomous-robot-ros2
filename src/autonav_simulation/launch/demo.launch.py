# Start the existing controller and optionally RViz from one ROS launch command.
# Webots must already have the world open and be in Real-time mode.

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Resolve files relative to this launch file rather than the terminal directory.
    simulation_dir = Path(__file__).resolve().parents[1]
    controller_file = (
        simulation_dir / "controllers" / "robot_controller" / "robot_controller.py"
    )
    rviz_file = simulation_dir / "rviz" / "pioneer_odometry.rviz"
    urdf_file = simulation_dir / "urdf" / "pioneer_visual.urdf"

    windows_ip = LaunchConfiguration("windows_ip")
    stop_distance = LaunchConfiguration("stop_distance_m")
    fusion = LaunchConfiguration("fusion")

    controller = ExecuteProcess(
        cmd=[
            "/usr/bin/python3",
            "-u",
            str(controller_file),
            # Forward the launch setting into the controller's ROS parameter.
            "--ros-args",
            "-p",
            ["stop_distance_m:=", stop_distance],
            "-p",
            ["use_fusion:=", fusion],
        ],
        output="screen",
        additional_env={
            # Locate the Linux controller libraries and select the Windows robot.
            "WEBOTS_HOME": "/opt/ros/jazzy",
            "WEBOTS_CONTROLLER_URL": [
                "tcp://", windows_ip, ":1234/autonav_pioneer"
            ],
        },
        # Restarting would clear the obstacle latch, so require a deliberate restart.
        respawn=False,
        on_exit=[Shutdown(reason="AutoNav controller exited")],
    )

    # Publish the URDF text on /robot_description so RViz needs no file path.
    robot_description = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{
            # Keep the XML as plain text rather than letting launch parse it as YAML.
            "robot_description": ParameterValue(
                urdf_file.read_text(), value_type=str
            ),
            "use_sim_time": True,
        }],
        output="screen",
    )

    # Runs only with fusion:=true and then places the robot instead of the controller.
    fused_odometry = Node(
        package="autonav_simulation",
        executable="fused_odometry.py",
        name="autonav_fused_odometry",
        parameters=[{"publish_tf": True}],
        condition=IfCondition(fusion),
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(rviz_file)],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "stop_distance_m",
            default_value="0.35",
            description="Sonar stop threshold in metres, for example 0.50.",
        ),
        DeclareLaunchArgument(
            "fusion",
            default_value="false",
            description="Place the robot with wheels and gyro; needs warehouse.wbt.",
        ),
        DeclareLaunchArgument(
            "windows_ip",
            description="Windows host address reachable from Ubuntu",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Open RViz alongside the controller",
        ),
        controller,
        robot_description,
        fused_odometry,
        rviz,
    ])
