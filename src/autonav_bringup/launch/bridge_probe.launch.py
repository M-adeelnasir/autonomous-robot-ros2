"""Launch one isolated Webots integration fixture and its two controllers."""

from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.action import Action
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.utils import get_webots_home, WebotsVersion
from webots_ros2_driver.webots_launcher import WebotsLauncher

from autonav_simulation.network import resolve_controller_host


def _launch(context: LaunchContext) -> list[Action]:
    port = LaunchConfiguration("port").perform(context)
    if not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError("port must be an integer in [1, 65535]")
    host = resolve_controller_host(LaunchConfiguration("controller_host").perform(context))
    home = get_webots_home()
    version = WebotsVersion.from_path(home) if home else None
    if version is None or version.year != 2025 or version.release != "a":
        raise RuntimeError("This integration fixture requires installed Webots R2025a.")

    resources = Path(get_package_share_directory("autonav_simulation"))
    bridge_prefix = get_package_prefix("webots_ros2_driver")
    bridge_share = Path(get_package_share_directory("webots_ros2_driver"))
    webots = WebotsLauncher(
        world=str(resources / "worlds" / "bridge_probe.wbt"),
        gui=LaunchConfiguration("gui"),
        mode=LaunchConfiguration("mode"),
        port=port,
    )
    # The upstream helper reads the DNS resolver as the Windows host IP. Use
    # its actual controller executable with an explicit gateway/override instead.
    driver = ExecuteProcess(
        cmd=[
            str(
                Path(get_package_prefix("autonav_simulation"))
                / "lib" / "autonav_simulation" / "managed_controller"
            ),
            str(bridge_share / "scripts" / "webots-controller"),
            "--robot-name=autonav_pioneer",
            "--protocol=tcp",
            "--ip-address=" + host,
            "--port=" + port,
            "ros2", "--ros-args",
            "-p", "robot_description:=" + str(resources / "config" / "bridge_probe.urdf"),
            "-p", "use_sim_time:=true",
        ],
        additional_env={"WEBOTS_HOME": bridge_prefix},
        output="screen",
    )
    supervisor = Node(
        package="webots_ros2_driver",
        executable="ros2_supervisor.py",
        namespace="Ros2Supervisor",
        remappings=[("/Ros2Supervisor/clock", "/clock")],
        additional_env={
            "WEBOTS_HOME": bridge_prefix,
            "WEBOTS_CONTROLLER_URL": f"tcp://{host}:{port}/Ros2Supervisor",
        },
        output="screen",
        respawn=False,
    )
    shutdown_handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=action,
                on_exit=[EmitEvent(event=Shutdown(reason=f"{label} exited"))],
            )
        )
        for label, action in [
            ("Webots", webots), ("Pioneer controller", driver), ("Supervisor", supervisor)
        ]
    ]
    return [
        *shutdown_handlers,
        LogInfo(msg=f"AutoNav fixture: Windows Webots endpoint {host}:{port}"),
        webots, supervisor, driver,
    ]


def generate_launch_description() -> LaunchDescription:
    """Expose the few configuration values needed for this proof."""
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="1235"),
        DeclareLaunchArgument(
            "controller_host", default_value="auto",
            description="Windows IPv4 override; auto uses the WSL default gateway.",
        ),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("mode", default_value="realtime", choices=["realtime", "pause"]),
        OpaqueFunction(function=_launch),
    ])
