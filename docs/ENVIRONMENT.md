# Environment

The agreed development arrangement remains Windows Webots and Ubuntu-24.04 WSL2
with ROS 2 Jazzy and Python 3.12. The canonical repository is
/home/adeel/autonav_ws.

The source reset does not uninstall ROS, Webots, the installed bridge or their
dependencies. They remain available for Adeel's future manual integration.
The earlier environment inventories are recoverable in Git history.

Build/install/log artifacts from the removed AutoNav integration were targeted
for removal. Existing user editor configuration is preserved. Use a fresh Ubuntu
terminal for future ROS work so it does not retain environment variables from
the deleted AutoNav install overlay.

No new dependency installation or system configuration change is part of reset.
