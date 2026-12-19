# Engineering decisions

## Retain the agreed foundation

Use /home/adeel/autonav_ws in Ubuntu-24.04 as the canonical repository.
Keep Windows Webots R2025a and the existing ROS 2 Jazzy installation.
The initial robot remains Pioneer 3-DX. The future use case remains simulated
tote transport between fixed pickup and delivery stations.

## Learner-requested reset

Adeel explicitly requested removal of all generated connection code while
preserving the simulation, robot and design. Remove current ROS packages,
launch/configuration/runtime/test code and generated build/install/log output.
Preserve robot/model/texture bytes and Adeel's editor settings.

Retain the scene as worlds/pioneer_base.wbt, with the corrected camera, floor
and lighting. Use controller "<none>" and remove the ROS supervisor helper so
the scene opens independently of a ROS connection.

Keep Git history rather than rewriting it. Earlier implementation and evidence
remain available in commits d46b504 and 067a48c. Installed system packages are
left available; no dependency uninstall is part of this source-code reset.

## Learning ownership

The assistant explains each step before implementation. Adeel creates the files,
runs the commands and investigates results. The assistant reviews and teaches.
Specific requests to perform a particular action remain possible; general
readiness to learn is not permission to implement the milestone.
