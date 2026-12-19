# Current architecture

## Present working tree

Only simulator design assets remain under src/autonav_simulation:

- worlds/pioneer_base.wbt: floor, camera, lighting and one Pioneer robot.
- protos/pioneer3: unchanged upstream R2025a robot/sensor models and textures.
- protos/pioneer3/SOURCES.json: original asset URLs and checksums.

Windows Webots can open this world through the WSL shared filesystem.
The Pioneer controller is "<none>". The extra ROS supervisor object was removed.
There are no current AutoNav ROS nodes, topics, services, actions or packages.

The autonav_simulation directory is an organizational folder at present,
not a registered ROS package. Its name does not make it executable.

## Next architecture work belongs to the learner

Adeel will construct the ROS connection himself with step-by-step instruction.
Before introducing any file, explain its purpose, execution location and inputs/
outputs. Add only the component needed for the current learning step.

The earlier bridge, startup, heartbeat, checker and process-manager implementation
was removed intentionally. Its code remains in Git history for recovery; do not
copy it back as a shortcut.

The long-term direction remains a modular warehouse AMR. No current navigation,
localization or mission capability is claimed.
