# Roadmap

Status vocabulary: Not started, In progress, Implemented, Tested and validated.
Track learner review separately. Historical removed code is not current capability.

## Phase 1

| Item | Current state | Learning state |
|---|---|---|
| 1.1 Git and project records | Tested and validated at foundation | Review continues as needed |
| Retained Pioneer scene | Implemented; standalone GUI opening is the next learner check | Adeel to inspect world/model/camera |
| 1.2 ROS–Webots connection | Not started in the reset working tree | Adeel will implement it himself |
| 1.3 Robot model/frames/devices | Not started | Explain before implementation |
| 1.4 Warehouse world | Not started | Retained scene is a small base, not a warehouse |
| 1.5 Measured movement | Not started | No motor-control code remains |

The previous generated integration was intentionally removed. It must not be
marked complete based on old test results. Adeel requested instructions-only
development, one small explained step at a time.

## Immediate next step

Adeel opens worlds/pioneer_base.wbt in Windows Webots and confirms that the
Pioneer and floor are visible. Explain that world file before creating ROS code.
Then agree on the first small manual integration step and wait for its result.

## Later direction

Sensors/motion → state estimation → mapping/localization → navigation →
reliability → missions → monitoring → expanded benchmarks.
RL, fleet coordination and physical deployment remain future extensions.
