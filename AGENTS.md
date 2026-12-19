# AutoNav collaboration rules

## Scope and learning

- Follow the user's explicit instructions and inspect existing work before edits.
- The canonical repository is /home/adeel/autonav_ws in Ubuntu-24.04 WSL.
- Treat the repository root as the colcon workspace; put ROS packages in src/.
- Explain each task's objective, relevant theory, interfaces and failure modes.
- Divide important robotics work into theory, implementation, and testing/analysis.
- Give Adeel meaningful implementation or analysis exercises; do not complete
  learner-owned work or mark understanding as demonstrated without evidence.
- Make small changes. Stop at milestone review gates until Adeel confirms readiness.
- Discuss major architecture, simulator, platform, dependency and scope changes.
- Do not install future-phase dependencies or create empty ROS packages in advance.

## Engineering

- Prefer Python initially; use type hints, explicit units and configurable parameters.
- Keep reusable algorithms independent of Webots device APIs.
- Keep educational experiments separate from operational robot components.
- Establish one publisher/authority per transform and one simulation clock source.
- Use simulation timestamps for robot data and document command-freshness policy.
- Never feed evaluation ground truth into navigation or state estimation.
- Define message, frame, QoS and timeout contracts when an interface is implemented.
- Consult official documentation before introducing ROS/simulator dependencies.
- Do not source old RoboNav overlays into this workspace.
- Preserve other projects and untracked work. Do not change global Git settings.
- Do not invent a Git identity, create a remote or publish work without instruction.

## Validation and records

- Run checks appropriate to the change; do not equate an empty build with working code.
- Record actual commands, results, limitations and provisional targets separately.
- Update the roadmap, relevant decisions, testing record and learning log.
- Use roadmap states: Not started, In progress, Implemented, Tested and validated.
- Track learner review separately from mechanical validation.
- Never represent simulation results as industrial hardware safety validation.

## Current boundary

Milestone 1.2 was explicitly authorized by Adeel and its integration proof is
implemented. Consult docs/TESTING.md for verified scope and shutdown limitations.
Learner review remains pending. Stop before milestone 1.3 until Adeel is ready.
