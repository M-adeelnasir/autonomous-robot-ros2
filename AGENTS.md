# AutoNav — learner-owned implementation

## Current user instruction takes priority

Adeel requested removal of the generated ROS integration because he did not
understand the implementation and wants to build the connection himself.

Default to INSTRUCTIONS ONLY for development. Do not create or edit source,
configuration, packages or tests; install dependencies; run builds; or implement
steps on Adeel's behalf unless he explicitly requests that specific action.
Read-only inspection and code/output review are appropriate when requested.
An agreement to learn the next milestone is not authorization to implement it.

Before each meaningful step:
1. Explain what it accomplishes and why it is needed, using simple language.
2. Explain the relevant files, concepts and expected result.
3. Provide one small step for Adeel to perform himself.
4. Wait for his result; review it before giving the next implementation step.

Do not overwhelm him with the full project or silently complete exercises.
Record understanding only when supported by his explanations or work.

## Workspace and preserved design

Canonical repository: /home/adeel/autonav_ws in Ubuntu-24.04 WSL.
Keep the Pioneer world, robot models, textures, floor, lighting and camera.
The standalone world is src/autonav_simulation/worlds/pioneer_base.wbt.
That directory contains data assets only; no AutoNav ROS packages currently exist.
The prior integration remains in Git history; do not restore it automatically.
Preserve Adeel's untracked editor settings and other projects.

## Engineering when a specific implementation action is authorized

Inspect existing files and applicable instructions first. Prefer Python initially.
Keep reusable algorithms independent of simulator APIs. Use explicit units,
timestamps, coordinate frames, interface/QoS contracts and failure handling.
Consult official documentation before introducing dependencies.
Make small changes and validate only the scope actually changed.
Do not claim simulation, algorithms or learning are validated without evidence.
Keep planned work, verified results and historical/removed work distinct.
Do not change global Git settings, invent an identity, create a remote or publish
without instruction. Preserve Git history and use scoped, reviewable changes.

## Current boundary

The learner-built prototype now includes motion control, odometry, sonar,
a latched obstacle guard and source-path ROS launch. Read docs/ROADMAP.md
and docs/LEARNING_LOG.md for verified status and remaining limitations.
Development remains instructions-only unless a specific action is delegated.

## Comment review before commits

Adeel requested concise comments explaining the purpose of each learner-authored
code/configuration file and important intent, units, coordinate frames and timing.
Before each commit, review uncommitted changes and add missing useful comments;
do not comment every obvious line. Comment-only edits are authorized for this
review; behavioral implementation remains instructions-only unless explicitly
requested. Preserve upstream robot models, assets and user editor settings.

Commit completed, reviewed steps after Adeel confirms understanding (for
example, 'understood'). Test success or 'move next' alone does not replace
that confirmation. Maintain important comments before each authorized commit. RViz GUI saves may remove YAML
comments: reapply useful comments after the learner saves and before committing.
Do not claim unsaved GUI settings are included in a commit.
