# Experiments

No AutoNav robot experiments have been run. The ROS communication smoke check
is recorded in TESTING.md and is not a navigation experiment.

## Record each future experiment

Include the purpose, Git revision, software versions, world/model/configuration,
initial pose, scenario identifier, random seed where relevant, simulation
timestep, real-time factor, command schedule and number of repetitions.

Define every metric's units, timestamp source and reference frame. State how
ground truth was captured and aligned. Record failures and exclusions explicitly.
Keep raw bags in ignored recordings/ or bags/ directories and commit small
reviewed summaries/configurations instead of large recordings.

## Planned first motion experiment

After the robot and warehouse milestones:

- Run a 2 m straight motion and a 90° rotation, three repeats each.
- Record commanded motion and simulator ground truth.
- Measure endpoint position/heading errors, elapsed simulation time and contacts.
- Record real-time factor, CPU and memory with the sampling method.
- Check command-stream loss separately from explicitly sending a zero command.

Initial targets are documented in ROADMAP.md. They are provisional and must not
be reported as results. Encoder-based odometry comparisons begin when encoders
and odometry are implemented.
