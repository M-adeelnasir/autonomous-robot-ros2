# Experiments

No AutoNav motion or navigation experiments have been run. ROS communication
and stationary bridge integration checks are recorded in TESTING.md.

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

## Stationary bridge observations — milestone 1.2

Remote model downloads stalled before controller startup. Local versioned assets
removed that runtime dependency. Subsequent testing exposed an orphaned upstream
driver, which the single-publisher check detected. A scoped process-group manager
then passed a regression test and two fresh live runs.

The final runs used a 32 ms timestep and ROS domain 183 on port 1235. Each checker
received three heartbeats at 0.032, 1.056 and 2.080 s, with step counts 1, 33 and 65,
plus 65 clock samples. Counts demonstrate progress, not transport throughput.
GUI was disabled in the first final run and enabled in the relaunch.

These are connection/lifecycle observations. No motion error, collision,
localization accuracy, real-time factor, CPU or memory benchmark is claimed.
