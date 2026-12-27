# Commands: what to run, and when

Run everything from the workspace folder:

```bash
cd ~/autonav_ws
```

`./autonav help` shows a short list. The script loads ROS for you, so you don't
need to type any `source` commands.

## Build a map from start to finish

**Before you start, in Webots:** open `warehouse.wbt`, reload the world, and press
**Real-time**. If Webots is paused, nothing moves and no data arrives.

```bash
# Only after changing code: copy it to where ROS runs it from.
./autonav build
```

```bash
# Terminal 1: start the robot, sensor fusion and RViz. Leave it running.
# Wait for "You can drive now." before you drive.
./autonav robot
```

```bash
# Terminal 2: start building a map. Leave it running.
# Start it before you drive, or it misses the first part of the room.
./autonav mapper
```

```bash
# Terminal 3: drive through the aisle for 32 seconds.
./autonav forward 32

# Then save the map. You should see success=True.
# This replaces the older map in the maps folder.
./autonav save-map
```

When you finish, press **Ctrl+C** in terminals 1 and 2.

## The distribution centre world

`distribution_center.wbt` is a larger and more realistic hall. Its two ends look
different, so a LiDAR scan fits only one place. Home, pickup and delivery have the same
map positions as in `warehouse.wbt`, so `mission` works in both worlds.

It has its own map, so type this in **every** terminal before the other commands:

```bash
export AUTONAV_MAP=distribution_center
```

Then build the map as above; the same 32 second drive is enough. Without this line the
commands use the `warehouse` map, and `save-map` replaces it.

To block the aisle for an obstacle test, move the red `box` to x 2.3, y 0 in Webots.

## Record a drive and test the localization on it

A recording holds the wheels, the gyro, the LiDAR and the true position from Webots. Every
localization method is then tested on exactly the same drive. The true position is only for
scoring; the robot never drives by it. Only `distribution_center.wbt` has it.

```bash
# Terminals 1 to 4: robot, localize, plan, follow. Terminal 6, with the robot still:
./autonav record mission1
```

Wait for "You can drive now.", run `./autonav mission` in terminal 5, and press **Ctrl+C**
in terminal 6 at the end. The file goes to the `recordings` folder, which Git ignores.

```bash
# Works without Webots and without the robot. Leave out the name to test all recordings.
./autonav compare mission1
```

Each recording is tested twice: as recorded, and with worse wheels, because the wheels in
Webots are almost perfect and real ones are not. The wheel errors are chosen values at the
top of `evaluation/drive_recording.py`.

The hard tests add slipping wheels, a noisy LiDAR and wrong starting positions to one
recording. They keep the processor busy for about five minutes:

```bash
./autonav hard-tests mission1
```

## Carry the robot away while it drives

Open `distribution_center.wbt`, press Real-time, and type
`export AUTONAV_MAP=distribution_center` in every terminal first.

```bash
./autonav robot      # Terminal 1
./autonav localize   # Terminal 2
./autonav plan       # Terminal 3
./autonav follow     # Terminal 4: also turns a lost robot, so that it can look around
./autonav view       # Terminal 5: shows the guesses while it searches
```

In Webots, click the robot, hold Shift and drag it with the left mouse button to another
free place. After about 2 s Terminal 2 says `LOST`, the robot turns on the spot, and
Terminal 2 says `FOUND`. It has forgotten its goal, so send a new one.

## Watch the particle filter find the robot

Open `distribution_center.wbt` in Webots and press Real-time. Type
`export AUTONAV_MAP=distribution_center` in every terminal first.

```bash
./autonav robot            # Terminal 1
./autonav particles lost   # Terminal 2: guesses everywhere on the map
./autonav view             # Terminal 3: every yellow arrow is one guess
./autonav turn 14          # Terminal 4: the robot looks around and the guesses close in
```

The blue arrow is the true position from Webots. The filter never reads it. Until the
filter is sure, RViz draws a white robot at the origin and shows errors for the robot,
because nobody knows yet where it is. RViz shows 2000 of the 10000 guesses.

To see it again, press Ctrl+C in terminal 2 and start it again. The robot can stay where it
is. Without `lost`, the robot must start at home, as for `localize`.

## Which command do I need?

| I want to... | Command |
|---|---|
| Use code I just changed | `./autonav build`, then restart that program |
| Start the robot | `./autonav robot` |
| Start a map | `./autonav mapper` |
| Drive forward for 10 seconds | `./autonav forward 10` |
| Drive backward for 5 seconds | `./autonav back 5` |
| Turn left for 10 seconds | `./autonav turn 10` |
| Save the map | `./autonav save-map` |
| Find the robot on the saved map | `./autonav locate` |
| Follow the robot on the saved map | `./autonav localize` (not together with the mapper) |
| Start without knowing where the robot is | `./autonav localize lost` |
| Follow the robot with only the particle filter | `./autonav particles` (instead of `localize`) |
| Find a lost robot with only the particle filter | `./autonav particles lost` |
| Plan safe paths | `./autonav plan` (needs the localizer) |
| Drive along each new path | `./autonav follow` (needs the planner) |
| Plan a path to a place on the map; the robot drives there if `follow` is running | `./autonav goal 4.0 -1.75` |
| Run one delivery: pickup, delivery, home | `./autonav mission` (needs the follower) |
| Record a drive with the true position | `./autonav record <name>` (needs the robot) |
| Test the localization methods on recordings | `./autonav compare` |
| See the saved map and the planned path in RViz | `./autonav view` (needs the localizer) |
| Test the methods when something goes wrong | `./autonav hard-tests <name>` |
| Check the EKF and particle filter code | `./autonav test` (needs `python3-pytest`) |
| See what is running | `./autonav status` |

**Be careful with `back`:** the robot has no safety stop behind it and can climb
a wall. Keep it short.

## When to restart what

| What happened | What to do |
|---|---|
| You changed code | Build, then restart the program you changed |
| You reloaded the Webots world | Restart the robot **and** the mapper |
| You restarted the robot | Reload the world first, then restart the mapper too |
| The robot says "obstacle ahead, forward motion blocked" | Move the obstacle, or turn the robot away; no restart is needed |

## If something goes wrong

| Problem | Likely cause |
|---|---|
| Nothing moves and RViz is empty | Webots is paused: press Real-time |
| "waiting for service to become available" | The mapper isn't running, or is an old version: build and restart it |
| "files changed after the last build" | Run `./autonav build` and restart |
| "already running" | An old program is still open: press Ctrl+C in its terminal |

## The full commands behind the short ones

These do the same thing without the script. Each new terminal needs this first:

```bash
source /opt/ros/jazzy/setup.bash
source ~/autonav_ws/install/setup.bash
```

```bash
# build (run it in ~/autonav_ws)
colcon build --packages-select autonav_simulation

# robot
ros2 launch autonav_simulation demo.launch.py fusion:=true \
  windows_ip:=$(ip route show default | awk '{print $3}')

# mapper
ros2 run autonav_simulation mapper.py --ros-args -p use_sim_time:=true

# forward 32
timeout --signal=INT 32s ros2 topic pub --rate 10 \
  /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}, angular: {z: 0.0}}"

# save-map
ros2 service call /autonav/save_map std_srvs/srv/Trigger
```
