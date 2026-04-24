# Team 15 Pioneer Part 2

This workspace is for AUTO4508 Part 2 on the Pioneer robot.

It contains:

- `ariaNode`: supplied C++ ROS 2 bridge from `/cmd_vel` to the Pioneer through AriaCoda.
- `team15_part2`: GPS waypoint mission controller with lidar safety, joystick mode switching, marker/object photos, and journey summaries.

## WSL Location

The runnable copy is placed in:

```bash
/home/dhruv/pioneer_container/ros2_ws
```

## Start The Container

From WSL:

```bash
cd ~/pioneer_container
./run_team15_container.sh
```

Inside the container:

```bash
cd /root/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Check Robot Topics

Before autonomous driving, verify the real topic names:

```bash
ros2 topic list
ros2 topic echo /fix
ros2 topic echo /scan
ros2 topic echo /joy
ros2 topic hz /camera/image_raw
```

The mission launch includes a GPS NMEA bridge that reads `/dev/ttyACM0` and publishes
`/fix`. If `/fix` is present but still has no latitude/longitude, move the robot outside
and wait for the GPS receiver to acquire a valid fix.

If the names differ, edit:

```bash
src/team15_part2/config/mission.yaml
```

## Add GPS Waypoints

Edit `waypoints_flat` in `src/team15_part2/config/mission.yaml`.

Format:

```yaml
waypoints_flat: [
  -31.12345678, 115.12345678,
  -31.12346678, 115.12346678,
  -31.12347678, 115.12347678
]
```

The robot automatically records its starting GPS position as home and returns to it after the last waypoint.

## Run The System

Terminal 1, connect to Pioneer base:

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 run ariaNode ariaNode -rp /dev/ttyUSB0
```

Terminal 2, joystick:

```bash
ros2 run joy joy_node
```

Terminal 3, mission:

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
ros2 launch team15_part2 part2_mission.launch.py
```

## Controls

- Auto mode uses `auto_button_index` from `src/team15_part2/config/mission.yaml` (currently `X`, button index `0`).
- Manual mode uses `manual_button_index` from `src/team15_part2/config/mission.yaml` (currently `O`, button index `1`).
- Dead-man uses `deadman_axis_indices` from the YAML config (currently axes `2` and `5`).
- Manual drive uses axis `1` for forward/backward and axis `3` for turning.

Check the actual indices with:

```bash
ros2 topic echo /joy
```

Then update `auto_button_index`, `manual_button_index`, and `deadman_axis_indices` in the YAML config if needed. The physical button labels vary between Xbox, PS-style, and generic USB pads, so trust the `/joy` message over printed controller icons.

## Output

Photos and journey logs are saved in:

```bash
/root/ros2_ws/captured_objects
```

At the end of the mission, the node writes:

- `journey_summary_*.json`
- `journey_summary_*.csv`

## Important Safety Notes

Keep the robot on blocks for the first motor test. Confirm:

1. `/cmd_vel` reaches `ariaNode`.
2. Releasing the dead-man switch stops the robot.
3. Lidar stop distance works with a person/object in front.
4. Manual mode can take over immediately.
