# SN15 Patrol Points

Edit `default_patrol.txt` to define the route used by `sn15_patrol_mission`.
For the service-bot workflow, edit `service_points.txt`.

Each waypoint is in the map frame. The simplest format is one `x y` pair per
line:

```text
0.0 0.0
1.25 -0.40
2.00 -0.40
```

You can also add yaw or names:

```text
home 0.0 0.0 0.0
front_counter 1.25 -0.40 1.57
```

The patrol node sends one Nav2 `NavigateToPose` goal at a time and loops when
`loop=true`.

## Service Points

Use RViz `Publish Point`, read `/clicked_point`, and copy `point.x` and
`point.y` into `service_points.txt`.

```text
frame_id=map
loop=false
mode=table_counter
home=kitchen
counter=counter

kitchen 0.0 0.0 0.0
counter 1.25 -0.40 0.0
table 2.00 -0.40 0.0
```

With `mode=table_counter`, service commands can run four trip modes:

```text
mode1: one selected table -> wait 30 seconds -> counter -> wait 30 seconds -> kitchen
mode2: selected tables -> wait 30 seconds at each table -> counter -> wait 30 seconds -> kitchen
mode3: one selected table -> wait 30 seconds -> kitchen
mode4: selected tables -> wait 30 seconds at each table -> kitchen
```

The same points can also run as continuous patrol. Patrol mode loops through the
defined points until stopped. If a service command is sent while patrol is
running, patrol is interrupted, the selected service mode runs, and patrol
resumes after the service route finishes.

Start continuous patrol:

```bash
ros2 topic pub --once /sn15_patrol_mission/go_to std_msgs/msg/String "{data: patrol}"
```

Stop the current patrol or service route:

```bash
ros2 topic pub --once /sn15_patrol_mission/go_to std_msgs/msg/String "{data: stop}"
```

You can also use the ROS services directly:

```bash
ros2 service call /sn15_patrol_mission/start std_srvs/srv/Trigger
ros2 service call /sn15_patrol_mission/stop std_srvs/srv/Trigger
```

For multiple tables, name them `table1`, `table2`, ... `table10`. The mission
uses the contiguous prefix that exists, so defining `table1` through `table5`
runs the first five tables and defining `table1` through `table10` runs all ten.

Mode 1 sends one selected table, then counter, then kitchen:

```bash
ros2 topic pub --once /sn15_patrol_mission/go_to std_msgs/msg/String "{data: 'mode1:table1'}"
```

Mode 2 sends selected tables in your chosen order, then counter, then kitchen:

```bash
ros2 topic pub --once /sn15_patrol_mission/go_to std_msgs/msg/String "{data: 'mode2:table1,table3'}"
```

Mode 3 sends one selected table, then kitchen:

```bash
ros2 topic pub --once /sn15_patrol_mission/go_to std_msgs/msg/String "{data: 'mode3:table1'}"
```

Mode 4 sends selected tables in your chosen order, then kitchen:

```bash
ros2 topic pub --once /sn15_patrol_mission/go_to std_msgs/msg/String "{data: 'mode4:table4 with table10'}"
```

Plain `table1` still defaults to mode 1. Plain `table1,table3` and
`all_tables` still default to mode 2. Use `mode4:all_tables` to run every
defined table and return straight to kitchen without visiting counter.
