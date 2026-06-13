# SN15 Patrol Points

Edit `default_patrol.txt` to define the route used by `sn15_patrol_mission`.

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
