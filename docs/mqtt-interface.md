# MQTT interface

All payloads are JSON, sent with QoS 0 and without the retain flag. `t_mono` is simulation time in seconds. Angles are in radians, counter-clockwise positive.

| Topic | Publisher | Subscriber | Rate |
|---|---|---|---|
| `nav/sim/pose` | controller | mapper | 15.6 Hz |
| `nav/sim/lidar/front` | controller | mapper | 15.6 Hz |
| `nav/sim/lidar/back` | controller | mapper | 15.6 Hz |
| `nav/slam/pose` | mapper | planner | once per mapped frame |
| `nav/slam/map/local` | mapper | planner | once per mapped frame |
| `nav/cmd/vel` | `rover-tour` or a planner | controller | at least every 0.2 s |

## `nav/sim/pose`

Pose relative to where the rover started, so the first message is always at the origin.

```json
{"t_mono": 26.752, "x": 4.3877, "y": -4.4046, "yaw": 1.6374}
```

## `nav/sim/lidar/front` and `nav/sim/lidar/back`

Each scan has 712 beams, ordered counter-clockwise in the sensor's own frame. A beam that hits nothing reports 15.0 m. The mapper ignores ranges below 0.15 m and above 12 m.

```json
{"t_mono": 26.752, "angle_min_rad": -2.356, "angle_max_rad": 2.356,
 "angle_increment_rad": 0.006627, "ranges_m": [0.7337, 0.7295, 0.7253]}
```

| Sensor | Position on the rover | Heading |
|---|---|---|
| front | 0.33 m forward | 0 |
| back | 0.33 m backward | π |

## `nav/slam/pose`

The same pose in the map frame. The map is 20 m x 20 m with its origin at the bottom left, and the rover starts at its centre (10, 10).

```json
{"t_mono": 26.752, "x_m": 14.3876, "y_m": 5.5954, "yaw_rad": 1.6374}
```

## `nav/slam/map/local`

A 2 m x 2 m window centred on the rover and aligned with the map axes. `data` is row-major, starting at the bottom-left cell: `data[row * width + column]`. 1 means occupied (probability of at least 0.65). 0 means free **or unknown**.

```json
{"width": 20, "height": 20, "resolution": 0.1, "origin_x": 13.3876,
 "origin_y": 4.5954, "timestamp": 26.752, "data": [0, 0, 1]}
```

## `nav/cmd/vel`

Either format is accepted. Speeds are limited to 0.87 m/s and 48 °/s. If no command arrives for 0.2 s of simulation time, control returns to the keyboard and the rover stops unless a key is pressed.

```json
{"v_m_s": 0.2, "omega_rad_s": 0.1}
{"linear": {"x": 0.2}, "angular": {"z": 0.1}}
```
