# Design notes

## Mapping

For each frame, the mapper:

1. pairs a front and a rear scan taken within 30 ms of each other,
2. picks the pose closest in time, at most 100 ms away,
3. projects every fourth valid beam from the sensor's position on the rover into the map,
4. lowers the occupancy log-odds along the beam (-0.20 per cell) and raises them at its end (+0.55),
5. raises the neighbours of the hit slightly, which closes gaps between beams.

Log-odds are limited to ±3, so the map can still change its mind about a cell after many observations.

### Why the pose is not estimated

The first version aligned each scan with the map to find the rover's pose. That search tests many candidate poses per frame, and frames arrived faster than it could finish them. Since the simulator knows the exact pose, using it kept the work per frame bounded and let the rest of the pipeline be tested independently of localization errors.

## What changed from the original scripts

The original controller and mapper were single files with duplicated settings. The mapping algorithm and its parameters are the same. The package structure, tests, mock simulator, test drive and Docker setup are new.

Reviewing the original code, and running both controllers in Webots R2025a against the known walls, turned up these problems:

| Problem | Fix | Evidence |
|---|---|---|
| Track speeds were divided by the wheel radius, but Webots track motors are linear motors that take m/s. | Speeds are sent in m/s. | Commanded to drive at 0.04 m/s, the original controller drove at 0.87 m/s. The new one follows 0.5 m/s to within 0.1 %. |
| The LiDARs' 0.07 m mounting **height** was applied as a sideways offset, which shifted every wall. | Offset removed. | Median error of the front LiDAR's hits: 5.9 cm with the offset, 0.15 cm without. |
| The rover turned at only 74 % of the commanded rate, because its tracks slip sideways. | Steering uses an effective track width, calibrated in Webots. | Turn rates of 0.2, 0.3 and 1.0 rad/s all gave the same ratio of 0.736. After calibration: 0.200, 0.300 and 0.799 rad/s for commands of 0.2, 0.3 and 0.8. |
| The walls had no collision shapes, so the rover could drive through the desk rows. | Collision shapes added. | Driven straight at a desk row, the rover used to pass through it. It now stops there. |
| The mapping thread read the pose buffer while the MQTT thread wrote to it. | A lock guards the buffers. | `test_concurrent_producer_and_consumer` |
| The start position was subtracted from the pose without rotating it into the start heading. The rover starts almost straight, so this was barely visible. | Proper rigid transform. | `test_relative_pose_rotates_translation` |
| Velocity commands expired after 0.15 s of wall-clock time, so they could time out when Webots ran slower than real time. | The timeout uses simulation time. | `test_expired_remote_command_stops_the_rover` |

The keyboard limits were scaled so that manual driving feels the same as before.

## Pitch and phantom obstacles

The LiDARs sit only 14 cm above the floor. If the rover accelerates hard, its nose dips and the beams hit the floor, which looks like an obstacle. With full-speed reversals the rover pitched by up to 0.8° at the lab's 64 ms timestep, and by 2.1° at 8 ms. At 2.1°, a beam reaches the floor after about 4 m. `rover-tour` drives gently enough to avoid this. A real rover would need a tilt measurement to reject such beams.

## Recorded data

`data/lab_tour.jsonl.gz` was recorded in Webots R2025a with `rover-tour` and `rover-record --every 5 --beam-step 4`. It keeps every fifth frame and every fourth beam to stay small.
