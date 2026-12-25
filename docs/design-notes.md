# Design notes

## Mapping

For each frame, the mapper:

1. pairs a front and a rear scan taken within 30 ms of each other,
2. picks the pose closest in time, at most 100 ms away,
3. projects every fourth valid beam from the sensor's position on the rover into the map,
4. lowers the occupancy log-odds along the beam (-0.20 per cell) and raises them at its end (+0.55),
5. raises the eight neighbours of the hit slightly, which closes gaps between beams.

Log-odds are limited to ±3, so the map can still change its mind about a cell after many observations.

### Why the pose is not estimated

The first version aligned each scan with the map to find the rover's pose. That search tests many candidate poses per frame, and frames arrived faster than it could finish them. Since the simulator knows the exact pose, using it kept the work per frame bounded and let the rest of the pipeline be tested independently of localization errors.

## What changed from the original scripts

The original controller and mapper were single files with duplicated settings. The algorithm and its parameters are the same. The structure, tests, mock simulator and replay tool are new.

Restructuring also turned up these bugs:

| Problem in the original | Fix | Evidence |
|---|---|---|
| The LiDARs' 0.07 m mounting **height** was applied as a sideways offset, shifting every wall. | Offset removed. | On the recorded run, the median wall error is 0.5 cm without the offset and 3.7 cm with it. |
| Track speeds were divided by the wheel radius, but Webots track motors are linear motors that take m/s. Commands were executed about 22 times too fast. | Speeds are sent in m/s. The limits were scaled to match, so keyboard driving should feel the same. | In a logged run the rover ended 6.2 m from its start after 26.8 s, although its speed limit was set to 0.04 m/s. |
| The pose buffer was read by the mapping thread while the MQTT thread wrote to it. | A lock guards the buffers. | `test_concurrent_producer_and_consumer` |
| The start position was subtracted from the pose without rotating it into the start heading. The lab start heading is almost zero, so this had no visible effect there. | Proper rigid transform. | `test_relative_pose_rotates_translation` |

The controller has only been tested against a stand-in for the Webots API. It has not been re-run in Webots since the restructuring.

## Recorded data

`data/arena_run.jsonl.gz` holds 302 frames (19.3 s, 8.8 m driven) logged over MQTT from Webots on 7 February 2026. It is an earlier setup than `lab.wbt`: the arena had only its outer walls, and only the front LiDAR was logged, with 256 beams.

To prepare it, the log was reduced from 8 ms to 64 ms steps, the beam order was reversed to match the current message format, and ranges were rounded to 1 mm.
