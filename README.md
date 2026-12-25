# Webots rover simulation and mapping

[![CI](https://github.com/VenkateshKVVN/webots-rover-mapping/actions/workflows/ci.yml/badge.svg)](https://github.com/VenkateshKVVN/webots-rover-mapping/actions/workflows/ci.yml)

A tracked rover with two 2D LiDARs drives through a simulated lab. It streams its pose and scans over MQTT, and a separate mapping process turns them into an occupancy grid at the simulator's full rate of 15.6 frames per second.

![Webots lab on the left, live occupancy grid on the right](docs/images/mapping-demo.gif)

*Recorded from the original project in March 2026, played at 8x speed.*

## My role

This is my part of **Autonomous Rover Navigation**, an eight-person M.Sc. team project at Hochschule Bremerhaven (winter semester 2025/26). I built the Webots simulation, the MQTT communication design and the pose-assisted mapping.

Sensor fusion, path planning, rover control and hardware integration were done by teammates and are not included here. The full project is in the [team repository](https://github.com/ESDBOT/esdbot25), which may require access.

In December 2026 I restructured my original scripts into this tested package. [docs/design-notes.md](docs/design-notes.md) lists what changed and which bugs that uncovered.

## How it works

```mermaid
flowchart LR
    subgraph webots[Webots]
        C[rover_controller<br/>pose, 2 LiDARs, track motors]
    end
    B((MQTT broker))
    subgraph mapper[rover-mapper]
        S[Pair scans<br/>by timestamp] --> P[Match<br/>nearest pose] --> G[Update<br/>log-odds grid] --> L[Cut out<br/>2 m x 2 m window]
    end
    X[Planner<br/>not in this repository]

    C -- "nav/sim/pose<br/>nav/sim/lidar/front, back" --> B
    B --> S
    L -- "nav/slam/pose<br/>nav/slam/map/local" --> B
    B -.-> X
    X -. "nav/cmd/vel" .-> B
    B -.-> C
```

- **Processes share only topics.** The simulator, mapper and any planner run separately, so each can be replaced or restarted alone. The message formats are in [docs/mqtt-interface.md](docs/mqtt-interface.md).
- **Late data is dropped, not queued.** Messages use QoS 0 and the mapper discards the oldest scans if it falls behind.
- **The pose comes from the simulator.** The mapper does not estimate it. My first version matched scans to find the pose, but could not keep up with the 64 ms timestep.

![Simulated tracked rover with front and rear LiDAR](docs/images/rover-model.jpg)

## Results

| What was measured | Result | Source |
|---|---|---|
| Frames processed in a live Webots run | 1465 of 1465, none dropped, queue empty | Console log of the original code |
| Distance from LiDAR hits to the true walls | 0.5 cm median, 93.9 % within 10 cm | `rover-replay` on a recorded run |
| Time to process one dual-LiDAR frame | 5.4 ms median, 6.4 ms max (budget: 64 ms) | This version, ray-cast scans, cloud CPU |

The hits further than 10 cm from a wall mostly lie in straight lines across the floor. They appear in short bursts while the rover moves, which suggests the chassis pitches and the front LiDAR sees the ground.

## Run it

You need Python 3.10 or newer and an MQTT broker such as [Mosquitto](https://mosquitto.org/download/).

```bash
git clone https://github.com/VenkateshKVVN/webots-rover-mapping.git
cd webots-rover-mapping
pip install -e ".[dev]"
```

**Replay a recorded run** (no broker or Webots needed):

```bash
rover-replay data/arena_run.jsonl.gz --output map.png
```

**Run the live pipeline without Webots**, in three terminals. The mock simulator publishes ideal ray-cast scans of the same lab:

```bash
mosquitto -c broker/mosquitto.conf
rover-mapper --output map.png
rover-mock-sim --duration 90
```

**Run it with Webots R2025a:** start the broker and `rover-mapper`, then open `webots/worlds/lab.wbt`. Webots must use the Python environment where you installed this package (Tools > Preferences > Python command). Drive with W/A/S/D or the arrow keys.

To use a broker on another machine, set `ROVER_MQTT_HOST` and `ROVER_MQTT_PORT`.

## Repository layout

```
src/rover_sim/    mapping, synchronization, messages and MQTT code
webots/           world file and robot controller
data/             recorded Webots run used by the tests
tests/            unit tests and an end-to-end test over a real broker
broker/           Mosquitto configuration for local use
docs/             message formats and design notes
```

Run the checks with `pytest` and `ruff check .`.

## Limitations

- Mapping relies on ground-truth pose. On a real rover it would need a localization source, and map quality would depend on it.
- All obstacles are static, and the map assumes the LiDARs stay level.
- `nav/cmd/vel` is implemented in the controller, but this repository has no planner, so it does not demonstrate closed-loop navigation.

## Credits

The tracked chassis in `lab.wbt` is adapted from the `track.wbt` sample world shipped with [Webots](https://github.com/cyberbotics/webots) (Cyberbotics Ltd., Apache License 2.0).
