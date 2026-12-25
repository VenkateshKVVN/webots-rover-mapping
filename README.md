# Webots rover simulation and mapping

[![CI](https://github.com/VenkateshKVVN/webots-rover-mapping/actions/workflows/ci.yml/badge.svg)](https://github.com/VenkateshKVVN/webots-rover-mapping/actions/workflows/ci.yml)

A tracked rover with two 2D LiDARs drives through a simulated lab. It streams its pose and scans over MQTT, and a separate mapping process turns them into an occupancy grid at the simulator's full rate of 15.6 frames per second.

![Webots lab on the left, live occupancy grid on the right](docs/images/mapping-demo.gif)

*Recorded from the original project in March 2026, played at 8x speed.*

## My role

I'm **Venkatesh Kamatham** ([LinkedIn](https://www.linkedin.com/in/venkatesh-kamatham)). This is my part of **Autonomous Rover Navigation**, an eight-person M.Sc. team project at Hochschule Bremerhaven (winter semester 2025/26). I built the Webots simulation, the MQTT communication design and the pose-assisted mapping.

Sensor fusion, path planning, rover control and hardware integration were done by teammates and are not included here. The full project is in the [team repository](https://github.com/ESDBOT/esdbot25), which may require access.

In December 2026 I restructured my original scripts into this tested package, with the help of an AI coding assistant. [docs/design-notes.md](docs/design-notes.md) explains what changed and which bugs were fixed on the way.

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
    X[rover-tour<br/>or your own planner]

    C -- "nav/sim/pose<br/>nav/sim/lidar/front, back" --> B
    B --> S
    L -- "nav/slam/pose<br/>nav/slam/map/local" --> B
    B --> X
    X -- "nav/cmd/vel" --> B
    B --> C
```

- **Processes share only topics.** The simulator, mapper and any planner run separately, so each can be replaced or restarted alone. The message formats are in [docs/mqtt-interface.md](docs/mqtt-interface.md).
- **Late data is dropped, not queued.** Messages use QoS 0 and the mapper discards the oldest scans if it falls behind.
- **The pose comes from the simulator.** The mapper does not estimate it. My first version matched scans to find the pose, but could not keep up with the 64 ms timestep.

![Simulated tracked rover with front and rear LiDAR](docs/images/rover-model.jpg)

## Results

`rover-tour` drives the rover through every aisle of the lab, about 57 m, while the mapper runs. The finished map is then compared with the walls in the Webots world file:

| Measured in Webots R2025a | Result |
|---|---|
| Frames mapped | 1,963, none dropped |
| Visible wall found in the map | 100 % |
| Distance from occupied cells to the real walls | 4.6 cm median, 15.7 cm at most (one cell is 10 cm) |
| Distance from single LiDAR hits to the real walls | 0.15 cm median for both sensors |

![Finished map with the real walls outlined in red](docs/images/lab-map.png)

*Black cells are occupied, white cells are free. The real walls are outlined in red.*

CI repeats this drive in Webots on every push and fails if the map gets worse.

## Run it

**Everything at once, with Docker.** This starts Webots without a display, the broker, the mapper and the test drive. The drive takes under three minutes and writes `output/map.png`. The first run also downloads the Webots image (about 600 MB):

```bash
git clone https://github.com/VenkateshKVVN/webots-rover-mapping.git
cd webots-rover-mapping
docker compose up --build --exit-code-from mapper
```

**Only the mapping, from a recording.** This needs just Python 3.10 or newer:

```bash
pip install -e ".[dev]"
rover-replay data/lab_tour.jsonl.gz --walls
```

**With the Webots window.** You need [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a) and an MQTT broker such as [Mosquitto](https://mosquitto.org/download/).

1. Run `pip install -e .` in the Python environment that Webots uses (see Tools > Preferences > Python command).
2. Start the broker with `mosquitto -c broker/mosquitto.conf`, and the mapper with `rover-mapper`.
3. Open `webots/worlds/lab.wbt`. Click the 3D view and drive with W/A/S/D or the arrow keys, or run `rover-tour`.
4. Stop the mapper with Ctrl+C to save `map.png`.

If you don't have Webots, run `rover-mock-sim` in its place. It sends ideal, computed scans of the same lab.

To use a broker on another machine, set `ROVER_MQTT_HOST` and `ROVER_MQTT_PORT`.

## Repository layout

```
src/rover_sim/    mapping, synchronization, messages and MQTT code
webots/           world file and robot controller
data/             recorded Webots drive used by the tests and rover-replay
tests/            unit tests and a closed-loop test over an MQTT broker
docker/, broker/  container image and Mosquitto configuration
docs/             message formats and design notes
```

Run the checks with `pytest` and `ruff check .`.

## Limitations

- **The pose is ground truth.** On a real rover it would have to come from a localization system, and the map would only be as good as that pose.
- **`rover-tour` is not a planner.** It follows fixed waypoints and ignores the map. The planner was a teammate's part of the project.
- **The world is flat and static.** Nothing moves except the rover, and the map assumes the LiDARs stay level.

## Credits

The tracked chassis in `lab.wbt` is adapted from the `track.wbt` sample world shipped with [Webots](https://github.com/cyberbotics/webots) (Cyberbotics Ltd., Apache License 2.0).
