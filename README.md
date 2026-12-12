
# SENTRA

### Sensor-Based Autonomous Exploration and Mapping

SENTRA is a mobile robot system that maps an indoor area, plans a collision-free route with the A* algorithm, and drives the robot to a goal selected on a phone, correcting its path from live camera measurements.

The project targets simulated post-disaster environments and integrates embedded control, computer vision, path planning, wireless communication and a companion Android application.

Developed as part of the EEE309 Software–Hardware Integration course at Kadir Has University.

**Project Status:** Working prototype — experimental evaluation in progress

---

## How It Works

1. **Mapping** — An overhead smartphone camera (IP Webcam) captures the arena. The image is converted into an occupancy grid (5 cm cells); obstacles are detected relative to the local floor brightness, so uneven lighting is not mistaken for obstacles. Obstacles are inflated by the robot radius for safety.
2. **Localization** — An ArUco marker (ID 0, 80 mm) on the robot gives its absolute position and heading in every camera frame. The marker also sets the map scale (pixels per metre).
3. **Path planning** — A* (8-connected, Euclidean heuristic, no corner cutting) finds the shortest safe route; the route is simplified into straight legs by line-of-sight smoothing.
4. **Closed-loop driving** — The laptop sends short turn / drive commands to the robot over Wi-Fi, re-measures the robot's real pose from the camera after every move, and corrects until each waypoint is reached.
5. **Companion app** — The laptop publishes live data (map, robot pose, planned route, driven trail, status) as JSON. The SENTRA Android app displays it and lets the user select a goal on the map.
6. **Data logging** — Every run is logged to CSV (time, position, heading, target, command) together with a result image of the planned vs. actual path.

```text
 Camera phone ──photos──►  LAPTOP (Python)  ──turn / go──►  ESP32 robot
 (IP Webcam)               map · ArUco · A*  ◄──status─────  (motors)
                           tracking · logging
                                 ▲   │ JSON (HTTP, port 5000)
                          goal   │   ▼
                            SENTRA Android app
```

All devices communicate over the **SENTRA** Wi-Fi network created by the ESP32 (access point, 192.168.4.1).

---

## Hardware

| Component | Purpose |
|---|---|
| ESP32-U (external 2.4 GHz antenna) | Robot controller, Wi-Fi access point, HTTP command server |
| L298N | Dual H-bridge motor driver |
| 2 × DC gear motors (TT) + caster | Differential-drive platform (2WD acrylic chassis) |
| 2 × 18650 Li-ion (7.4 V) | Motor power |
| USB power bank | Separate ESP32 power (avoids motor-induced brownouts) |
| Smartphone (IP Webcam) | Overhead camera for mapping and localization |
| ArUco marker on a 3D-printed cover | Robot pose measurement |
| Laptop | Image processing, A*, tracking, data logging, app server |

An MPU-6050 IMU was tested (heading and gyro integration work on the bench) but is disabled in the final system: gyro drift and vibration made it less reliable than the absolute heading measured by the overhead camera.

---

## Repository Structure

```text
SENTRA/
├── arduino/
│   ├── Astar/                    ← final system
│   │   ├── sentra_robot/sentra_robot.ino   ESP32 firmware (Wi-Fi AP, /turn /go /status)
│   │   ├── sentra_tracker.py     camera tracking + closed-loop navigation (main program)
│   │   ├── sentra_planner.py     image → occupancy grid, path smoothing, robot HTTP helpers
│   │   ├── astar_planner.py      A* / Dijkstra on an occupancy grid
│   │   └── sentra_server.py      JSON API for the app (port 5000)
│   ├── IMU/                      IMU bench tests
│   ├── MOVEMENT + IMU/           motor + IMU integration test
│   └── sentra_wifi_control/      first Wi-Fi remote-control version
├── docs/                         proposal, diagrams, reports
├── include/, src/                initial C++ simulation framework (derived from ARES)
├── images/, media/
└── README.md
```

The Android application is on the **`app`** branch (release v0.2.0).

---

## Running the System

**Requirements:** Python 3 with `numpy` and `opencv-python`, Arduino IDE with the ESP32 board package.

```bash
pip install numpy opencv-python matplotlib
```

1. **Robot** — upload `arduino/Astar/sentra_robot/sentra_robot.ino` (board: ESP32 Dev Module). It creates the Wi-Fi network `SENTRA`; the control page is at `http://192.168.4.1`.
2. **Network** — connect the laptop (fixed IP `192.168.4.20`), the camera phone and the app phone to `SENTRA`. Start IP Webcam on the camera phone and mount it above the arena.
3. **Calibrate once:**
   ```bash
   cd arduino/Astar
   python sentra_tracker.py --calibrate
   ```
   Copy the printed `HEADING_OFFSET`, `TURN_SIGN`, `TURN_GAIN` into `sentra_tracker.py`, and set `CM_PER_SEC` (measured with `http://192.168.4.1/go?ms=2000`) in `sentra_planner.py`.
4. **Run:**
   ```bash
   python sentra_tracker.py
   ```
   Select a goal by clicking the map on the laptop or tapping it in the app. Each run is saved as `sentra_runN_log.csv` and `sentra_runN_result.png`.

**Simulation (no hardware):** `python sentra_tracker.py --sim` runs the full pipeline with a simulated camera and robot, including the app API.

---

## App Interface (JSON over HTTP)

| Endpoint | Description |
|---|---|
| `GET /api/state` | Live state: `status`, `message`, `robot {x, y, heading}`, `goal`, `path`, `trail`, `distance_to_goal_m`, `waypoint`, `waypoints`, `final_error_cm`, `map {width_m, height_m, cell_m, rows, cols, grid, safe}`, `updated`, `server_time` |
| `GET /api/map.png` | Obstacle map image |
| `POST /api/goal` | `{"x": 1.2, "y": 0.8}` (metres) — start navigation to this goal |
| `GET /` | Built-in test page (live map, tap to set a goal) |

Coordinates are in metres from the top-left of the camera view (x right, y down); heading is in degrees, 0° = right, counter-clockwise positive.

---

## Development Status

- [x] ESP32 motor control and Wi-Fi command interface
- [x] Battery power stage (18650) and brownout fixes (soft start, separate logic supply)
- [x] Camera-based occupancy grid mapping
- [x] ArUco-based localization
- [x] A* path planning with path smoothing
- [x] Closed-loop path following with camera feedback
- [x] Run data logging (CSV + result images)
- [x] JSON API and Android companion app
- [x] 3D-printed cover with marker mount
- [ ] Repeated test runs and accuracy evaluation
- [ ] Final report and demonstration

---

## Testing and Validation

Planned measurements (controlled indoor arena):

- Final distance to goal per run
- Planned vs. actual path deviation
- Run time and number of corrections
- Success rate over repeated routes

Experiments are conducted in controlled indoor environments rather than actual disaster sites.

---

## Project Documentation

- [Project Proposal](docs/reports/SENTRA_Project_Proposal.pdf)
- [System Architecture](docs/diagrams/system_architecture.png)
- [Exploration Concept](docs/diagrams/exploration_concept.png)

---

## Academic Context

**University:** Kadir Has University

**Course:** EEE309 — Software–Hardware Integration

**Project:** SENTRA — Sensor-Based Autonomous Exploration and Mapping

**Team:** Moustafa Al Houssari · Iclal Sevde Yavuz · Sara Zor

**Instructor:** Dr. Akhtar Saeed

AI assistance (Claude, Anthropic) was used during development of parts of the code and documentation.

---

## Acknowledgments

The initial C++ simulation framework (`include/`, `src/`) is derived from the ARES robotics project.

---

## License

See the [LICENSE](LICENSE) file for licensing information.
