# SENTRA WebSocket Communication

## Overview

This module provides real-time communication between the
SENTRA Python backend and the Android application.

The JSON message structure follows the interface defined
in app/INTEGRATION.md on the app branch.

## Current Implementation

- Python WebSocket server
- JSON telemetry serialization
- Complete occupancy grid snapshots
- Robot position and state
- Sensor data fields
- Planned path representation
- Multiple client connections
- Sequential message transmission
- Automated unit and integration tests

The current implementation uses mock data.

## Server Configuration

| Parameter | Value |
|---|---|
| Host | 0.0.0.0 |
| Port | 8081 |
| Protocol | WebSocket |
| Message type | map_snapshot |
| Interface version | 1 |
| Update interval | 500 ms |

## Installation

Run the following commands from the repository root.

```bash
python -m pip install -r requirements-websocket.txt
```

## Running the Server

```bash
python -m communication.websocket_server
```

## Testing the Connection

Open another terminal and run:

```bash
python -m communication.websocket_client
```

## Android Connection

For an Android emulator running on the server laptop:

```text
ws://10.0.2.2:8081
```

For a physical Android device on the same local network:

```text
ws://LAPTOP_IP:8081
```

Replace LAPTOP_IP with the server laptop's IPv4 address.

On Windows, use ipconfig to find the IPv4 address.

## Running Automated Tests

```bash
python -m unittest discover -s tests -v
```

Current test results:

| Module | Passed tests |
|---|---:|
| Navigation FSM | 11 |
| Safety Controller | 14 |
| Navigation Supervisor | 9 |
| Sensor Interface | 8 |
| Sensor Integration | 7 |
| Telemetry | 18 |
| WebSocket Integration | 8 |
| Total | 75 |

## Current Limitations

- Mock telemetry instead of live hardware measurements.
- Unavailable sensor values are represented by null.
- Sequence numbers restart for each client connection.
- Android compatibility testing is pending.
- No remote movement commands are implemented.
- Communication is intended for a trusted local network.

## Next Steps

- Robot hardware interface
- ESP32 communication
- A* planner integration
- Dynamic replanning
- Live navigation telemetry
- Android end-to-end testing
