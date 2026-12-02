# SENTRA – Hardware–Software Integration Guide

## 1. Purpose

This document defines the proposed communication interface between the SENTRA Android application and the ESP32-based autonomous mapping robot.

The application receives, processes and visualizes robot data. Mapping, autonomous navigation and A* path planning are intended to be performed by the robot firmware.

## 2. System Architecture

The system consists of three main components:

- **ESP32-U:** Sensor acquisition, robot control, localization, occupancy grid generation and path planning.
- **SENTRA Application:** Map visualization, robot position, telemetry, planned route and connection management.
- **External Smartphone Camera:** Independent live video streaming for visual observation.

All components communicate through a local Wi-Fi network.

## 3. Robot Communication

| Parameter | Proposed configuration |
|---|---|
| Controller | ESP32-U |
| Wi-Fi mode | Station Mode (STA) |
| Communication protocol | WebSocket |
| Data format | JSON |
| Proposed ESP32 port | 81 |
| Proposed update interval | 500 ms |
| Message type | map_snapshot |
| Interface version | 1 |

The ESP32 should operate as a WebSocket server, while the SENTRA application operates as a WebSocket client.

The actual ESP32 IP address and port can be configured in the application settings.

## 4. Proposed JSON Message Format

```json
{
    "type": "map_snapshot",
    "version": 1,
    "sequence": 1,
    "map": {
        "cellSizeCm": 5,
        "originXcm": 0,
        "originYcm": 0,
        "rows": 5,
        "cols": 5,
        "grid": [
            "?????",
            "?...?",
            "?...?",
            "?..X?",
            "?????"
        ]
    },
    "robot": {
        "gridX": 2,
        "gridY": 2,
        "xCm": 10,
        "yCm": 10,
        "headingDeg": 0,
        "state": "EXPLORING"
    },
    "sensors": {
        "forwardCm": 35,
        "leftCm": 25,
        "rightCm": 40,
        "servoAngleDeg": 90,
        "encoderLeft": 120,
        "encoderRight": 120
    },
    "path": [
        {
            "gridX": 2,
            "gridY": 2
        },
        {
            "gridX": 3,
            "gridY": 2
        }
    ]
}
```

The values above are illustrative test data and do not represent actual sensor measurements or a validated collision-free route.

## 5. Occupancy Grid

The following cell representation is used:

| Symbol | Meaning |
|---|---|
| ? | Unknown cell |
| . | Free cell |
| X | Occupied cell |

The map dimensions may change dynamically during exploration.

Each message should contain a complete map snapshot, including the current dimensions, origin, robot position and planned path.

The proposed coordinate convention is:

- X increases towards the right.
- Y increases downwards.
- Grid indices start at zero.
- Heading 0° points towards the right.
- Positive heading angles increase clockwise.
- Physical distances are expressed in centimeters.

These conventions must be confirmed with the firmware implementation.

Unavailable sensor values should be represented by null rather than artificial measurements.

## 6. External Camera

An external Android smartphone running IP Webcam provides an independent MJPEG video stream.

Example camera URL:

http://192.168.1.37:8080/video

The actual camera IP address can be configured in the SENTRA application.

The camera is currently intended for visual observation only. It is not used as an input for localization, occupancy grid generation or A* path planning.

## 7. Application Operation Modes

### Simulation Mode

Generates artificial robot and map data internally for visualization testing.

### Hardware Mode

Receives external JSON messages through a WebSocket connection.

Hardware Mode can be tested using either the actual ESP32 or the mock WebSocket server.

## 8. Mock Server Testing

The mock server can be started from the app directory:

```bash
npm install
node testing/mock-server.js
```

Android emulator WebSocket address:

```text
ws://10.0.2.2:8081
```

The mock server transmits artificial map snapshots, robot positions, sensor values and predefined path data.

It does not implement actual sensor processing or autonomous path planning.

## 9. Connection and Security

The application supports automatic reconnection following a WebSocket connection loss.

The current prototype permits unencrypted HTTP and WebSocket communication within a trusted local network.

A production-ready implementation should use encrypted communication, authentication and more restrictive network permissions.

## 10. Integration Status

Completed and tested:

- Android application
- Occupancy grid visualization
- Internal simulation
- Configurable connection settings
- External smartphone camera streaming
- Mock WebSocket communication
- Automatic reconnection

Pending:

- Confirmation of the firmware data format
- Coordinate and heading convention verification
- Connection to the actual ESP32
- Validation using real sensor measurements
- Verification of actual mapping and A* path data
- Complete hardware–software system testing

The communication interface remains provisional until confirmed by both the hardware and software teams.