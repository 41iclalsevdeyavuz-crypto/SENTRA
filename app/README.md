
# SENTRA – Mobile Application

Sensor-Based Autonomous Exploration and Mapping

EEE309 – Software–Hardware Integration | Fall 2026

## 1. Overview

The SENTRA mobile application provides a graphical interface
for monitoring and controlling the autonomous navigation robot.

The application is developed using HTML, CSS, JavaScript,
and Capacitor for Android deployment.

### Features

- Live occupancy grid visualization
- Robot position and orientation
- Interactive navigation target selection
- Goal confirmation before navigation
- A* path visualization
- Actual robot trajectory visualization
- Distance to goal and waypoint progress
- Final position error
- External camera stream visualization
- Configurable backend connection
- Offline demonstration mode

## 2. System Architecture

The mobile application communicates with the Python backend
through an HTTP REST API.

The Python backend processes camera images, performs ArUco
marker tracking, generates the occupancy grid, calculates
the A* navigation path, and controls the ESP32 robot.

The mobile application displays the received information
and allows the user to submit navigation targets.

The Python backend must run separately from the Android
application.

## 3. Requirements

### Application Development

- Node.js and npm
- Android Studio
- Android SDK
- Python 3
- Capacitor

### Python Backend

The following Python files are required:

- sentra_tracker.py
- sentra_server.py
- sentra_planner.py
- astar_planner.py

Install the required Python libraries:

```bash
py -m pip install numpy opencv-python matplotlib
```

## 4. Installation

Navigate to the application directory:

```bash
cd app
npm install
```

## 5. Running the Application in a Browser

From the app directory, start a local web server:

```bash
py -m http.server 8000 --directory www
```

Open the following address in a browser:

http://localhost:8000

## 6. Operating Modes

### Simulation Mode

The built-in simulation provides an offline demonstration
of the application interface using generated map and
robot data.

No Python backend or physical hardware is required.

This mode does not execute the Python A* navigation
algorithm.

### Hardware Mode

Hardware Mode connects the application to the Python
backend using HTTP.

This mode supports both simulated and physical robot
operation, depending on how the Python tracker is started.

## 7. Testing Without Physical Hardware

Open a separate terminal in the directory containing
the four Python backend files.

Start the Python simulation:

```bash
py sentra_tracker.py --sim
```

Keep the Python process and simulation window open.

Verify the backend connection:

http://127.0.0.1:5000/api/state

Open the SENTRA application and configure:

- Operation Mode: Hardware
- Hardware Backend URL: http://127.0.0.1:5000
- Camera Stream URL:  Leave empty or enter the IP Webcam stream URL (e.g. `http://192.168.4.5:8080/video`).

Select Save & Apply and open the Map tab.

Once the robot is ready:

1. Select a free location on the application map.
2. Confirm the selected navigation target.
3. Observe the calculated path and robot movement.
4. Monitor the navigation progress and position error.

Do not select a target in the separate Python window
when testing goal submission through the application.

Depending on the tracker version, simulation mode may
terminate after one completed navigation run. Restart
the tracker to perform another test.

## 8. Android Development and Testing

From the app directory, synchronize the web application
with the native Android project:

```bash
npx cap sync android
```

Open the Android project:

```bash
npx cap open android
```

Select an Android emulator or a connected Android device
in Android Studio and run the application.

For emulator testing with a Python backend running
on the development computer, use:

http://10.0.2.2:5000

For a physical Android device, use the development
computer's actual local network IP address.

The computer and physical Android device must be
connected to the same reachable network.

## 9. Physical Hardware Operation

1. Power on the ESP32 robot.
2. Connect the tracker laptop, camera phone, and
   Android application device to the SENTRA Wi-Fi network.
3. Start the camera stream on the camera phone.
4. Start the Python tracker on the laptop:

```bash
py sentra_tracker.py
```

5. Wait for camera initialization and robot detection.
6. Open the SENTRA Android application.
7. Select Hardware Mode in Settings.
8. Enter the tracker laptop's backend address.

Example:

http://192.168.4.20:5000

9. Enter the camera stream URL if camera visualization
   is required.
10. Save the settings and open the Map tab.
11. Wait until the robot is ready for a navigation target.
12. Select and confirm a valid navigation target.

The backend IP address may vary depending on the
network configuration.

The SENTRA network does not require internet access
for local robot operation


### 9.1 Backend Connection Settings

The backend URL depends on the device and network
used to run the application.

| Operating Environment | Hardware Backend URL |
|---|---|
| Local PC browser | http://127.0.0.1:5000 |
| Android Studio emulator | http://10.0.2.2:5000 |
| Physical Android device | http://LAPTOP_IP:5000 |
| SENTRA hardware network | http://192.168.4.20:5000 (example) |
| Built-in offline simulation | Not required |

The backend uses port 5000.

The addresses 127.0.0.1 and 10.0.2.2 are used
for local development and emulator testing.

The physical hardware IP address depends on the
network configuration.


### 9.2 Finding the Backend IP Address

The backend address is displayed in the Python tracker
terminal when the server starts.

Alternatively, run `ipconfig` in Windows PowerShell
and find the IPv4 address of the active Wi-Fi adapter.

Enter the address using the following format:

`http://LAPTOP_IP:5000`

Example: `http://192.168.4.20:5000`

To verify the connection, open:

`http://192.168.4.20:5000/api/state`

If JSON data is displayed, the backend is reachable.

Do not include `/api/state` in the application settings.


### 9.3 Camera Stream Configuration

1. Install IP Webcam on the camera phone.
2. Connect the phone to the SENTRA Wi-Fi network.
3. Open IP Webcam and select Start Server.
4. Copy the displayed IP address and port.
5. Enter the stream URL in the SENTRA application.

Format: `http://CAMERA_IP:8080/video`

Example: `http://192.168.4.5:8080/video`

Use the actual IP address and port displayed by IP Webcam.

The camera stream is optional for application visualization.
The Python backend requires its own camera connection
for physical robot tracking and map generation.


### 9.4 Example Hardware Configuration

| Setting | Example Value |
|---|---|
| Wi-Fi Network | SENTRA |
| Operation Mode | Hardware |
| Hardware Backend URL | http://192.168.4.20:5000 |
| Camera Stream URL | http://192.168.4.5:8080/video |
| Backend Port | 5000 |
| Camera Port | 8080 |

The IP addresses shown above are examples.
Always verify the actual addresses before operation.

The tracker laptop, camera phone, robot, and application
device must be connected to the SENTRA network.

Internet access is not required for local operation.


## 10. Backend API

| Method | Endpoint | Description |
|--------|----------|-------------|
| GET | /api/state | Map, robot position, path and navigation status |
| GET | /api/map.png | Generated map image |
| POST | /api/goal | Submit a navigation target |
| GET | / | Backend browser test interface |

The application retrieves updated robot data
approximately every 500 milliseconds.

Navigation targets are submitted as JSON coordinates
in metres.

Example:

```json
{
    "x": 1.2,
    "y": 0.8
}
```

The hardware coordinate system uses the top-left
corner as its origin, with X increasing to the right
and Y increasing downwards.


## 11. Building the Android APK

Synchronize and open the Android project as described
in Section 8.

Use Android Studio to build a test APK or generate
a signed release APK.

Test the application before distributing the APK.

## 12. Application Structure

```text
app/
├── android/
├── assets/
├── testing/
├── www/
│   ├── app.js
│   ├── camera.js
│   ├── communication.js
│   ├── config.js
│   ├── index.html
│   ├── map.js
│   ├── settings.js
│   ├── simulation.js
│   └── style.css
├── capacitor.config.json
├── package.json
├── INTEGRATION.md
└── README.md
```

## 13. Troubleshooting

### Connection Error

- Verify that the Python tracker is running.
- Check the backend IP address and port.
- Verify that port 5000 is reachable.
- Check the Windows Firewall configuration.
- Ensure that all physical devices use the same network.
- Do not use localhost on a physical Android device.

### Waiting for Robot Data

Wait until the backend has initialized the map
and detected the robot.

### Goal Cannot Be Selected

- Verify that Hardware Mode is active.
- Check that the backend connection is active.
- Wait until the robot is ready for a new target.
- Select a free location inside the map.

### Application Changes Are Not Visible on Android

Run the Capacitor synchronization command again:

```bash
npx cap sync android
```

Rebuild and restart the Android application.


## 14. Validation Status and Limitations

### Completed Tests

- Browser-based integration with the Python simulation.
- Android emulator integration with the Python backend.
- Live occupancy grid visualization.
- Interactive goal selection and submission.
- A* path visualization.
- Simulated navigation to the selected target.

### Pending Tests

- Physical Android device integration.
- Live camera stream integration.
- Physical robot navigation.

### Known Limitations

- The Python simulation may terminate after a completed
  navigation run, causing the application to disconnect.
  Restart the tracker for another test.
- The built-in offline simulation is intended for
  interface demonstration.
- The occupancy grid is generated by the Python backend.
- Application disconnection is not an emergency stop.
- Physical robot testing must be performed in a controlled
  environment with an available means of stopping the robot.
