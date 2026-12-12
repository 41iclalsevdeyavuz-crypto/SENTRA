
// SENTRA - Main Application
//
// Connects visualization, simulation and
// ESP32-U hardware communication.

import { OccupancyMap } from "./map.js";
import { RobotCommunication } from "./communication.js";
import { RobotSimulation } from "./simulation.js";
import { CONNECTION_CONFIG } from "./config.js";
import { CameraStream } from "./camera.js";

import {
    loadSettings,
    saveSettings,
    resetSettings
} from "./settings.js";

// ==============================================
// 1. INITIALIZE APPLICATION MODULES
// ==============================================

const map = new OccupancyMap("occupancy-map");

const camera = new CameraStream(
    "camera-stream",
    "camera-status"
);

let simulation = null;
let communication = null;

let settings = loadSettings();

let isSimulation = settings.simulationMode;
let connectionStatus = "Disconnected";
let latestHardwareState = null;
let latestPacketTime = 0;

let selectedGoal = null;
let goalPending = false;

// ==============================================
// 2. UPDATE HTML ELEMENTS
// ==============================================

function setText(id, value) {

    const element = document.getElementById(id);

    if (element) {
        element.textContent = value;
    }
}

// ==============================================
// 3. UPDATE CONNECTION STATUS
// ==============================================

    function updateConnectionStatus(status) {
        connectionStatus = status;

        if (status !== "Connected") {
            latestHardwareState = null;
            latestPacketTime = 0;
            selectedGoal = null;

            map.updateSelectedGoal(null);
        }

        updateGoalControls();
    const element =
        document.getElementById("connection-status");

    const colors = {

        "Simulation Mode": "#f59e0b",
        "Connected": "#22c55e",
        "Connecting": "#38bdf8",
        "Waiting for Data": "#38bdf8",
        "Disconnected": "#ef4444",
        "Connection Error": "#ef4444",
        "Data Stale": "#f59e0b",
        "Not Configured": "#94a3b8"
    };

    const color = colors[status] ?? "#94a3b8";

    element.textContent = status;
    element.style.color = color;
    element.style.borderColor = color;

    // Never present outdated hardware data as live.
    if (!isSimulation && status !== "Connected") {
        clearDashboard();
        showWaitingScreen(status);
    }
}

// ==============================================
// 4. CLEAR DASHBOARD VALUES
// ==============================================

function clearDashboard() {

    setText("robot-status", "Offline");
    setText("position-x", "--");
    setText("position-y", "--");
    setText("heading", "--");
    setText("distance", "--");
    setText("explored", "--");
    setText("route-length", "--");

    setText("map-width", "--");
    setText("map-height", "--");
    setText("grid-resolution", "--");
    setText("known-area", "--");
    setText("distance-to-goal", "--");
    setText("waypoint-progress", "--");
    setText("final-error", "--");
    setText("navigation-message", "--");
}

// ==============================================
// 5. WAITING SCREEN
// ==============================================

function showWaitingScreen(message) {

    const canvas = map.canvas;
    const ctx = map.ctx;

    ctx.clearRect(
        0,
        0,
        canvas.width,
        canvas.height
    );

    ctx.save();

    ctx.fillStyle = "#94a3b8";
    ctx.font = "20px Arial";
    ctx.textAlign = "center";

    ctx.fillText(
        "Waiting for robot data",
        canvas.width / 2,
        canvas.height / 2
    );

    ctx.font = "14px Arial";

    ctx.fillText(
        message,
        canvas.width / 2,
        canvas.height / 2 + 30
    );

    ctx.restore();
}

// ==============================================
// 6. VALIDATE ROBOT DATA
// ==============================================

function validatePacket(data) {

    if (
        !data ||
        data.type !== "map_snapshot" ||
        data.version !== 1 ||
        !data.map ||
        !data.robot
    ) {
        throw new Error("Invalid robot packet.");
    }

    const { gridX, gridY } = data.robot;

    if (
        !Number.isInteger(gridX) ||
        !Number.isInteger(gridY) ||
        gridX < 0 ||
        gridY < 0 ||
        gridX >= data.map.cols ||
        gridY >= data.map.rows
    ) {
        throw new Error("Invalid robot position.");
    }

    const path = data.path ?? [];

    if (
        !Array.isArray(path) ||
        !path.every(point =>
            point &&
            Number.isInteger(point.gridX) &&
            Number.isInteger(point.gridY) &&
            point.gridX >= 0 &&
            point.gridY >= 0 &&
            point.gridX < data.map.cols &&
            point.gridY < data.map.rows
        )
    ) {
        throw new Error("Invalid path data.");
    }
}

// ==============================================
// 7. PROCESS INCOMING ROBOT DATA
// ==============================================

function handleRobotData(data) {

    // HARDWARE INTEGRATION:
    // Both simulation and ESP32-U must provide
    // the same JSON packet structure.
    //
    // No artificial obstacles are generated here.

    validatePacket(data);

    map.updateMap(data.map);
    map.updateRobot(data.robot);
    map.updatePath(data.path);

    map.updateTrail(data.trail);
    map.updateGoal(data.goal);

    latestHardwareState =
        isSimulation ? null : data.hardwareState ?? null;

    latestPacketTime = Date.now();

    if (latestHardwareState?.status !== "waiting_goal") {
        selectedGoal = null;
    }

    map.updateSelectedGoal(selectedGoal);

    map.render();

    updateDashboard(data);
    updateGoalControls();
    }


    // ==============================================
    // HARDWARE GOAL SELECTION
    // ==============================================

    function canSelectGoal() {

        return (
            !isSimulation &&
            connectionStatus === "Connected" &&
            communication?.httpActive === true &&
            latestHardwareState?.status === "waiting_goal" &&
            Date.now() - latestPacketTime <
                CONNECTION_CONFIG.dataTimeoutMs &&
            !goalPending
        );
    }

    function isFreeGoal(goal) {

        if (!goal || !latestHardwareState?.map) {
            return false;
        }

        const hardwareMap = latestHardwareState.map;

        return (
            goal.x >= 0 &&
            goal.y >= 0 &&
            goal.x < hardwareMap.width_m &&
            goal.y < hardwareMap.height_m &&
            map.grid[goal.gridY]?.[goal.gridX] === "." &&
            // also reject the grey safety margin around obstacles
            hardwareMap.safe?.[goal.gridY]?.[goal.gridX] !== "1"
        );
    }

    function updateGoalControls() {

        const button =
            document.getElementById("confirm-goal");

        if (button) {
            button.disabled =
                !canSelectGoal() ||
                !isFreeGoal(selectedGoal);
        }

        setText(
            "selected-goal",
            selectedGoal
                ? `X: ${selectedGoal.x.toFixed(2)} m | Y: ${selectedGoal.y.toFixed(2)} m`
                : "No target selected"
        );
    }

    function initializeGoalControls() {

        map.canvas.addEventListener("click", event => {

            if (!canSelectGoal()) {

                setText(
                    "goal-message",
                    "Wait until the robot is ready."
                );

                return;
            }

            const goal = map.canvasToWorld(
                event.clientX,
                event.clientY
            );

            if (!isFreeGoal(goal)) {

                selectedGoal = null;
                map.updateSelectedGoal(null);
                map.render();
                updateGoalControls();

                setText(
                    "goal-message",
                    "Select a free area inside the map."
                );

                return;
            }

            selectedGoal = goal;

            map.updateSelectedGoal(selectedGoal);
            map.render();

            setText(
                "goal-message",
                "Check the target and confirm navigation."
            );

            updateGoalControls();
        });

        document.getElementById("confirm-goal")
            ?.addEventListener("click", async () => {

                if (
                    !canSelectGoal() ||
                    !isFreeGoal(selectedGoal)
                ) return;

                const goal = { ...selectedGoal };
                const source = communication;

                goalPending = true;
                updateGoalControls();

                try {

                    await source.sendGoal(goal.x, goal.y);

                    if (communication !== source) return;

                    selectedGoal = null;
                    map.updateSelectedGoal(null);

                    setText(
                        "goal-message",
                        "Goal sent. Waiting for navigation."
                    );

                } catch (error) {

                    setText(
                        "goal-message",
                        "Goal delivery uncertain. Check robot status."
                    );

                    selectedGoal = null;
                    map.updateSelectedGoal(null);

                } finally {

                    goalPending = false;

                    if (
                        communication === source &&
                        connectionStatus === "Connected"
                    ) {
                        map.render();
                    }

                    updateGoalControls();
                }
            });
    }
// ==============================================
// 8. FORMAT SENSOR AND POSITION VALUES
// ==============================================

function formatValue(value, decimals = 1) {

    return Number.isFinite(value)
        ? value.toFixed(decimals)
        : "--";
}

// ==============================================
// 9. CALCULATE ROUTE LENGTH
// ==============================================

function calculateRouteLength(path, cellSizeCm) {

    if (!Array.isArray(path) || path.length < 2) {
        return null;
    }

    let length = 0;

    for (let i = 1; i < path.length; i++) {

        const dx =
            path[i].gridX - path[i - 1].gridX;

        const dy =
            path[i].gridY - path[i - 1].gridY;

        length += Math.hypot(dx, dy);
    }

    return length * cellSizeCm / 100;
}

// ==============================================
// 10. UPDATE DASHBOARD
// ==============================================

function updateDashboard(data) {

    const robot = data.robot;
    const sensors = data.sensors ?? {};
    const hardware = data.hardwareState;

    setText(
        "distance-to-goal",
        formatValue(hardware?.distance_to_goal_m, 2)
    );

    setText(
        "waypoint-progress",
        Number.isFinite(hardware?.waypoint) &&
        Number.isFinite(hardware?.waypoints)
            ? `${hardware.waypoint} / ${hardware.waypoints}`
            : "--"
    );

    setText(
        "final-error",
        formatValue(hardware?.final_error_cm, 1)
    );

    setText(
        "navigation-message",
        hardware?.message ?? "--"
    );

    const statistics = map.getStatistics();

    const state = robot.state ?? "Unknown";

    setText(
        "robot-status",
        isSimulation ? `${state} (Demo)` : state
    );

    setText(
        "position-x",
        Number.isFinite(robot.xCm)
            ? formatValue(robot.xCm / 100, 2)
            : "--"
    );

    setText(
        "position-y",
        Number.isFinite(robot.yCm)
            ? formatValue(robot.yCm / 100, 2)
            : "--"
    );

    setText(
        "heading",
        formatValue(robot.headingDeg, 0)
    );

    // HARDWARE INTEGRATION:
    // Forward distance measured by HC-SR04.

    setText(
        "distance",
        formatValue(sensors.forwardCm)
    );

    setText(
        "explored",
        formatValue(statistics.exploredPercentage)
    );

    const routeLength =
        data.hardwareState?.path_length_m ??
        calculateRouteLength(
            data.path,
            data.map.cellSizeCm
    );

    setText(
        "route-length",
        formatValue(routeLength, 2)
    );

    // Optional dashboard elements.
    // These can be added to index.html later.

    setText(
        "map-width",
        formatValue(statistics.widthM, 2)
    );

    setText(
        "map-height",
        formatValue(statistics.heightM, 2)
    );

    setText(
        "grid-resolution",
        data.map.cellSizeCm
    );

    setText(
        "known-area",
        formatValue(statistics.knownAreaM2, 2)
    );
}

// ==============================================
// 11. STOP CURRENT ROBOT DATA SOURCE
// ==============================================

function stopRobotSource() {

    simulation?.stop();
    communication?.disconnect();

    simulation = null;
    communication = null;
}


// ==============================================
// 12. START SIMULATION MODE
// ==============================================

function startSimulation() {

    stopRobotSource();

    isSimulation = true;

    clearDashboard();

    updateConnectionStatus("Simulation Mode");

    simulation = new RobotSimulation(
        handleRobotData
    );

    simulation.start();
}


// ==============================================
// 13. START HARDWARE MODE
// ==============================================

function startHardware() {

    stopRobotSource();

    isSimulation = false;

    clearDashboard();

    showWaitingScreen("Connecting to SENTRA Backend");

    communication = new RobotCommunication(
        handleRobotData,
        updateConnectionStatus
    );

    communication.setUrl(settings.websocketUrl);

    communication.connect();
}


// ==============================================
// 14. APPLY OPERATION MODE
// ==============================================

function applyOperationMode() {

    if (settings.simulationMode) {

        startSimulation();

    } else {

        startHardware();
    }
}


// ==============================================
// 15. TAB NAVIGATION
// ==============================================

function initializeNavigation() {

    const buttons =
        document.querySelectorAll(".nav-button");

    const pages =
        document.querySelectorAll(".tab-page");

    buttons.forEach(button => {

        button.addEventListener("click", () => {

            const selectedTab = button.dataset.tab;

            buttons.forEach(item => {

                item.classList.toggle(
                    "active",
                    item === button
                );
            });

            pages.forEach(page => {

                page.hidden =
                    page.id !== `${selectedTab}-page`;
            });
        });
    });
}


// ==============================================
// 16. DISPLAY SAVED SETTINGS
// ==============================================

function populateSettingsForm() {

    document.getElementById(
        "operation-mode"
    ).value = settings.simulationMode
        ? "simulation"
        : "hardware";

    document.getElementById(
        "robot-url"
    ).value = settings.websocketUrl;

    document.getElementById(
        "camera-url"
    ).value = settings.cameraUrl;
}


// ==============================================
// 17. SETTINGS FEEDBACK
// ==============================================

function showSettingsMessage(message, success) {

    const element =
        document.getElementById("settings-message");

    element.textContent = message;

    element.style.color = success
        ? "#22c55e"
        : "#ef4444";
}


// ==============================================
// 18. SETTINGS CONTROLS
// ==============================================

function initializeSettings() {

    populateSettingsForm();

    const form =
        document.getElementById("settings-form");

    form.addEventListener("submit", event => {

        event.preventDefault();

        try {

            const previousSettings = settings;

            settings = saveSettings({

                simulationMode:
                    document.getElementById(
                        "operation-mode"
                    ).value === "simulation",

                websocketUrl:
                    document.getElementById(
                        "robot-url"
                    ).value,

                cameraUrl:
                    document.getElementById(
                        "camera-url"
                    ).value
            });

            const robotChanged =
                previousSettings.simulationMode !==
                    settings.simulationMode ||
                previousSettings.websocketUrl !==
                    settings.websocketUrl;

            if (robotChanged) {

                applyOperationMode();
            }

            if (
                previousSettings.cameraUrl !==
                settings.cameraUrl
            ) {

                camera.stop();

                if (settings.cameraUrl) {

                    camera.start(settings.cameraUrl);

                } else {

                    camera.setStatus(
                        "Camera Not Configured"
                    );
                }
            }

            populateSettingsForm();

            showSettingsMessage(
                "Settings saved successfully.",
                true
            );

        } catch (error) {

            showSettingsMessage(
                error.message,
                false
            );
        }
    });


    // Reset Settings

    document.getElementById(
        "reset-settings"
    ).addEventListener("click", () => {

        try {

            settings = resetSettings();

            camera.stop();

            populateSettingsForm();

            applyOperationMode();

            camera.setStatus(
                "Camera Not Configured"
            );

            showSettingsMessage(
                "Default settings restored.",
                true
            );

        } catch (error) {

            showSettingsMessage(
                error.message,
                false
            );
        }
    });
}


// ==============================================
// 19. ROBOT CONNECTION CONTROLS
// ==============================================

function initializeRobotControls() {

    document.getElementById(
        "robot-connect"
    ).addEventListener("click", () => {

        if (settings.simulationMode) {

            showSettingsMessage(
                "Select Hardware mode and save first.",
                false
            );

            return;
        }

        startHardware();
    });


    document.getElementById(
        "robot-disconnect"
    ).addEventListener("click", () => {

        if (settings.simulationMode) {

            showSettingsMessage(
                "Simulation mode is currently active.",
                false
            );

            return;
        }

        stopRobotSource();

        updateConnectionStatus("Disconnected");
    });
}


// ==============================================
// 20. CAMERA CONNECTION CONTROLS
// ==============================================

function initializeCameraControls() {

    document.getElementById(
        "camera-connect"
    ).addEventListener("click", () => {

        camera.start(settings.cameraUrl);
    });


    document.getElementById(
        "camera-disconnect"
    ).addEventListener("click", () => {

        camera.stop();
    });
}


// ==============================================
// 21. APPLICATION STARTUP
// ==============================================

function init() {

    initializeNavigation();

    initializeSettings();

    initializeRobotControls();

    initializeCameraControls();

    initializeGoalControls();

    applyOperationMode();

    if (settings.cameraUrl) {

        camera.setStatus("Camera Ready");

    } else {

        camera.setStatus(
            "Camera Not Configured"
        );
    }

    console.log("SENTRA initialized successfully.");
}


// ==============================================
// 22. CLEANUP
// ==============================================

window.addEventListener("beforeunload", () => {

    stopRobotSource();

    camera.stop();
});

init();