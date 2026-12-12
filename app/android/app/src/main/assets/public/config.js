
// SENTRA - Application Configuration

// simulationMode: false,
// websocketUrl: "ws://ESP32-IP:81",

// ==================================================
// 1. MAP CONFIGURATION
// ==================================================

export const MAP_CONFIG = {

    // Matches OccupancyGridMap(5) in the C++ Robot class.
    cellSizeCm: 5,

    // Initial grid size used by the current C++ simulation.
    // This is NOT the maximum map size.
    initialRows: 5,
    initialCols: 5,

    // Robot radius used for visualization.
    // TODO: Confirm actual dimensions after assembly.
    robotRadiusCm: 10,

    // Visual padding around the map in pixels.
    padding: 25
};


// ==================================================
// 2. OCCUPANCY GRID STATES
// ==================================================

// Matches the existing OccupancyGridMap.cpp implementation.

export const CELL_STATE = {
    UNKNOWN: "?",
    FREE: ".",
    BLOCKED: "X"
};


// ==================================================
// 3. MAP COLORS
// ==================================================

export const COLORS = {
    unknown: "#94a3b8",
    free: "#d1fae5",
    blocked: "#334155",
    robot: "#38bdf8",
    path: "#f59e0b",

    // Hardware navigation visualization
    goal: "#a855f7",
    selectedGoal: "#ec4899",
    trail: "#16a34a",

    grid: "rgba(0, 0, 0, 0.08)"
};



// ==================================================
// 4. ESP32-U HARDWARE COMMUNICATION
// ==================================================

export const CONNECTION_CONFIG = {

    controller: "ESP32-U",

    wifiMode: "SENTRA (ESP32 Access Point)",

    protocol: "HTTP / WebSocket",

    simulationMode: false,

    websocketUrl: "http://192.168.4.20:5000",

    pollingIntervalMs: 500,

    reconnectIntervalMs: 3000,

    dataTimeoutMs: 5000
};





// ==================================================
// 5. SIMULATION CONFIGURATION
// ==================================================

export const SIMULATION_CONFIG = {

    // Interval between simulated data packets.
    updateIntervalMs: 500
};
