// SENTRA - Mock ESP32 WebSocket Server
// External communication testing with artificial data

const { WebSocketServer, WebSocket } = require("ws");

const PORT = 8081;

const server = new WebSocketServer({
    port: PORT,
    host: "0.0.0.0"
});

let sequence = 0;

console.log("SENTRA Mock ESP32 Server");
console.log(`Listening on port ${PORT}`);
console.log("TEST DATA ONLY - No physical robot");


// Artificial occupancy grid

const grid = [
    "????????????",
    "?..........?",
    "?..........?",
    "?....XX....?",
    "?....XX....?",
    "?..........?",
    "?..........?",
    "????????????"
];


// Predefined robot movement

const route = [
    { gridX: 3, gridY: 2 },
    { gridX: 4, gridY: 2 },
    { gridX: 5, gridY: 2 },
    { gridX: 6, gridY: 2 },
    { gridX: 7, gridY: 2 },
    { gridX: 8, gridY: 2 }
];

let positionIndex = 0;


// Generate test data

function createSnapshot() {

    const position = route[positionIndex];

    const snapshot = {

        type: "map_snapshot",
        version: 1,
        sequence: ++sequence,

        map: {
            cellSizeCm: 5,
            originXcm: 0,
            originYcm: 0,
            rows: grid.length,
            cols: grid[0].length,
            grid: grid
        },

        robot: {
            gridX: position.gridX,
            gridY: position.gridY,
            xCm: position.gridX * 5,
            yCm: position.gridY * 5,
            headingDeg: 0,
            state: "EXPLORING (MOCK DATA)"
        },

        sensors: {
            forwardCm: 35 + positionIndex * 2,
            leftCm: 25,
            rightCm: 40,
            servoAngleDeg: 90,
            encoderLeft: sequence * 10,
            encoderRight: sequence * 10
        },

        path: route.slice(positionIndex)
    };

    positionIndex =
        (positionIndex + 1) % route.length;

    return snapshot;
}


// Detect incoming connections

server.on("connection", socket => {

    console.log("SENTRA App connected");

    socket.on("close", () => {
        console.log("SENTRA App disconnected");
    });

    socket.on("error", error => {
        console.error(error.message);
    });
});


// Send a complete snapshot every 500 ms

setInterval(() => {

    if (server.clients.size === 0) return;

    const snapshot = createSnapshot();

    const message = JSON.stringify(snapshot);

    server.clients.forEach(client => {

        if (client.readyState === WebSocket.OPEN) {
            client.send(message);
        }
    });

    console.log(`Snapshot ${snapshot.sequence} sent`);

}, 500);