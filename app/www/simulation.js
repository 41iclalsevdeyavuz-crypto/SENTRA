
// SENTRA - Simulated Hardware Data
//
// DEVELOPMENT ONLY:
// This module replaces the ESP32 data source
// during application development and testing.
//
// It must be disabled during physical robot operation.

import {
    MAP_CONFIG,
    CELL_STATE,
    SIMULATION_CONFIG
} from "./config.js";


export class RobotSimulation {

    constructor(onData) {

        this.onData = onData;
        this.timer = null;
        this.sequence = 0;

        this.cellSizeCm = MAP_CONFIG.cellSizeCm;

        // Robot starts at the world coordinate origin.
        this.robotX = 0;
        this.robotY = 0;
        this.heading = 0;

        // Initial map boundaries.
        // These boundaries expand during exploration.
        this.minX = -2;
        this.maxX = 2;
        this.minY = -2;
        this.maxY = 2;

        // Store discovered cells using world coordinates.
        this.cells = new Map();

        this.step = 0;

        // DEVELOPMENT ONLY:
        // Predefined movement sequence for testing.
        // This is not an autonomous navigation algorithm.

        this.movements = [
            { dx: 1, dy: 0, heading: 0, steps: 35 },
            { dx: 0, dy: 1, heading: 90, steps: 45 },
            { dx: -1, dy: 0, heading: 180, steps: 30 },
            { dx: 0, dy: -1, heading: 270, steps: 35 },
            { dx: 1, dy: 0, heading: 0, steps: 15 },
            { dx: 0, dy: 1, heading: 90, steps: 15 }
        ];

        this.movementIndex = 0;
        this.movementStep = 0;
    }


    // ==============================================
    // 1. SIMULATED ENVIRONMENT
    // ==============================================

    getEnvironmentCell(x, y) {

        // DEVELOPMENT ONLY:
        // Artificial obstacles used to test rendering.
        //
        // In hardware mode, obstacle information
        // comes from actual sensor-based mapping.

        const obstacle1 =
            x >= 10 && x <= 16 &&
            y >= 8 && y <= 15;

        const obstacle2 =
            x >= 23 && x <= 28 &&
            y >= 22 && y <= 30;

        const obstacle3 =
            x >= 8 && x <= 12 &&
            y >= 32 && y <= 38;

        if (obstacle1 || obstacle2 || obstacle3) {
            return CELL_STATE.BLOCKED;
        }

        return CELL_STATE.FREE;
    }


    // ==============================================
    // 2. DYNAMIC MAP EXPANSION
    // ==============================================

    expandMap(x, y) {

        this.minX = Math.min(this.minX, x - 2);
        this.maxX = Math.max(this.maxX, x + 2);

        this.minY = Math.min(this.minY, y - 2);
        this.maxY = Math.max(this.maxY, y + 2);
    }


    // ==============================================
    // 3. SIMULATE AREA DISCOVERY
    // ==============================================

    discoverArea() {

        // Artificial discovery radius.
        // This is not a physical HC-SR04 sensor model.

        const radius = 5;

        for (
            let dy = -radius;
            dy <= radius;
            dy++
        ) {

            for (
                let dx = -radius;
                dx <= radius;
                dx++
            ) {

                if (Math.hypot(dx, dy) > radius) {
                    continue;
                }

                const x = this.robotX + dx;
                const y = this.robotY + dy;

                const state =
                    this.getEnvironmentCell(x, y);

                this.cells.set(`${x},${y}`, state);

                this.expandMap(x, y);
            }
        }
    }


    // ==============================================
    // 4. SIMULATE ROBOT MOVEMENT
    // ==============================================

    moveRobot() {

        const movement =
            this.movements[this.movementIndex];

        if (!movement) return false;

        this.heading = movement.heading;

        const nextX = this.robotX + movement.dx;
        const nextY = this.robotY + movement.dy;

        // Prevent the simulated robot center from
        // entering a blocked cell.
        // This does not model full robot clearance.

        if (
            this.getEnvironmentCell(nextX, nextY) ===
            CELL_STATE.BLOCKED
        ) {

            this.movementIndex++;
            this.movementStep = 0;

            return this.movementIndex <
                this.movements.length;
        }

        this.robotX = nextX;
        this.robotY = nextY;

        this.movementStep++;
        this.step++;

        if (this.movementStep >= movement.steps) {

            this.movementIndex++;
            this.movementStep = 0;
        }

        return true;
    }


    // ==============================================
    // 5. GENERATE OCCUPANCY GRID SNAPSHOT
    // ==============================================

    createGrid() {

        const grid = [];

        for (
            let y = this.minY;
            y <= this.maxY;
            y++
        ) {

            let row = "";

            for (
                let x = this.minX;
                x <= this.maxX;
                x++
            ) {

                row += this.cells.get(`${x},${y}`)
                    ?? CELL_STATE.UNKNOWN;
            }

            grid.push(row);
        }

        return grid;
    }


    // ==============================================
    // 6. CREATE SIMULATED HARDWARE PACKET
    // ==============================================

    createPacket(state) {

        const grid = this.createGrid();

        // HARDWARE INTERFACE:
        // The ESP32 firmware should provide the same
        // packet structure during physical operation.
        //
        // Map origin refers to the center of cell (0,0).
        // Robot grid indices are relative to the
        // current map boundaries.
        //
        // Physical robot coordinates remain unchanged
        // when the map expands.

        return {

            type: "map_snapshot",
            version: 1,
            sequence: ++this.sequence,

            map: {

                cellSizeCm: this.cellSizeCm,

                originXcm:
                    this.minX * this.cellSizeCm,

                originYcm:
                    this.minY * this.cellSizeCm,

                rows: grid.length,
                cols: grid[0].length,

                grid: grid
            },

            robot: {

                gridX: this.robotX - this.minX,
                gridY: this.robotY - this.minY,

                xCm: this.robotX * this.cellSizeCm,
                yCm: this.robotY * this.cellSizeCm,

                headingDeg: this.heading,

                state: state
            },

            // Actual hardware measurements are
            // unavailable during this simulation.

            sensors: {

                forwardCm: null,
                leftCm: null,
                rightCm: null,

                servoAngleDeg: null,

                encoderLeft: null,
                encoderRight: null
            },

            // HARDWARE INTEGRATION:
            // The A* module will provide the real path.
            // Do not generate a fake A* route.

            path: []
        };
    }


    // ==============================================
    // 7. START SIMULATION
    // ==============================================

    start() {

        if (this.timer !== null) return;

        // Send initial unknown map.
        this.onData(
            this.createPacket("IDLE")
        );

        this.timer = setInterval(() => {

            const moving = this.moveRobot();

            this.discoverArea();

            const state = moving
                ? "MOVE_FORWARD_STEP"
                : "MISSION_COMPLETED";

            const packet = this.createPacket(state);

            this.onData(packet);

            if (!moving) {
                this.stop();
            }

        }, SIMULATION_CONFIG.updateIntervalMs);
    }


    // ==============================================
    // 8. STOP SIMULATION
    // ==============================================

    stop() {

        clearInterval(this.timer);

        this.timer = null;
    }
}
