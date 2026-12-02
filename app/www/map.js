
// SENTRA - Dynamic Occupancy Grid Visualization

import {
    MAP_CONFIG,
    CELL_STATE,
    COLORS
} from "./config.js";


export class OccupancyMap {

    constructor(canvasId) {

        this.canvas = document.getElementById(canvasId);
        this.ctx = this.canvas.getContext("2d");

        // Initial map configuration.
        // No fixed maximum room dimensions.
        this.rows = MAP_CONFIG.initialRows;
        this.cols = MAP_CONFIG.initialCols;
        this.cellSizeCm = MAP_CONFIG.cellSizeCm;

        this.originXcm = 0;
        this.originYcm = 0;

        this.grid = Array.from(
            { length: this.rows },
            () => Array(this.cols).fill(CELL_STATE.UNKNOWN)
        );

        this.robot = null;
        this.path = [];

        this.scale = 1;
        this.offsetX = 0;
        this.offsetY = 0;
    }


    // ==============================================
    // 1. RECEIVE MAP DATA
    // ==============================================

    updateMap(mapData) {

        // HARDWARE INTEGRATION:
        // mapData will be received from the ESP32-U.
        // The controller generates the occupancy grid
        // using actual sensor and localization data.
        //
        // The application only visualizes this data.

        const { rows, cols, grid, cellSizeCm } = mapData;

        // Validate incoming map dimensions.
        if (
            !Number.isInteger(rows) ||
            !Number.isInteger(cols) ||
            rows <= 0 ||
            cols <= 0 ||
            !Number.isFinite(cellSizeCm) ||
            cellSizeCm <= 0 ||
            !Array.isArray(grid) ||
            grid.length !== rows ||
            !grid.every(row =>
                (typeof row === "string" || Array.isArray(row)) &&
                row.length === cols &&
                Array.from(row).every(cell =>
                    Object.values(CELL_STATE).includes(cell)
                )
            )
        ) {
            throw new Error("Invalid occupancy grid data.");
        }

        // Dimensions can change during exploration.
        this.rows = rows;
        this.cols = cols;
        this.cellSizeCm = cellSizeCm;

        // Map origin compensates for grid expansion.
        this.originXcm = mapData.originXcm ?? null;
        this.originYcm = mapData.originYcm ?? null;

        // Supports both strings and character arrays.
        this.grid = grid.map(row => Array.from(row));
    }


    // ==============================================
    // 2. RECEIVE ROBOT POSITION
    // ==============================================

    updateRobot(robotData) {

        // HARDWARE INTEGRATION:
        // Position should be calculated using wheel
        // encoders and IMU-assisted localization.
        //
        // gridX and gridY are current grid indices,
        // not physical coordinates in centimeters.

        this.robot = robotData;
    }


    // ==============================================
    // 3. RECEIVE A* PATH
    // ==============================================

    updatePath(pathData) {

        // HARDWARE INTEGRATION:
        // The navigation module sends the calculated
        // A* path to the application.
        //
        // Proposed format:
        // [{ gridX: 2, gridY: 3 }, ...]

        this.path = Array.isArray(pathData)
            ? pathData
            : [];
    }


    // ==============================================
    // 4. AUTOMATIC MAP SCALING
    // ==============================================

    calculateScale() {

        const padding = MAP_CONFIG.padding;

        const availableWidth =
            this.canvas.width - 2 * padding;

        const availableHeight =
            this.canvas.height - 2 * padding;

        // Preserve the aspect ratio of the actual map.
        this.scale = Math.min(
            availableWidth / this.cols,
            availableHeight / this.rows
        );

        // Center the map inside the canvas.
        this.offsetX =
            (this.canvas.width - this.cols * this.scale) / 2;

        this.offsetY =
            (this.canvas.height - this.rows * this.scale) / 2;
    }


    // ==============================================
    // 5. GRID TO CANVAS COORDINATES
    // ==============================================

    gridToCanvas(gridX, gridY) {

        return {
            x: this.offsetX + (gridX + 0.5) * this.scale,
            y: this.offsetY + (gridY + 0.5) * this.scale
        };
    }


    // ==============================================
    // 6. DRAW OCCUPANCY GRID
    // ==============================================

    drawGrid() {

        for (let row = 0; row < this.rows; row++) {

            for (let col = 0; col < this.cols; col++) {

                const cell = this.grid[row][col];

                switch (cell) {

                    case CELL_STATE.FREE:
                        this.ctx.fillStyle = COLORS.free;
                        break;

                    case CELL_STATE.BLOCKED:
                        this.ctx.fillStyle = COLORS.blocked;
                        break;

                    default:
                        this.ctx.fillStyle = COLORS.unknown;
                }

                const x = this.offsetX + col * this.scale;
                const y = this.offsetY + row * this.scale;

                this.ctx.fillRect(
                    x,
                    y,
                    this.scale,
                    this.scale
                );

                // Hide grid lines when cells become
                // too small to display clearly.
                if (this.scale >= 5) {

                    this.ctx.strokeStyle = COLORS.grid;
                    this.ctx.lineWidth = 0.5;

                    this.ctx.strokeRect(
                        x,
                        y,
                        this.scale,
                        this.scale
                    );
                }
            }
        }
    }


    // ==============================================
    // 7. DRAW A* PATH
    // ==============================================

    drawPath() {

        if (this.path.length < 2) return;

        this.ctx.save();

        this.ctx.beginPath();
        this.ctx.strokeStyle = COLORS.path;
        this.ctx.lineWidth = 3;
        this.ctx.lineJoin = "round";
        this.ctx.lineCap = "round";

        this.path.forEach((point, index) => {

            const position = this.gridToCanvas(
                point.gridX,
                point.gridY
            );

            if (index === 0) {
                this.ctx.moveTo(position.x, position.y);
            } else {
                this.ctx.lineTo(position.x, position.y);
            }
        });

        this.ctx.stroke();
        this.ctx.restore();
    }


    // ==============================================
    // 8. DRAW ROBOT POSITION AND HEADING
    // ==============================================

    drawRobot() {

        if (!this.robot) return;

        const { gridX, gridY, headingDeg } = this.robot;

        if (
            !Number.isFinite(gridX) ||
            !Number.isFinite(gridY) ||
            gridX < 0 || gridX >= this.cols ||
            gridY < 0 || gridY >= this.rows
        ) return;

        const position = this.gridToCanvas(gridX, gridY);

        // Convert physical robot radius into pixels.
        // TODO: Confirm robot dimensions after assembly.
        const radius = Math.max(
            4,
            MAP_CONFIG.robotRadiusCm /
            this.cellSizeCm * this.scale
        );

        this.ctx.save();

        this.ctx.translate(position.x, position.y);

        this.ctx.beginPath();
        this.ctx.arc(0, 0, radius, 0, Math.PI * 2);

        this.ctx.fillStyle = COLORS.robot;
        this.ctx.fill();

        this.ctx.strokeStyle = "#ffffff";
        this.ctx.lineWidth = 2;
        this.ctx.stroke();

        // Draw heading only when valid data is available.
        //
        // Proposed convention:
        // 0 degrees = right
        // Positive angles = clockwise
        //
        // TODO: Confirm heading convention with firmware.

        if (Number.isFinite(headingDeg)) {

            this.ctx.rotate(headingDeg * Math.PI / 180);

            this.ctx.beginPath();
            this.ctx.moveTo(radius * 0.8, 0);
            this.ctx.lineTo(-radius * 0.4, -radius * 0.4);
            this.ctx.lineTo(-radius * 0.4, radius * 0.4);
            this.ctx.closePath();

            this.ctx.fillStyle = "#ffffff";
            this.ctx.fill();
        }

        this.ctx.restore();
    }


    // ==============================================
    // 9. MAPPING STATISTICS
    // ==============================================

    getStatistics() {

        let free = 0;
        let blocked = 0;
        let unknown = 0;

        for (const row of this.grid) {

            for (const cell of row) {

                if (cell === CELL_STATE.FREE) {
                    free++;
                } else if (cell === CELL_STATE.BLOCKED) {
                    blocked++;
                } else {
                    unknown++;
                }
            }
        }

        const total = this.rows * this.cols;

        const cellAreaM2 =
            Math.pow(this.cellSizeCm / 100, 2);

        return {
            rows: this.rows,
            cols: this.cols,
            totalCells: total,

            freeCells: free,
            blockedCells: blocked,
            unknownCells: unknown,

            widthM: this.cols * this.cellSizeCm / 100,
            heightM: this.rows * this.cellSizeCm / 100,

            knownAreaM2: (free + blocked) * cellAreaM2,

            freeAreaM2: free * cellAreaM2,

            exploredPercentage:
                (free + blocked) / total * 100
        };
    }


    // ==============================================
    // 10. RENDER COMPLETE MAP
    // ==============================================

    render() {

        this.ctx.clearRect(
            0,
            0,
            this.canvas.width,
            this.canvas.height
        );

        this.calculateScale();
        this.drawGrid();
        this.drawPath();
        this.drawRobot();
    }
}
