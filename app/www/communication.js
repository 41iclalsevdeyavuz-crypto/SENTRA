// SENTRA - ESP32-U Communication Interface

import { CONNECTION_CONFIG } from "./config.js";

export class RobotCommunication {

    constructor(onData, onStatus) {

        this.onData = onData;
        this.onStatus = onStatus;

        this.url = CONNECTION_CONFIG.websocketUrl;

        this.socket = null;
        this.reconnectTimer = null;
        this.monitorTimer = null;

        this.lastDataTime = 0;
        this.shouldReconnect = false;
        this.httpTimer = null;
        this.httpActive = false;
        this.httpGeneration = 0;
        this.httpController = null;
    }


    // ==============================================
    // 1. CONFIGURE WEBSOCKET ADDRESS
    // ==============================================

    setUrl(url) {

        this.disconnect();

        this.url = (url || "").trim();
    }


    // ==============================================
    // 2. CONNECT TO ESP32-U
    // ==============================================

    connect() {
        if (/^https?:\/\//i.test(this.url)) {
            this.connectHttp();
            return;
        }

        if (
            this.socket &&
            (
                this.socket.readyState === WebSocket.OPEN ||
                this.socket.readyState === WebSocket.CONNECTING
            )
        ) return;

        clearTimeout(this.reconnectTimer);

        if (!this.url) {

            this.shouldReconnect = false;

            this.onStatus("Not Configured");

            return;
        }

        try {

            const parsedUrl = new URL(this.url);

            if (!["ws:", "wss:"].includes(
                parsedUrl.protocol
            )) {

                throw new Error("Invalid WebSocket URL");
            }

        } catch (error) {

            this.shouldReconnect = false;

            this.onStatus("Invalid URL");

            console.error(error);

            return;
        }

        this.shouldReconnect = true;

        this.onStatus("Connecting");

        let socket;

        try {

            socket = new WebSocket(this.url);

            this.socket = socket;

        } catch (error) {

            console.error("Connection failed:", error);

            this.onStatus("Connection Error");

            this.scheduleReconnect();

            return;
        }


        // ==========================================
        // 3. CONNECTION ESTABLISHED
        // ==========================================

        socket.onopen = () => {

            if (this.socket !== socket) return;

            console.log("Connected to ESP32-U");

            this.lastDataTime = Date.now();

            this.onStatus("Waiting for Data");

            this.startMonitoring();
        };


        // ==========================================
        // 4. RECEIVE HARDWARE DATA
        // ==========================================

        socket.onmessage = (event) => {

            if (this.socket !== socket) return;

            try {

                const data = JSON.parse(event.data);

                if (
                    !data ||
                    data.type !== "map_snapshot" ||
                    data.version !== 1
                ) {

                    console.warn(
                        "Unsupported robot data packet."
                    );

                    return;
                }

                // Forward packet to app.js for validation
                // and dashboard updates.

                const accepted = this.onData(data);

                if (accepted === false) return;

                this.lastDataTime = Date.now();

                this.onStatus("Connected");

            } catch (error) {

                console.error(
                    "Invalid robot data:", error
                );
            }
        };


        // ==========================================
        // 5. CONNECTION ERROR
        // ==========================================

        socket.onerror = (error) => {

            if (this.socket !== socket) return;

            console.error("WebSocket error:", error);

            this.onStatus("Connection Error");
        };


        // ==========================================
        // 6. CONNECTION LOST
        // ==========================================

        socket.onclose = () => {

            if (this.socket !== socket) return;

            console.warn("ESP32 connection closed.");

            this.socket = null;

            this.stopMonitoring();

            this.onStatus("Disconnected");

            this.scheduleReconnect();
        };
    }


    // ==============================================
    // 7. AUTOMATIC RECONNECTION
    // ==============================================

    
    // ==============================================
    // HTTP HARDWARE CONNECTION
    // ==============================================

    connectHttp() {

        if (this.httpActive) return;

        this.httpActive = true;

        const generation = ++this.httpGeneration;

        this.onStatus("Connecting");

        const poll = async () => {

            if (!this.httpActive ||
                generation !== this.httpGeneration) return;

            const controller = new AbortController();

            this.httpController = controller;

            const timeout = setTimeout(
                () => controller.abort(),
                CONNECTION_CONFIG.dataTimeoutMs
            );

            try {

                const base = new URL(this.url).origin;

                const response = await fetch(
                    `${base}/api/state`,
                    {
                        cache: "no-store",
                        signal: controller.signal
                    }
                );

                if (!response.ok) {
                    throw new Error(`HTTP ${response.status}`);
                }

                const state = await response.json();

                if (!this.httpActive ||
                    generation !== this.httpGeneration) return;

                if (!state.map || !state.robot) {

                    this.onStatus("Waiting for Data");

                } else {

                    // Use the laptop's own clock for both times, so a wrong phone clock
                    // cannot make fresh data look stale.
                    const age = ((state.server_time ?? Date.now() / 1000) - state.updated) * 1000;

                    if (
                        !Number.isFinite(state.updated) ||
                        !Number.isFinite(age) ||
                        age > CONNECTION_CONFIG.dataTimeoutMs
                    ) {
                        this.onStatus("Data Stale");
                        return;
                    }

                    const packet = this.convertHttpData(state);

                    const accepted = this.onData(packet);

                    if (accepted !== false) {

                        this.lastDataTime = Date.now();

                        this.onStatus("Connected");
                    }
                }

            } catch (error) {

                if (this.httpActive &&
                    generation === this.httpGeneration) {

                    console.error("HTTP error:", error);

                    this.onStatus("Connection Error");
                }

            } finally {

                clearTimeout(timeout);

                if (this.httpActive &&
                    generation === this.httpGeneration) {

                    this.httpTimer = setTimeout(
                        poll,
                        CONNECTION_CONFIG.pollingIntervalMs || 500
                    );
                }
            }
        };

        poll();
    }


    // ==============================================
    // CONVERT HARDWARE API TO APP FORMAT
    // ==============================================

    convertHttpData(state) {

        const m = state.map;
        const r = state.robot;

        const cellSizeCm = m.cell_m * 100;

        const toGrid = (x, y) => ({

            gridX: Math.max(
                0,
                Math.min(
                    m.cols - 1,
                    Math.floor(x / m.cell_m)
                )
            ),

            gridY: Math.max(
                0,
                Math.min(
                    m.rows - 1,
                    Math.floor(y / m.cell_m)
                )
            )
        });

        return {

            type: "map_snapshot",

            version: 1,

            map: {

                rows: m.rows,
                cols: m.cols,
                cellSizeCm: cellSizeCm,

                originXcm: 0,
                originYcm: 0,

                grid: m.grid.map(row =>
                    Array.from(row).map(cell =>
                        String(cell) === "1" ? "X" :
                        String(cell) === "0" ? "." : "?"
                    )
                )
            },

            robot: {

                ...toGrid(r.x, r.y),

                xCm: r.x * 100,
                yCm: r.y * 100,

                headingDeg: -r.heading,

                state: state.status
            },

            path: (state.path || []).map(point =>
                toGrid(point[0], point[1])
            ),

            // Actual driven trajectory in metres
            trail: Array.isArray(state.trail)
                ? state.trail
                    .filter(point =>
                        Array.isArray(point) &&
                        Number.isFinite(point[0]) &&
                        Number.isFinite(point[1])
                    )
                    .map(point => ({
                        x: point[0],
                        y: point[1]
                    }))
                : [],

            // Confirmed navigation target in metres
            goal: state.goal &&
                Number.isFinite(state.goal.x) &&
                Number.isFinite(state.goal.y)
                ? {
                    x: state.goal.x,
                    y: state.goal.y
                }
                : null,

            sensors: {},

            hardwareState: state
        };
    }


    // ==============================================
    // SEND GOAL TO HARDWARE BACKEND
    // ==============================================

    async sendGoal(x, y) {

        if (!this.httpActive) {
            throw new Error("Hardware is not connected.");
        }

        if (!Number.isFinite(x) || !Number.isFinite(y)) {
            throw new Error("Invalid goal coordinates.");
        }

        const base = new URL(this.url).origin;

        const response = await fetch(
            `${base}/api/goal`,
            {
                method: "POST",

                headers: {
                    "Content-Type": "application/json"
                },

                body: JSON.stringify({ x, y })
            }
        );

        if (!response.ok) {
            throw new Error("Could not send goal.");
        }

        return await response.json();
    }


    scheduleReconnect() {

        if (!this.shouldReconnect) return;

        clearTimeout(this.reconnectTimer);

        this.reconnectTimer = setTimeout(() => {

            if (!this.shouldReconnect) return;

            console.log("Attempting to reconnect...");

            this.connect();

        }, CONNECTION_CONFIG.reconnectIntervalMs);
    }


    // ==============================================
    // 8. MONITOR DATA FRESHNESS
    // ==============================================

    startMonitoring() {

        this.stopMonitoring();

        this.monitorTimer = setInterval(() => {

            const elapsed =
                Date.now() - this.lastDataTime;

            if (
                elapsed >
                CONNECTION_CONFIG.dataTimeoutMs
            ) {

                this.onStatus("Data Stale");
            }

        }, 1000);
    }


    stopMonitoring() {

        clearInterval(this.monitorTimer);

        this.monitorTimer = null;
    }


    // ==============================================
    // 9. MANUAL DISCONNECTION
    // ==============================================

    disconnect() {
        this.httpActive = false;

        this.httpGeneration++;

        clearTimeout(this.httpTimer);

        this.httpTimer = null;

        this.httpController?.abort();

        this.httpController = null;

        this.shouldReconnect = false;

        clearTimeout(this.reconnectTimer);

        this.reconnectTimer = null;

        this.stopMonitoring();

        if (this.socket) {

            const socket = this.socket;

            this.socket = null;

            socket.onopen = null;
            socket.onmessage = null;
            socket.onerror = null;
            socket.onclose = null;

            socket.close();
        }

        this.onStatus("Disconnected");
    }
}